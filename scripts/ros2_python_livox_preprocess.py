"""Pure-Python ROS 2 counterpart to ``m3dgr_livox_preprocess`` for benchmarking.

Runs inside ``m3dgr/ros:jazzy`` against live ``ros2 bag play``, performing the
exact same Livox CustomMsg decoding, ``(0, 0, 0)`` + ``NaN`` + ``[1.0, 100.0] m``
range filtering, relative timestamping, ``PointCloud2`` packing, and filtered
``livox_ros_driver2/CustomMsg`` publishing as the C++ node, and writes an
identical stats JSON file on shutdown.
"""

from __future__ import annotations

import argparse
import json
import logging
import resource
import signal
import time
from pathlib import Path
from types import FrameType
from typing import Any

import numpy as np
import rclpy
from livox_ros_driver.msg import CustomMsg as LivoxV1Msg  # type: ignore[import-not-found]
from livox_ros_driver2.msg import (  # type: ignore[import-not-found]
    CustomMsg as LivoxV2Msg,
)
from livox_ros_driver2.msg import (
    CustomPoint as LivoxV2Point,
)
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField

log = logging.getLogger(__name__)

_POINT_FIELDS = [
    PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
    PointField(name="time", offset=16, datatype=PointField.FLOAT32, count=1),
]


def _read_cpu_times_s() -> tuple[float, float]:
    ru = resource.getrusage(resource.RUSAGE_SELF)
    return float(ru.ru_utime), float(ru.ru_stime)


def _read_peak_rss_kb() -> int:
    status = Path("/proc/self/status")
    if not status.is_file():
        return 0
    for line in status.read_text(encoding="utf-8").splitlines():
        if line.startswith("VmHWM:"):
            parts = line.split()
            return int(parts[1]) if len(parts) >= 2 else 0
    return 0


def _summarize_latencies(samples_us: list[float]) -> dict[str, float | int]:
    if not samples_us:
        return {
            "count": 0,
            "min_us": 0.0,
            "mean_us": 0.0,
            "median_us": 0.0,
            "p95_us": 0.0,
            "p99_us": 0.0,
            "max_us": 0.0,
        }
    arr = np.sort(np.asarray(samples_us, dtype=np.float64))
    return {
        "count": int(arr.size),
        "min_us": round(float(arr[0]), 3),
        "mean_us": round(float(arr.mean()), 3),
        "median_us": round(float(np.percentile(arr, 50.0)), 3),
        "p95_us": round(float(np.percentile(arr, 95.0)), 3),
        "p99_us": round(float(np.percentile(arr, 99.0)), 3),
        "max_us": round(float(arr[-1]), 3),
    }


class PythonLivoxPreprocessNode(Node):
    """Python ROS 2 Livox preprocessing node mirroring ``LivoxPreprocessNode``."""

    def __init__(
        self,
        *,
        sensor: str,
        min_range_m: float = 1.0,
        max_range_m: float = 100.0,
        publish_pointcloud2: bool = True,
        publish_custom_msg: bool = True,
    ) -> None:
        super().__init__("m3dgr_python_livox_preprocess")
        self.sensor = sensor
        self.min_range_sq = min_range_m * min_range_m
        self.max_range_sq = max_range_m * max_range_m
        self.publish_pointcloud2 = publish_pointcloud2
        self.publish_custom_msg = publish_custom_msg
        self.output_frame_id = f"{sensor}_lidar"
        self.input_msg_type = "v1" if sensor == "avia" else "v2"
        self.input_topic = f"/livox/{sensor}/lidar"

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.pub_pc2 = (
            self.create_publisher(PointCloud2, f"/livox/{sensor}/points_filtered", qos)
            if publish_pointcloud2
            else None
        )
        self.pub_custom = (
            self.create_publisher(LivoxV2Msg, f"/livox/{sensor}/lidar_filtered", qos)
            if publish_custom_msg
            else None
        )

        msg_cls: Any = LivoxV1Msg if self.input_msg_type == "v1" else LivoxV2Msg
        self.create_subscription(msg_cls, self.input_topic, self._on_scan, qos)

        self.latencies_us: list[float] = []
        self.scans_processed = 0
        self.total_input_points = 0
        self.total_output_points = 0
        self.total_dropped_zero = 0
        self.total_dropped_range = 0
        self.total_dropped_nonfinite = 0
        self.t_start_ns = time.perf_counter_ns()
        self.cpu_u0, self.cpu_s0 = _read_cpu_times_s()

    def _on_scan(self, msg: Any) -> None:
        t0 = time.perf_counter_ns()
        pts = msg.points
        n_in = len(pts)

        if n_in > 0:
            xyz = np.array([(p.x, p.y, p.z) for p in pts], dtype=np.float32)
            offsets = np.array([p.offset_time for p in pts], dtype=np.uint32)
            refl = np.array([p.reflectivity for p in pts], dtype=np.uint8)
            tags = np.array([p.tag for p in pts], dtype=np.uint8)
            lines = np.array([p.line for p in pts], dtype=np.uint8)

            finite = np.isfinite(xyz).all(axis=1)
            zero = finite & (xyz == 0.0).all(axis=1)
            r2 = np.sum(xyz * xyz, axis=1)
            in_range = finite & (~zero) & (r2 >= self.min_range_sq) & (r2 <= self.max_range_sq)

            n_nonfinite = int((~finite).sum())
            n_zero = int(zero.sum())
            n_range = int((finite & (~zero) & (~in_range)).sum())

            keep_idx = np.flatnonzero(in_range)
            n_out = int(keep_idx.size)
            k_xyz = xyz[keep_idx]
            k_off = offsets[keep_idx]
            k_refl = refl[keep_idx]
            k_tags = tags[keep_idx]
            k_lines = lines[keep_idx]
        else:
            n_nonfinite = 0
            n_zero = 0
            n_range = 0
            n_out = 0
            keep_idx = np.empty((0,), dtype=np.int64)
            k_xyz = np.empty((0, 3), dtype=np.float32)
            k_off = np.empty((0,), dtype=np.uint32)
            k_refl = np.empty((0,), dtype=np.uint8)
            k_tags = np.empty((0,), dtype=np.uint8)
            k_lines = np.empty((0,), dtype=np.uint8)

        if self.pub_pc2 is not None:
            packed = np.empty((n_out, 5), dtype="<f4")
            if n_out > 0:
                packed[:, :3] = k_xyz
                packed[:, 3] = k_refl.astype(np.float32)
                packed[:, 4] = k_off.astype(np.float32) * np.float32(1e-9)
            pc2 = PointCloud2()
            pc2.header.stamp = msg.header.stamp
            pc2.header.frame_id = self.output_frame_id
            pc2.height = 1
            pc2.width = n_out
            pc2.fields = _POINT_FIELDS
            pc2.is_bigendian = False
            pc2.point_step = 20
            pc2.row_step = 20 * n_out
            pc2.is_dense = True
            pc2._data = packed.tobytes()
            self.pub_pc2.publish(pc2)

        if self.pub_custom is not None:
            custom = LivoxV2Msg()
            custom.header.stamp = msg.header.stamp
            custom.header.frame_id = self.output_frame_id
            custom.timebase = msg.timebase
            custom.lidar_id = msg.lidar_id
            custom.rsvd = msg.rsvd
            custom.point_num = n_out
            custom.points = [
                LivoxV2Point(
                    offset_time=int(o),
                    x=float(px),
                    y=float(py),
                    z=float(pz),
                    reflectivity=int(rf),
                    tag=int(tg),
                    line=int(ln),
                )
                for o, px, py, pz, rf, tg, ln in zip(
                    k_off.tolist(),
                    k_xyz[:, 0].tolist(),
                    k_xyz[:, 1].tolist(),
                    k_xyz[:, 2].tolist(),
                    k_refl.tolist(),
                    k_tags.tolist(),
                    k_lines.tolist(),
                    strict=True,
                )
            ]
            self.pub_custom.publish(custom)

        t1 = time.perf_counter_ns()
        self.latencies_us.append((t1 - t0) * 1e-3)
        self.scans_processed += 1
        self.total_input_points += n_in
        self.total_output_points += n_out
        self.total_dropped_zero += n_zero
        self.total_dropped_range += n_range
        self.total_dropped_nonfinite += n_nonfinite

    def write_stats(self, path: Path) -> None:
        wall_s = (time.perf_counter_ns() - self.t_start_ns) * 1e-9
        u1, s1 = _read_cpu_times_s()
        payload = {
            "implementation": "python",
            "input_topic": self.input_topic,
            "input_msg_type": self.input_msg_type,
            "scans_processed": self.scans_processed,
            "total_input_points": self.total_input_points,
            "total_output_points": self.total_output_points,
            "total_dropped_zero": self.total_dropped_zero,
            "total_dropped_range": self.total_dropped_range,
            "total_dropped_nonfinite": self.total_dropped_nonfinite,
            "wall_s": round(wall_s, 3),
            "cpu_user_s": round(u1 - self.cpu_u0, 3),
            "cpu_sys_s": round(s1 - self.cpu_s0, 3),
            "peak_rss_kb": _read_peak_rss_kb(),
            "latency_us": _summarize_latencies(self.latencies_us),
        }
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
        log.info("Wrote Python preprocessing stats (%d scans) to %s", self.scans_processed, path)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--sensor", choices=("mid360", "avia"), required=True)
    parser.add_argument("--stats-json", type=Path, required=True)
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")

    rclpy.init()
    node = PythonLivoxPreprocessNode(sensor=args.sensor)
    stopping = False

    def _on_signal(_signum: int, _frame: FrameType | None) -> None:
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)

    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.write_stats(args.stats_json)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
