"""Record FAST-LIO2 ``/Odometry`` poses to TUM format (and relay Avia v1 -> v2 scans).

Runs inside the ROS 2 Jazzy container alongside ``fastlio_mapping`` and
``ros2 bag play``. Uses exact integer nanosecond timestamps matching
``m3dgr.io.tum.write_tum``.
"""

from __future__ import annotations

import argparse
import json
import logging
import math
import signal
from pathlib import Path
from types import FrameType

import rclpy
from livox_ros_driver.msg import CustomMsg as LivoxV1Msg  # type: ignore[import-not-found]
from livox_ros_driver2.msg import CustomMsg as LivoxV2Msg  # type: ignore[import-not-found]
from nav_msgs.msg import Odometry
from rclpy.node import Node

log = logging.getLogger(__name__)


def format_stamp_ns(stamp_ns: int) -> str:
    """Format non-negative integer nanoseconds as exact decimal seconds."""
    if stamp_ns < 0:
        raise ValueError(f"negative stamp {stamp_ns} ns")
    return f"{stamp_ns // 1_000_000_000}.{stamp_ns % 1_000_000_000:09d}"


class FastLio2Bridge(Node):
    """Subscribe to ``/Odometry`` and optionally relay Avia v1 CustomMsg -> v2."""

    def __init__(self, *, odom_topic: str, relay_avia: bool) -> None:
        super().__init__("fast_lio2_bridge")
        self.poses: list[tuple[int, float, float, float, float, float, float, float]] = []
        self.n_relayed = 0

        self.create_subscription(Odometry, odom_topic, self._on_odom, 200)
        if relay_avia:
            # livox_ros_driver/CustomMsg and livox_ros_driver2/CustomMsg share
            # bit-identical CDR wire layout, so forwarding raw=True bytes skips
            # constructing 24 000 Python CustomPoint objects per scan.
            self._pub_avia = self.create_publisher(LivoxV2Msg, "/livox/avia/lidar_v2", 50)
            self.create_subscription(
                LivoxV1Msg, "/livox/avia/lidar", self._on_avia_v1, 50, raw=True
            )
            log.info("Relaying /livox/avia/lidar (v1) -> /livox/avia/lidar_v2 (v2) via raw CDR")

    def _on_avia_v1(self, raw_msg: bytes) -> None:
        self._pub_avia.publish(raw_msg)
        self.n_relayed += 1

    def _on_odom(self, msg: Odometry) -> None:
        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        vals = (float(p.x), float(p.y), float(p.z), float(q.x), float(q.y), float(q.z), float(q.w))
        if not all(math.isfinite(v) for v in vals):
            log.warning("Skipping non-finite pose at %d ns", stamp_ns)
            return
        self.poses.append((stamp_ns, *vals))


def write_outputs(
    poses: list[tuple[int, float, float, float, float, float, float, float]],
    *,
    n_relayed: int,
    out_tum: Path,
    world_frame: str,
    body_frame: str,
) -> None:
    """Deduplicate non-increasing stamps if any and write TUM + bridge_stats.json."""
    if not poses:
        raise RuntimeError("no valid /Odometry messages received from FAST-LIO2")

    deduped: list[tuple[int, float, float, float, float, float, float, float]] = []
    last_ns = -1
    dropped_non_increasing = 0
    for row in poses:
        if row[0] <= last_ns:
            dropped_non_increasing += 1
            continue
        deduped.append(row)
        last_ns = row[0]

    out_tum.parent.mkdir(parents=True, exist_ok=True)
    lines = [f"# T_{world_frame}_{body_frame}: t[s] x y z qx qy qz qw [m]"]
    for row in deduped:
        stamp_ns = row[0]
        values = row[1:]
        lines.append(" ".join([format_stamp_ns(stamp_ns), *(repr(v) for v in values)]))
    out_tum.write_text("\n".join(lines) + "\n", newline="\n")

    stats = {
        "n_odom_msgs": len(poses),
        "n_written": len(deduped),
        "n_dropped_non_increasing": dropped_non_increasing,
        "n_relayed": n_relayed,
        "first_stamp_ns": deduped[0][0],
        "last_stamp_ns": deduped[-1][0],
        "duration_s": round((deduped[-1][0] - deduped[0][0]) * 1e-9, 3),
    }
    stats_path = out_tum.with_name("bridge_stats.json")
    stats_path.write_text(json.dumps(stats, indent=2) + "\n", newline="\n")
    log.info("Wrote %d poses (%d dropped) to %s", len(deduped), dropped_non_increasing, out_tum)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--odom-topic", default="/Odometry")
    parser.add_argument("--out-tum", type=Path, required=True)
    parser.add_argument("--world-frame", default="camera_init")
    parser.add_argument("--body-frame", required=True)
    parser.add_argument("--relay-avia", action="store_true")
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    rclpy.init()
    node = FastLio2Bridge(odom_topic=args.odom_topic, relay_avia=args.relay_avia)

    running = True

    def _stop(_signum: int, _frame: FrameType | None) -> None:
        nonlocal running
        running = False

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)

    try:
        while running and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        write_outputs(
            node.poses,
            n_relayed=node.n_relayed,
            out_tum=args.out_tum,
            world_frame=args.world_frame,
            body_frame=args.body_frame,
        )
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
