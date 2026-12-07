"""Prepare PointCloud2 MCAP caches and finalize GLIM outputs for M3DGR.

GLIM's offline ``glim_rosbag`` binary requires ``sensor_msgs/msg/PointCloud2``
and ``sensor_msgs/msg/Imu`` topics, whereas ``data/interim/Outdoor01_ros2``
stores LiDAR scans as Livox ``CustomMsg``. This script:

1. ``prepare``: unpacks Livox ``CustomMsg`` CDR payloads with vectorized NumPy,
   drops ``(0, 0, 0)`` placeholder returns, writes ``x, y, z, intensity, time``
   (``float32`` seconds relative to ``header.stamp``) as ``PointCloud2`` plus
   verbatim IMU messages into a compact MCAP cache directory under
   ``outputs/glim/_cache/<sensor>/``.
2. ``finalize``: validates ``dump/traj_lidar.txt`` from ``glim_rosbag``, writes
   standard ``trajectory.tum`` via :mod:`m3dgr.io.tum`, and records
   provenance/summary metrics in ``run.json``.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import logging
import re
import sys
from dataclasses import dataclass
from datetime import UTC, datetime
from pathlib import Path
from typing import Any, Literal

import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.rosbag2 import StoragePlugin, Writer
from rosbags.typesys import Stores, get_typestore

from m3dgr.core.types import LidarScan
from m3dgr.io.livox import DecodedScan
from m3dgr.io.tum import read_tum, write_tum

log = logging.getLogger(__name__)

SensorName = Literal["mid360", "avia"]

CACHE_FORMAT_VERSION = 1
DEFAULT_INPUT_BAG = Path("data/interim/Outdoor01_ros2")
DEFAULT_OUTPUT_ROOT = Path("outputs/glim")
DEFAULT_SUMS_PATH = Path("data/SHA256SUMS")

# Wire layout of Livox CustomPoint inside a ROS 2 CDR array:
# uint32 offset_time, float32 x, y, z, uint8 reflectivity, tag, line, plus 1 B
# inter-element alignment padding before the next uint32 offset_time.
_CUSTOM_POINT_CDR_DTYPE = np.dtype(
    [
        ("offset_time", "<u4"),
        ("x", "<f4"),
        ("y", "<f4"),
        ("z", "<f4"),
        ("reflectivity", "u1"),
        ("tag", "u1"),
        ("line", "u1"),
        ("_pad", "u1"),
    ]
)

_TYPESTORE = get_typestore(Stores.ROS2_JAZZY)
_POINTCLOUD2_TYPE = _TYPESTORE.types["sensor_msgs/msg/PointCloud2"]
_POINTFIELD_TYPE = _TYPESTORE.types["sensor_msgs/msg/PointField"]
_HEADER_TYPE = _TYPESTORE.types["std_msgs/msg/Header"]
_TIME_TYPE = _TYPESTORE.types["builtin_interfaces/msg/Time"]
_FLOAT32_DATATYPE = 7  # sensor_msgs/PointField.FLOAT32

_POINT_FIELDS = [
    _POINTFIELD_TYPE(name="x", offset=0, datatype=_FLOAT32_DATATYPE, count=1),
    _POINTFIELD_TYPE(name="y", offset=4, datatype=_FLOAT32_DATATYPE, count=1),
    _POINTFIELD_TYPE(name="z", offset=8, datatype=_FLOAT32_DATATYPE, count=1),
    _POINTFIELD_TYPE(name="intensity", offset=12, datatype=_FLOAT32_DATATYPE, count=1),
    _POINTFIELD_TYPE(name="time", offset=16, datatype=_FLOAT32_DATATYPE, count=1),
]


@dataclass(frozen=True)
class SensorSpec:
    """Topic and frame mapping for one Livox sensor."""

    sensor: SensorName
    lidar_topic: str
    imu_topic: str
    points_topic: str
    lidar_frame: str
    imu_frame: str


SENSOR_SPECS: dict[SensorName, SensorSpec] = {
    "mid360": SensorSpec(
        sensor="mid360",
        lidar_topic="/livox/mid360/lidar",
        imu_topic="/livox/mid360/imu",
        points_topic="/livox/mid360/points",
        lidar_frame="mid360_lidar",
        imu_frame="mid360_imu",
    ),
    "avia": SensorSpec(
        sensor="avia",
        lidar_topic="/livox/avia/lidar",
        imu_topic="/livox/avia/imu",
        points_topic="/livox/avia/points",
        lidar_frame="avia_lidar",
        imu_frame="avia_imu",
    ),
}


def decode_livox_cdr(raw: bytes, frame: str) -> tuple[DecodedScan, np.ndarray]:
    """Decode a ROS 2 CDR Livox ``CustomMsg`` into ``DecodedScan`` plus reflectivity.

    Matches :func:`m3dgr.io.livox.scan_from_livox_msg` while running ~100x faster
    on full 4,116-scan bags by reading the CDR ``CustomPoint[]`` array in one
    NumPy view instead of allocating 20,000 Python objects per scan.

    Raises:
        ValueError: If the CDR encapsulation is not little-endian or counts disagree.
    """
    if len(raw) < 28:
        raise ValueError(f"CustomMsg CDR payload too short ({len(raw)} bytes)")
    # Bytes 0..3 hold CDR encapsulation (0x00, 0x01 for little-endian CDR).
    if raw[1] != 1:
        raise ValueError(f"unsupported CDR endianness byte {raw[1]:#x} (expected 0x01)")

    sec = int.from_bytes(raw[4:8], "little", signed=True)
    nsec = int.from_bytes(raw[8:12], "little", signed=False)
    frame_len = int.from_bytes(raw[12:16], "little", signed=False)
    pos = 16 + frame_len
    # CDR alignments are measured after the 4-byte encapsulation header;
    # uint64 timebase aligns to 8 bytes.
    pos += (-(pos - 4)) % 8
    if pos + 20 > len(raw):
        raise ValueError(f"truncated CustomMsg header at offset {pos} (len={len(raw)})")

    point_num = int.from_bytes(raw[pos + 8 : pos + 12], "little", signed=False)
    seq_len = int.from_bytes(raw[pos + 16 : pos + 20], "little", signed=False)
    if point_num != seq_len:
        raise ValueError(f"point_num {point_num} != {seq_len} points in CustomMsg CDR")

    pts_off = pos + 20
    # Final CustomPoint in CDR omits the 1-byte trailing padding byte.
    expected_min_len = pts_off + (0 if seq_len == 0 else (seq_len - 1) * 20 + 19)
    if len(raw) < expected_min_len:
        raise ValueError(
            f"truncated CustomMsg point array: {len(raw)} bytes < expected {expected_min_len}"
        )

    if seq_len == 0:
        empty_scan = LidarScan(
            stamp_ns=sec * 1_000_000_000 + nsec,
            frame=frame,
            points=np.empty((0, 3), dtype=np.float64),
            point_time_ns=np.empty((0,), dtype=np.int64),
        )
        return DecodedScan(empty_scan, 0), np.empty((0,), dtype=np.float32)

    # Pad 1 byte so the final 19-byte element fits cleanly into the 20-byte dtype.
    arr = np.frombuffer(raw[pts_off:] + b"\x00", dtype=_CUSTOM_POINT_CDR_DTYPE, count=seq_len)
    xyz = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(np.float64)
    zero = (xyz == 0.0).all(axis=1)
    keep = ~zero

    stamp_ns = sec * 1_000_000_000 + nsec
    offset_ns = arr["offset_time"][keep].astype(np.int64)
    scan = LidarScan(
        stamp_ns=stamp_ns,
        frame=frame,
        points=xyz[keep],
        point_time_ns=stamp_ns + offset_ns,
    )
    reflectivity = arr["reflectivity"][keep].astype(np.float32)
    return DecodedScan(scan, int(zero.sum())), reflectivity


def pack_pointcloud2_cdr(
    scan: LidarScan,
    reflectivity: np.ndarray,
) -> bytes:
    """Serialize a :class:`LidarScan` to ROS 2 CDR ``sensor_msgs/msg/PointCloud2``."""
    n_points = int(scan.points.shape[0])
    packed = np.empty((n_points, 5), dtype="<f4")
    packed[:, :3] = scan.points.astype("<f4", copy=False)
    packed[:, 3] = reflectivity.astype("<f4", copy=False)
    packed[:, 4] = ((scan.point_time_ns - scan.stamp_ns) * 1e-9).astype("<f4")

    msg = _POINTCLOUD2_TYPE(
        header=_HEADER_TYPE(
            stamp=_TIME_TYPE(
                sec=int(scan.stamp_ns // 1_000_000_000),
                nanosec=int(scan.stamp_ns % 1_000_000_000),
            ),
            frame_id=scan.frame,
        ),
        height=1,
        width=n_points,
        fields=_POINT_FIELDS,
        is_bigendian=False,
        point_step=20,
        row_step=20 * n_points,
        data=packed.view(np.uint8).ravel(),
        is_dense=True,
    )
    return bytes(_TYPESTORE.serialize_cdr(msg, "sensor_msgs/msg/PointCloud2"))


def _bag_fingerprint(bag_dir: Path) -> list[dict[str, Any]]:
    """Return lightweight (name, size, mtime_ns) metadata for files in ``bag_dir``."""
    entries: list[dict[str, Any]] = []
    for child in sorted(bag_dir.iterdir()):
        if child.is_file():
            st = child.stat()
            entries.append({"name": child.name, "size": st.st_size, "mtime_ns": st.st_mtime_ns})
    return entries


def _cache_is_valid(
    cache_dir: Path,
    sensor: SensorName,
    input_bag: Path,
    max_scans: int | None,
) -> bool:
    manifest_path = cache_dir / "manifest.json"
    metadata_path = cache_dir / "metadata.yaml"
    if not manifest_path.is_file() or not metadata_path.is_file():
        return False
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    return bool(
        manifest.get("format_version") == CACHE_FORMAT_VERSION
        and manifest.get("sensor") == sensor
        and manifest.get("max_scans") == max_scans
        and manifest.get("input_bag") == str(input_bag)
        and manifest.get("input_files") == _bag_fingerprint(input_bag)
    )


def prepare_glim_bag(
    sensor: SensorName,
    input_bag: Path,
    output_dir: Path,
    max_scans: int | None = None,
    imu_topic: str | None = None,
) -> Path:
    """Convert ``input_bag`` LiDAR ``CustomMsg`` + ``Imu`` into an MCAP bag for GLIM.

    If ``output_dir`` already contains a matching ``manifest.json`` and
    ``metadata.yaml``, the existing MCAP cache is reused without rewriting.
    """
    spec = SENSOR_SPECS[sensor]
    src_imu_topic = imu_topic or spec.imu_topic
    if _cache_is_valid(output_dir, sensor, input_bag, max_scans):
        log.info("Reusing existing PointCloud2 MCAP cache: %s", output_dir)
        return output_dir

    if output_dir.exists():
        raise FileExistsError(
            f"{output_dir} already exists and does not match the current cache manifest; "
            "pass a fresh --output directory."
        )

    output_dir.parent.mkdir(parents=True, exist_ok=True)
    scans_written = 0
    imu_written = 0
    zero_points_dropped = 0
    last_lidar_record_ns: int | None = None

    with (
        AnyReader([input_bag]) as reader,
        Writer(output_dir, version=9, storage_plugin=StoragePlugin.MCAP) as writer,
    ):
        lidar_conns = [c for c in reader.connections if c.topic == spec.lidar_topic]
        imu_conns = [c for c in reader.connections if c.topic == src_imu_topic]
        if not lidar_conns:
            raise ValueError(f"missing LiDAR topic {spec.lidar_topic!r} in {input_bag}")
        if not imu_conns:
            raise ValueError(f"missing IMU topic {src_imu_topic!r} in {input_bag}")

        pts_conn = writer.add_connection(
            spec.points_topic,
            "sensor_msgs/msg/PointCloud2",
            typestore=_TYPESTORE,
        )
        imu_out_conn = writer.add_connection(
            spec.imu_topic,
            "sensor_msgs/msg/Imu",
            typestore=_TYPESTORE,
        )

        # Keep IMU up through the last written LiDAR scan when max_scans is set,
        # buffering IMU messages only after scan limit is reached is unnecessary
        # because bags are time-ordered; allow a small trailing tail for deskew.
        stop_record_ns: int | None = None
        for conn, timestamp, raw in reader.messages(connections=[*lidar_conns, *imu_conns]):
            if conn.topic == spec.lidar_topic:
                if max_scans is not None and scans_written >= max_scans:
                    continue
                decoded, refl = decode_livox_cdr(raw, frame=spec.lidar_frame)
                zero_points_dropped += decoded.n_zero_points
                pc2_raw = pack_pointcloud2_cdr(decoded.scan, refl)
                writer.write(pts_conn, timestamp, pc2_raw)
                scans_written += 1
                last_lidar_record_ns = timestamp
                if max_scans is not None and scans_written >= max_scans:
                    stop_record_ns = timestamp + 250_000_000  # 250 ms IMU tail
            else:
                if stop_record_ns is not None and timestamp > stop_record_ns:
                    break
                writer.write(imu_out_conn, timestamp, raw)
                imu_written += 1

    manifest = {
        "format_version": CACHE_FORMAT_VERSION,
        "sensor": sensor,
        "input_bag": str(input_bag),
        "input_files": _bag_fingerprint(input_bag),
        "max_scans": max_scans,
        "scans_written": scans_written,
        "imu_written": imu_written,
        "zero_points_dropped": zero_points_dropped,
        "last_lidar_record_ns": last_lidar_record_ns,
        "points_topic": spec.points_topic,
        "imu_topic": spec.imu_topic,
        "created_utc": datetime.now(UTC).isoformat(),
    }
    (output_dir / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    log.info(
        "Prepared %s: %d PointCloud2 scans, %d IMU msgs, %d zero points dropped",
        output_dir,
        scans_written,
        imu_written,
        zero_points_dropped,
    )
    return output_dir


def _sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        while chunk := f.read(1 << 20):
            h.update(chunk)
    return h.hexdigest()


def _load_sums(path: Path) -> dict[str, str]:
    if not path.is_file():
        return {}
    sums: dict[str, str] = {}
    for line in path.read_text(encoding="utf-8").splitlines():
        parts = line.split()
        if len(parts) >= 2:
            sums[parts[1].lstrip("./")] = parts[0]
    return sums


def _parse_glim_log(log_path: Path) -> dict[str, Any]:
    """Extract submap count and loop/warning counts from GLIM stdout log if present."""
    if not log_path.is_file():
        return {}
    text = log_path.read_text(encoding="utf-8", errors="replace")
    submaps = re.findall(r"submap|insert.*submap|num_submaps", text, flags=re.IGNORECASE)
    warnings = [ln for ln in text.splitlines() if "[warning]" in ln]
    errors = [ln for ln in text.splitlines() if "[error]" in ln or "[critical]" in ln]
    return {
        "warning_count": len(warnings),
        "error_count": len(errors),
        "submap_log_mentions": len(submaps),
        "warnings_sample": warnings[:10],
        "errors_sample": errors[:10],
    }


def finalize_glim_dump(
    sensor: SensorName,
    run_dir: Path,
    config_dir: Path,
    bag_cache_dir: Path,
    *,
    sums_path: Path | None = None,
    git_commit: str | None = None,
    git_dirty: bool = False,
    wall_time_s: float | None = None,
) -> Path:
    """Validate ``run_dir/dump/traj_lidar.txt``, write ``trajectory.tum`` and ``run.json``."""
    spec = SENSOR_SPECS[sensor]
    dump_traj = run_dir / "dump" / "traj_lidar.txt"
    if not dump_traj.is_file():
        raise FileNotFoundError(f"GLIM did not write {dump_traj}")

    traj = read_tum(dump_traj, world_frame="map", body_frame=spec.lidar_frame)
    out_tum = run_dir / "trajectory.tum"
    write_tum(traj, out_tum)

    dump_dir = run_dir / "dump"
    submap_dirs = [p for p in dump_dir.iterdir() if p.is_dir() and p.name.isdigit()]

    manifest: dict[str, Any] = {}
    manifest_file = bag_cache_dir / "manifest.json"
    if manifest_file.is_file():
        manifest = json.loads(manifest_file.read_text(encoding="utf-8"))

    run_meta = {
        "method": "glim",
        "sensor": sensor,
        "git_commit": git_commit,
        "git_dirty": git_dirty,
        "config_dir": str(config_dir),
        "bag_cache_dir": str(bag_cache_dir),
        "bag_cache_manifest": manifest,
        "data_sha256sums": _load_sums(sums_path) if sums_path is not None else {},
        "trajectory_tum": str(out_tum),
        "trajectory_sha256": _sha256_file(out_tum),
        "pose_count": len(traj.stamps_ns),
        "submap_dump_dirs": len(submap_dirs),
        "start_stamp_ns": int(traj.stamps_ns[0]),
        "end_stamp_ns": int(traj.stamps_ns[-1]),
        "duration_s": round(float(traj.stamps_ns[-1] - traj.stamps_ns[0]) * 1e-9, 3),
        "wall_time_s": round(wall_time_s, 2) if wall_time_s is not None else None,
        "log_summary": _parse_glim_log(run_dir / "glim.log"),
        "finalized_utc": datetime.now(UTC).isoformat(),
    }
    (run_dir / "run.json").write_text(json.dumps(run_meta, indent=2) + "\n")
    log.info(
        "Finalized %s: %d poses, %d dumped submap dirs, duration=%s s",
        out_tum,
        len(traj.stamps_ns),
        len(submap_dirs),
        run_meta["duration_s"],
    )
    return out_tum


def main(argv: list[str] | None = None) -> int:
    """CLI entry point for ``prepare`` and ``finalize``."""
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)

    p_prep = sub.add_parser("prepare", help="Prepare PointCloud2+IMU MCAP cache for GLIM.")
    p_prep.add_argument("--sensor", choices=tuple(SENSOR_SPECS), required=True)
    p_prep.add_argument("--input-bag", type=Path, default=DEFAULT_INPUT_BAG)
    p_prep.add_argument("--output", type=Path, required=True)
    p_prep.add_argument("--max-scans", type=int, default=None)

    p_fin = sub.add_parser("finalize", help="Convert GLIM dump/traj_lidar.txt -> trajectory.tum.")
    p_fin.add_argument("--sensor", choices=tuple(SENSOR_SPECS), required=True)
    p_fin.add_argument("--run-dir", type=Path, required=True)
    p_fin.add_argument("--config-dir", type=Path, required=True)
    p_fin.add_argument("--bag-cache", type=Path, required=True)
    p_fin.add_argument("--sums", type=Path, default=DEFAULT_SUMS_PATH)
    p_fin.add_argument("--git-commit", type=str, default=None)
    p_fin.add_argument("--git-dirty", action="store_true")
    p_fin.add_argument("--wall-time-s", type=float, default=None)

    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    if args.command == "prepare":
        prepare_glim_bag(
            sensor=args.sensor,
            input_bag=args.input_bag,
            output_dir=args.output,
            max_scans=args.max_scans,
        )
    else:
        finalize_glim_dump(
            sensor=args.sensor,
            run_dir=args.run_dir,
            config_dir=args.config_dir,
            bag_cache_dir=args.bag_cache,
            sums_path=args.sums,
            git_commit=args.git_commit,
            git_dirty=args.git_dirty,
            wall_time_s=args.wall_time_s,
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
