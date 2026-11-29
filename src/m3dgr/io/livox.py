"""Read Livox ``CustomMsg`` LiDAR scans from a ROS 1 or ROS 2 bag.

Handles both ``livox_ros_driver/msg/CustomMsg`` (Avia) and
``livox_ros_driver2/msg/CustomMsg`` (Mid-360), which have identical fields.
Facts this module relies on are measured in docs/data.md:

- A point's time is ``header.stamp + offset_time``. ``timebase`` is not used:
  for the Avia it runs on the LiDAR's own clock, not the ROS clock.
- Points at exactly ``(0, 0, 0)`` are placeholders for missing returns. They
  are removed, and the number removed is returned with each scan.
- All Livox topics share ``frame_id = livox_frame``, so the caller names the
  sensor frame for the topic.
"""

from __future__ import annotations

from collections.abc import Iterator
from pathlib import Path
from typing import Any, NamedTuple

import numpy as np
from rosbags.highlevel import AnyReader

from m3dgr.core.types import LidarScan

LIVOX_MSGTYPES = frozenset(
    {"livox_ros_driver/msg/CustomMsg", "livox_ros_driver2/msg/CustomMsg"},
)


class DecodedScan(NamedTuple):
    """A scan and the number of ``(0, 0, 0)`` placeholder points removed from it."""

    scan: LidarScan
    n_zero_points: int


def scan_from_livox_msg(msg: Any, frame: str) -> DecodedScan:
    """Convert a deserialised Livox ``CustomMsg`` into a :class:`LidarScan`.

    Args:
        msg: The message, as deserialised by rosbags.
        frame: Sensor frame name to attach to the points.

    Raises:
        ValueError: If ``point_num`` disagrees with the number of points.
    """
    points = msg.points
    if msg.point_num != len(points):
        raise ValueError(f"point_num {msg.point_num} != {len(points)} points in message")
    stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
    xyz = np.array([(p.x, p.y, p.z) for p in points], dtype=np.float64).reshape(-1, 3)
    offset_ns = np.array([p.offset_time for p in points], dtype=np.int64)
    zero = (xyz == 0.0).all(axis=1)
    keep = ~zero
    scan = LidarScan(
        stamp_ns=stamp_ns,
        frame=frame,
        points=xyz[keep],
        point_time_ns=stamp_ns + offset_ns[keep],
    )
    return DecodedScan(scan, int(zero.sum()))


def read_livox_scans(bag: Path, topic: str, frame: str) -> Iterator[DecodedScan]:
    """Yield every scan on ``topic``, in recording order.

    Args:
        bag: Path to a ROS 1 bag file or a ROS 2 bag directory.
        topic: A topic carrying a Livox ``CustomMsg`` type.
        frame: Sensor frame name to attach to the points.

    Raises:
        ValueError: If the topic is missing or does not carry a Livox type.
    """
    with AnyReader([bag]) as reader:
        conns = [c for c in reader.connections if c.topic == topic]
        # An empty list would make rosbags yield every message in the bag.
        if not conns:
            raise ValueError(f"topic {topic!r} not in {bag}")
        for conn in conns:
            if conn.msgtype not in LIVOX_MSGTYPES:
                raise ValueError(f"topic {topic!r} has type {conn.msgtype}, not a Livox CustomMsg")
        for conn, _, raw in reader.messages(connections=conns):
            yield scan_from_livox_msg(reader.deserialize(raw, conn.msgtype), frame)
