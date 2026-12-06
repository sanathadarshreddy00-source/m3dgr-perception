"""Read wheel-odometry speeds and trajectories from a ROS bag."""

from __future__ import annotations

from collections.abc import Iterator
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray
from rosbags.highlevel import AnyReader
from scipy.spatial.transform import Rotation

from m3dgr.core.types import Trajectory


def _iter_odom_messages(bag: Path, topic: str) -> Iterator[tuple[int, Any]]:
    with AnyReader([bag]) as reader:
        conns = [c for c in reader.connections if c.topic == topic]
        # An empty list would make rosbags yield every message in the bag.
        if not conns:
            raise ValueError(f"topic {topic!r} not in {bag}")
        count = 0
        for conn, _, raw in reader.messages(connections=conns):
            count += 1
            # Deserialised message classes are built at run time from bag definitions.
            msg: Any = reader.deserialize(raw, conn.msgtype)
            stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            yield stamp_ns, msg
        if count == 0:
            raise ValueError(f"topic {topic!r} in {bag} has no messages")


def read_odom_speeds(
    bag: Path,
    topic: str = "/odom",
) -> tuple[NDArray[np.int64], NDArray[np.float64], NDArray[np.float64]]:
    """Read ``nav_msgs/Odometry`` timestamps and speeds from ``topic`` in ``bag``.

    Returns:
        ``(stamps_ns, linear_speed_mps, angular_speed_radps)`` where
        ``linear_speed_mps = hypot(twist.linear.x, twist.linear.y)`` and
        ``angular_speed_radps = abs(twist.angular.z)``.

    Raises:
        ValueError: If ``topic`` is absent from ``bag`` or contains no messages.
    """
    stamps: list[int] = []
    linear_mps: list[float] = []
    angular_radps: list[float] = []

    for stamp_ns, msg in _iter_odom_messages(bag, topic):
        stamps.append(stamp_ns)
        linear_mps.append(float(np.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)))
        angular_radps.append(float(abs(msg.twist.twist.angular.z)))

    return (
        np.array(stamps, dtype=np.int64),
        np.array(linear_mps, dtype=np.float64),
        np.array(angular_radps, dtype=np.float64),
    )


def read_odom_trajectory(
    bag: Path,
    topic: str = "/odom",
    world_frame: str = "odom_combined",
    body_frame: str = "base_footprint",
) -> Trajectory:
    """Read ``nav_msgs/Odometry`` poses from ``topic`` in ``bag`` as ``T_<world>_<body>``.

    Raises:
        ValueError: If ``topic`` is absent, empty, or timestamps are not strictly increasing.
    """
    stamps: list[int] = []
    positions: list[tuple[float, float, float]] = []
    quats_xyzw: list[tuple[float, float, float, float]] = []

    for stamp_ns, msg in _iter_odom_messages(bag, topic):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        stamps.append(stamp_ns)
        positions.append((float(p.x), float(p.y), float(p.z)))
        quats_xyzw.append((float(q.x), float(q.y), float(q.z), float(q.w)))

    T = np.tile(np.eye(4, dtype=np.float64), (len(stamps), 1, 1))
    T[:, :3, :3] = Rotation.from_quat(np.array(quats_xyzw, dtype=np.float64)).as_matrix()
    T[:, :3, 3] = np.array(positions, dtype=np.float64)
    return Trajectory(
        stamps_ns=np.array(stamps, dtype=np.int64),
        T_world_body=T,
        world_frame=world_frame,
        body_frame=body_frame,
    )
