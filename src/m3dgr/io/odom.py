"""Read wheel-odometry linear and angular speed signals from a ROS bag."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray
from rosbags.highlevel import AnyReader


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

    with AnyReader([bag]) as reader:
        conns = [c for c in reader.connections if c.topic == topic]
        # An empty list would make rosbags yield every message in the bag.
        if not conns:
            raise ValueError(f"topic {topic!r} not in {bag}")
        for conn, _, raw in reader.messages(connections=conns):
            # Deserialised message classes are built at run time from bag definitions.
            msg: Any = reader.deserialize(raw, conn.msgtype)
            stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            stamps.append(stamp_ns)
            linear_mps.append(float(np.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)))
            angular_radps.append(float(abs(msg.twist.twist.angular.z)))

    if not stamps:
        raise ValueError(f"topic {topic!r} in {bag} has no messages")
    return (
        np.array(stamps, dtype=np.int64),
        np.array(linear_mps, dtype=np.float64),
        np.array(angular_radps, dtype=np.float64),
    )
