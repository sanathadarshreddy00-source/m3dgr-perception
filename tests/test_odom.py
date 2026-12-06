"""Tests for m3dgr.io.odom."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import numpy as np
import pytest
from rosbags.rosbag1 import Writer
from rosbags.typesys import Stores, get_typestore
from scipy.spatial.transform import Rotation

from m3dgr.io.odom import read_odom_speeds, read_odom_trajectory

T0_NS = 1_735_900_000_000_000_000


def _write_odom_bag(bag_path: Path) -> None:
    store = get_typestore(Stores.ROS1_NOETIC)
    t = store.types
    time_cls = t["builtin_interfaces/msg/Time"]
    header_cls = t["std_msgs/msg/Header"]
    vec3 = t["geometry_msgs/msg/Vector3"]
    quat_cls = t["geometry_msgs/msg/Quaternion"]
    point_cls = t["geometry_msgs/msg/Point"]
    pose_cls = t["geometry_msgs/msg/Pose"]
    pose_cov = t["geometry_msgs/msg/PoseWithCovariance"]
    twist_cls = t["geometry_msgs/msg/Twist"]
    twist_cov = t["geometry_msgs/msg/TwistWithCovariance"]
    odom_cls = t["nav_msgs/msg/Odometry"]
    cov36 = np.zeros(36, dtype=np.float64)

    yaws = [0.0, 0.25, 0.50]
    with Writer(bag_path) as writer:
        conn = writer.add_connection("/odom", "nav_msgs/msg/Odometry", typestore=store)
        for i, yaw in enumerate(yaws):
            t_ns = T0_NS + i * 50_000_000
            q = Rotation.from_euler("z", yaw).as_quat()
            msg: Any = odom_cls(
                header=header_cls(
                    seq=i,
                    stamp=time_cls(sec=t_ns // 1_000_000_000, nanosec=t_ns % 1_000_000_000),
                    frame_id="odom_combined",
                ),
                child_frame_id="base_footprint",
                pose=pose_cov(
                    pose=pose_cls(
                        position=point_cls(x=float(i), y=-0.5 * i, z=0.0),
                        orientation=quat_cls(
                            x=float(q[0]), y=float(q[1]), z=float(q[2]), w=float(q[3])
                        ),
                    ),
                    covariance=cov36,
                ),
                twist=twist_cov(
                    twist=twist_cls(
                        linear=vec3(x=0.6, y=0.8, z=0.0),
                        angular=vec3(x=0.0, y=0.0, z=-0.2),
                    ),
                    covariance=cov36,
                ),
            )
            writer.write(conn, t_ns, store.serialize_ros1(msg, "nav_msgs/msg/Odometry"))


def test_read_odom_speeds_and_trajectory(tmp_path: Path) -> None:
    bag = tmp_path / "odom.bag"
    _write_odom_bag(bag)

    stamps, lin_v, ang_w = read_odom_speeds(bag, "/odom")
    np.testing.assert_array_equal(stamps, T0_NS + np.array([0, 50_000_000, 100_000_000]))
    np.testing.assert_allclose(lin_v, [1.0, 1.0, 1.0])
    np.testing.assert_allclose(ang_w, [0.2, 0.2, 0.2])

    traj = read_odom_trajectory(bag, "/odom", "odom_combined", "base_footprint")
    assert len(traj) == 3
    assert traj.world_frame == "odom_combined"
    assert traj.body_frame == "base_footprint"
    np.testing.assert_allclose(
        traj.T_world_body[:, :3, 3], [[0.0, 0.0, 0.0], [1.0, -0.5, 0.0], [2.0, -1.0, 0.0]]
    )
    np.testing.assert_allclose(
        traj.T_world_body[1, :3, :3],
        Rotation.from_euler("z", 0.25).as_matrix(),
        atol=1e-12,
    )


def test_read_odom_missing_topic_raises(tmp_path: Path) -> None:
    bag = tmp_path / "odom.bag"
    _write_odom_bag(bag)
    with pytest.raises(ValueError, match="/missing"):
        read_odom_speeds(bag, "/missing")
    with pytest.raises(ValueError, match="/missing"):
        read_odom_trajectory(bag, "/missing")
