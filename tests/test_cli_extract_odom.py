"""Tests for the m3dgr-extract-odom command."""

from __future__ import annotations

import hashlib
import json
from pathlib import Path
from typing import Any

import numpy as np
import pytest
import yaml
from rosbags.rosbag1 import Writer
from rosbags.typesys import Stores, get_typestore

from m3dgr.cli.extract_odom import main
from m3dgr.io.tum import read_tum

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

    bag_path.parent.mkdir(parents=True, exist_ok=True)
    with Writer(bag_path) as writer:
        conn = writer.add_connection("/odom", "nav_msgs/msg/Odometry", typestore=store)
        for i in range(5):
            t_ns = T0_NS + i * 50_000_000
            msg: Any = odom_cls(
                header=header_cls(
                    seq=i,
                    stamp=time_cls(sec=t_ns // 1_000_000_000, nanosec=t_ns % 1_000_000_000),
                    frame_id="odom_combined",
                ),
                child_frame_id="base_footprint",
                pose=pose_cov(
                    pose=pose_cls(
                        position=point_cls(x=0.5 * i, y=0.0, z=0.0),
                        orientation=quat_cls(x=0.0, y=0.0, z=0.0, w=1.0),
                    ),
                    covariance=cov36,
                ),
                twist=twist_cov(
                    twist=twist_cls(
                        linear=vec3(x=1.0, y=0.0, z=0.0), angular=vec3(x=0.0, y=0.0, z=0.0)
                    ),
                    covariance=cov36,
                ),
            )
            writer.write(conn, t_ns, store.serialize_ros1(msg, "nav_msgs/msg/Odometry"))


def _write_config(tmp_path: Path, bag: Path) -> Path:
    cfg = {
        "bag": str(bag),
        "topic": "/odom",
        "world_frame": "odom_combined",
        "body_frame": "base_footprint",
        "output_dir": str(tmp_path / "odom_runs"),
    }
    path = tmp_path / "odom.yaml"
    path.write_text(yaml.safe_dump(cfg))
    return path


def _write_sums(tmp_path: Path, bag: Path) -> Path:
    sums = tmp_path / "SHA256SUMS"
    digest = hashlib.sha256(bag.read_bytes()).hexdigest()
    sums.write_text(f"{digest} *{bag.relative_to(tmp_path).as_posix()}\n")
    return sums


def test_extract_odom_writes_tum_config_and_provenance(tmp_path: Path) -> None:
    bag = tmp_path / "data" / "odom.bag"
    _write_odom_bag(bag)
    cfg = _write_config(tmp_path, bag)
    sums = _write_sums(tmp_path, bag)

    main([str(cfg), "--sums", str(sums)])

    (run,) = (tmp_path / "odom_runs").iterdir()
    assert run.name.startswith("odom_")
    assert (run / "config.yaml").read_text() == cfg.read_text()
    traj = read_tum(run / "trajectory.tum", "odom_combined", "base_footprint")
    assert len(traj) == 5

    record = json.loads((run / "run.json").read_text())
    assert record["poses"] == 5
    assert record["path_length_m"] == pytest.approx(2.0)
    assert record["end_distance_from_start_m"] == pytest.approx(2.0)
    assert len(record["git_commit"]) == 40


def test_extract_odom_rejects_missing_checksum_or_typo(tmp_path: Path) -> None:
    bag = tmp_path / "data" / "odom.bag"
    _write_odom_bag(bag)
    cfg = _write_config(tmp_path, bag)
    sums = tmp_path / "SHA256SUMS"
    sums.write_text("0" * 64 + " *data/other.bag\n")

    with pytest.raises(KeyError):
        main([str(cfg), "--sums", str(sums)])
    assert not (tmp_path / "odom_runs").exists()

    bad = tmp_path / "bad.yaml"
    bad.write_text(cfg.read_text().replace("body_frame", "body_farme"))
    with pytest.raises(ValueError, match="body_farme"):
        main([str(bad), "--sums", str(sums)])
