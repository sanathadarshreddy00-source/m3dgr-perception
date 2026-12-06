"""Tests for the m3dgr-evaluate command and evaluation pipeline."""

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
from scipy.spatial.transform import Rotation

from m3dgr.cli.evaluate import main
from m3dgr.core.types import Trajectory
from m3dgr.io.tum import write_tum

T0_NS = 1_735_900_000_000_000_000


def _write_synthetic_odom_bag(bag_path: Path, duration_s: int = 30) -> None:
    store = get_typestore(Stores.ROS1_NOETIC)
    t = store.types
    time_cls = t["builtin_interfaces/msg/Time"]
    header_cls = t["std_msgs/msg/Header"]
    vec3 = t["geometry_msgs/msg/Vector3"]
    quat = t["geometry_msgs/msg/Quaternion"]
    point = t["geometry_msgs/msg/Point"]
    pose = t["geometry_msgs/msg/Pose"]
    pose_cov = t["geometry_msgs/msg/PoseWithCovariance"]
    twist = t["geometry_msgs/msg/Twist"]
    twist_cov = t["geometry_msgs/msg/TwistWithCovariance"]
    odom_cls = t["nav_msgs/msg/Odometry"]
    cov36 = np.zeros(36, dtype=np.float64)

    bag_path.parent.mkdir(parents=True, exist_ok=True)
    with Writer(bag_path) as writer:
        conn = writer.add_connection("/odom", "nav_msgs/msg/Odometry", typestore=store)
        for sec in range(duration_s + 1):
            t_ns = T0_NS + sec * 1_000_000_000
            if sec < 5:
                v, w = 0.0, 0.0
            elif sec < 20:
                v, w = 1.0, 0.0
            else:
                v, w = 1.0, 0.25
            msg: Any = odom_cls(
                header=header_cls(
                    seq=sec,
                    stamp=time_cls(sec=t_ns // 1_000_000_000, nanosec=t_ns % 1_000_000_000),
                    frame_id="odom_combined",
                ),
                child_frame_id="base_link",
                pose=pose_cov(
                    pose=pose(
                        position=point(x=0.0, y=0.0, z=0.0),
                        orientation=quat(x=0.0, y=0.0, z=0.0, w=1.0),
                    ),
                    covariance=cov36,
                ),
                twist=twist_cov(
                    twist=twist(linear=vec3(x=v, y=0.0, z=0.0), angular=vec3(x=0.0, y=0.0, z=w)),
                    covariance=cov36,
                ),
            )
            writer.write(conn, t_ns, store.serialize_ros1(msg, "nav_msgs/msg/Odometry"))


def _write_synthetic_ref_and_est(tmp_path: Path) -> tuple[Path, Path]:
    # 5 Hz reference over 26 s (0..26s), stationary then straight along +x.
    n_ref = 131
    ref_stamps = T0_NS + np.arange(n_ref, dtype=np.int64) * 200_000_000
    ref_t_s = np.arange(n_ref, dtype=np.float64) * 0.2
    x_ref = np.clip(ref_t_s - 4.0, 0.0, None) * 1.0
    ref_xyz = np.column_stack([x_ref, np.zeros_like(x_ref), np.zeros_like(x_ref)])

    ref_path = tmp_path / "data" / "ref.txt"
    ref_path.parent.mkdir(parents=True, exist_ok=True)
    lines: list[str] = []
    for stamp, p in zip(ref_stamps, ref_xyz, strict=True):
        sec_str = f"{stamp // 1_000_000_000}.{stamp % 1_000_000_000:09d}"
        row = f"{sec_str} {p[0]:.6f} {p[1]:.6f} {p[2]:.6f} 0 0 0 1"
        lines.extend([row, row, row])
    ref_path.write_text("\n".join(lines) + "\n")

    # 10 Hz estimate over 28 s rotated + translated relative to ref, with 1% scale error.
    n_est = 281
    est_stamps = T0_NS + np.arange(n_est, dtype=np.int64) * 100_000_000
    est_t_s = np.arange(n_est, dtype=np.float64) * 0.1
    x_est = np.clip(est_t_s - 4.0, 0.0, None) * 1.01
    p_local = np.column_stack([x_est, np.zeros_like(x_est), np.zeros_like(x_est)])
    R = Rotation.from_euler("zyx", [25.0, -10.0, 5.0], degrees=True).as_matrix()
    T = np.tile(np.eye(4, dtype=np.float64), (n_est, 1, 1))
    T[:, :3, :3] = R
    T[:, :3, 3] = p_local @ R.T + np.array([3.0, -4.0, 1.0])
    est_traj = Trajectory(
        stamps_ns=est_stamps, T_world_body=T, world_frame="odom", body_frame="mid360"
    )
    est_path = tmp_path / "est.tum"
    write_tum(est_traj, est_path)
    return ref_path, est_path


def _write_sums(tmp_path: Path, files: list[Path]) -> Path:
    sums = tmp_path / "SHA256SUMS"
    lines = [
        f"{hashlib.sha256(f.read_bytes()).hexdigest()} *{f.relative_to(tmp_path).as_posix()}"
        for f in files
    ]
    sums.write_text("\n".join(lines) + "\n")
    return sums


def _write_config(tmp_path: Path, bag: Path, ref: Path, est: Path) -> Path:
    cfg = {
        "estimate_tum": str(est),
        "estimate_world_frame": "odom",
        "estimate_body_frame": "mid360",
        "reference_txt": str(ref),
        "bag": str(bag),
        "odom_topic": "/odom",
        "output_dir": str(tmp_path / "eval_runs"),
        "with_scale": False,
        "lever_arm_body_m": [0.0, 0.0, 0.0],
        "rpe_deltas_m": [10.0],
        "segment_thresholds": {
            "min_moving_speed_mps": 0.05,
            "min_turn_rate_radps": 0.10,
        },
    }
    path = tmp_path / "eval.yaml"
    path.write_text(yaml.safe_dump(cfg))
    return path


def test_evaluate_cli_writes_metrics_provenance_and_plots(tmp_path: Path) -> None:
    bag = tmp_path / "data" / "odom.bag"
    _write_synthetic_odom_bag(bag)
    ref, est = _write_synthetic_ref_and_est(tmp_path)
    sums = _write_sums(tmp_path, [bag, ref])
    cfg = _write_config(tmp_path, bag, ref, est)

    main([str(cfg), "--sums", str(sums)])

    (run,) = (tmp_path / "eval_runs").iterdir()
    assert run.name.startswith("eval_")
    assert (run / "config.yaml").read_text() == cfg.read_text()

    metrics = json.loads((run / "metrics.json").read_text())
    assert metrics["matched_poses"] == 131
    assert metrics["dropped_outside_span"] == 0
    assert metrics["reference_raw_rows"] == 393
    assert metrics["reference_triplets"] == 131
    assert metrics["rpe_m"]["10"]["rms_m"] == pytest.approx(0.10, abs=1e-6)
    assert "stationary" in metrics["ate_by_segment"]
    assert "straight" in metrics["ate_by_segment"]
    assert "turning" in metrics["ate_by_segment"]

    record = json.loads((run / "run.json").read_text())
    assert len(record["git_commit"]) == 40
    assert len(record["plots"]) == 3
    for rel in record["plots"]:
        plot_file = run / rel
        assert plot_file.is_file()
        assert plot_file.stat().st_size > 0


def test_evaluate_cli_fails_without_checksum_or_on_typo(tmp_path: Path) -> None:
    bag = tmp_path / "data" / "odom.bag"
    _write_synthetic_odom_bag(bag)
    ref, est = _write_synthetic_ref_and_est(tmp_path)
    cfg = _write_config(tmp_path, bag, ref, est)
    sums = tmp_path / "SHA256SUMS"
    sums.write_text("0" * 64 + " *data/other.bag\n")

    with pytest.raises(KeyError):
        main([str(cfg), "--sums", str(sums)])
    assert not (tmp_path / "eval_runs").exists()

    bad_cfg = tmp_path / "bad.yaml"
    bad_cfg.write_text(cfg.read_text().replace("with_scale", "with_scael"))
    with pytest.raises(ValueError, match="with_scael"):
        main([str(bad_cfg), "--sums", str(sums)])
