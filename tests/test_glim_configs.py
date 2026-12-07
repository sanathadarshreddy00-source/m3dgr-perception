"""Validation tests for GLIM configs, evaluation YAMLs, and MCAP adapter."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any

import numpy as np
import pytest
import yaml
from conftest import REPO
from prepare_glim_bag import (
    SENSOR_SPECS,
    SensorName,
    decode_livox_cdr,
    finalize_glim_dump,
    pack_pointcloud2_cdr,
    prepare_glim_bag,
)
from rosbags.highlevel import AnyReader

from m3dgr.io.livox import scan_from_livox_msg
from m3dgr.io.tum import read_tum
from m3dgr.pipelines.evaluation import EvaluationConfig

SHARED_CPU_FILES = (
    "config.json",
    "config_logging.json",
    "config_preprocess.json",
    "config_odometry_cpu.json",
    "config_sub_mapping_cpu.json",
    "config_global_mapping_cpu.json",
)


def _load_json(path: Path) -> dict[str, Any]:
    data = json.loads(path.read_text(encoding="utf-8"))
    assert isinstance(data, dict)
    return data


@pytest.mark.parametrize(
    ("sensor", "expected_acc_scale", "expected_t_lidar_imu"),
    [
        ("mid360", 9.80665, [0.011, 0.02329, -0.04412, 0.0, 0.0, 0.0, 1.0]),
        ("avia", 1.0, [-0.04165, -0.02326, 0.0284, 0.0, 0.0, 0.0, 1.0]),
    ],
)
def test_glim_sensor_configs(
    sensor: SensorName,
    expected_acc_scale: float,
    expected_t_lidar_imu: list[float],
) -> None:
    cfg_dir = REPO / "configs" / "glim" / sensor
    spec = SENSOR_SPECS[sensor]

    global_cfg = _load_json(cfg_dir / "config.json")["global"]
    assert global_cfg["config_odometry"] == "config_odometry_cpu.json"
    assert global_cfg["config_sub_mapping"] == "config_sub_mapping_cpu.json"
    assert global_cfg["config_global_mapping"] == "config_global_mapping_cpu.json"

    ros_cfg = _load_json(cfg_dir / "config_ros.json")["glim_ros"]
    assert ros_cfg["enable_local_mapping"] is True
    assert ros_cfg["enable_global_mapping"] is True
    assert ros_cfg["acc_scale"] == pytest.approx(expected_acc_scale)
    assert ros_cfg["imu_topic"] == spec.imu_topic
    assert ros_cfg["points_topic"] == spec.points_topic
    assert ros_cfg["imu_frame_id"] == spec.imu_frame
    assert ros_cfg["lidar_frame_id"] == spec.lidar_frame
    extensions = ros_cfg["extension_modules"]
    assert "libstandard_viewer.so" not in extensions
    assert "librviz_viewer.so" not in extensions

    sensors_cfg = _load_json(cfg_dir / "config_sensors.json")["sensors"]
    t_li = sensors_cfg["T_lidar_imu"]
    assert t_li == pytest.approx(expected_t_lidar_imu)
    assert math.isclose(sum(v * v for v in t_li[3:]), 1.0, abs_tol=1e-9)

    prep_cfg = _load_json(cfg_dir / "config_preprocess.json")["preprocess"]
    assert prep_cfg["distance_near_thresh"] == pytest.approx(1.0)
    assert prep_cfg["distance_far_thresh"] == pytest.approx(100.0)

    odom_cfg = _load_json(cfg_dir / "config_odometry_cpu.json")["odometry_estimation"]
    assert odom_cfg["so_name"] == "libodometry_estimation_cpu.so"

    sub_cfg = _load_json(cfg_dir / "config_sub_mapping_cpu.json")["sub_mapping"]
    assert sub_cfg["keyframe_update_strategy"] == "DISPLACEMENT"
    assert sub_cfg["keyframe_update_interval_trans"] == pytest.approx(0.5)
    assert sub_cfg["keyframe_update_interval_rot"] == pytest.approx(0.5)


def test_glim_shared_cpu_configs_match_across_sensors() -> None:
    mid_dir = REPO / "configs" / "glim" / "mid360"
    avia_dir = REPO / "configs" / "glim" / "avia"
    for filename in SHARED_CPU_FILES:
        assert _load_json(mid_dir / filename) == _load_json(avia_dir / filename)


@pytest.mark.parametrize("sensor", ["mid360", "avia"])
def test_glim_evaluation_configs_valid(sensor: SensorName) -> None:
    eval_path = REPO / "configs" / "evaluation" / f"glim_{sensor}.yaml"
    cfg = EvaluationConfig.model_validate(yaml.safe_load(eval_path.read_text(encoding="utf-8")))
    assert cfg.estimate_world_frame == "map"
    assert cfg.estimate_body_frame == f"{sensor}_lidar"
    assert cfg.with_scale is False
    assert cfg.lever_arm_body_m == (0.0, 0.0, 0.0)


@pytest.mark.parametrize("sensor", ["mid360", "avia"])
def test_prepare_glim_bag_matches_livox_reader_and_caches(
    sensor: SensorName,
    converted_bag: Path,
    tmp_path: Path,
) -> None:
    spec = SENSOR_SPECS[sensor]
    with AnyReader([converted_bag]) as reader:
        conns = [c for c in reader.connections if c.topic == spec.lidar_topic]
        assert conns
        conn, _, raw = next(reader.messages(connections=conns))
        expected = scan_from_livox_msg(reader.deserialize(raw, conn.msgtype), spec.lidar_frame)

    decoded, refl = decode_livox_cdr(raw, spec.lidar_frame)
    assert decoded.scan.stamp_ns == expected.scan.stamp_ns
    assert decoded.n_zero_points == expected.n_zero_points
    assert np.array_equal(decoded.scan.points, expected.scan.points)
    assert np.array_equal(decoded.scan.point_time_ns, expected.scan.point_time_ns)
    assert refl.shape == (len(decoded.scan.points),)

    # Round-trip pack -> deserialize PointCloud2
    pc2_raw = pack_pointcloud2_cdr(decoded.scan, refl)
    assert len(pc2_raw) > 20 * len(decoded.scan.points)

    # Full prepare + cache reuse on synthetic converted_bag (synthetic bag uses '/imu')
    out_cache = tmp_path / f"cache_{sensor}"
    prepare_glim_bag(
        sensor=sensor,
        input_bag=converted_bag,
        output_dir=out_cache,
        max_scans=2,
        imu_topic="/imu",
    )
    manifest = _load_json(out_cache / "manifest.json")
    assert manifest["scans_written"] == 2
    assert manifest["imu_written"] > 0

    with AnyReader([out_cache]) as out_reader:
        topics = {c.topic: c.msgtype for c in out_reader.connections}
        assert topics[spec.points_topic] == "sensor_msgs/msg/PointCloud2"
        assert topics[spec.imu_topic] == "sensor_msgs/msg/Imu"

    # Calling a second time reuses the cache cleanly without FileExistsError.
    reused = prepare_glim_bag(
        sensor=sensor,
        input_bag=converted_bag,
        output_dir=out_cache,
        max_scans=2,
        imu_topic="/imu",
    )
    assert reused == out_cache


def test_finalize_glim_dump_writes_tum_and_metadata(tmp_path: Path) -> None:
    run_dir = tmp_path / "run"
    dump_dir = run_dir / "dump"
    (dump_dir / "000000").mkdir(parents=True)
    (dump_dir / "000001").mkdir(parents=True)
    (dump_dir / "traj_lidar.txt").write_text(
        "1735888011.020198822 0.0 0.0 0.0 0.0 0.0 0.0 1.0\n"
        "1735888011.120198822 0.1 0.0 0.0 0.0 0.0 0.0 1.0\n",
        encoding="utf-8",
    )
    cache_dir = tmp_path / "cache"
    cache_dir.mkdir()
    (cache_dir / "manifest.json").write_text(json.dumps({"scans_written": 2}), encoding="utf-8")

    out_tum = finalize_glim_dump(
        sensor="mid360",
        run_dir=run_dir,
        config_dir=REPO / "configs" / "glim" / "mid360",
        bag_cache_dir=cache_dir,
        git_commit="deadbeef",
        wall_time_s=4.5,
    )
    traj = read_tum(out_tum, world_frame="map", body_frame="mid360_lidar")
    assert len(traj.stamps_ns) == 2
    run_meta = _load_json(run_dir / "run.json")
    assert run_meta["pose_count"] == 2
    assert run_meta["submap_dump_dirs"] == 2
    assert run_meta["wall_time_s"] == 4.5
