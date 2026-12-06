"""Validation tests for FAST-LIO2 ROS 2 parameter configs."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import pytest
import yaml

from m3dgr.pipelines.evaluation import EvaluationConfig

REPO_ROOT = Path(__file__).resolve().parents[1]


def _load_ros_params(path: Path) -> dict[str, Any]:
    raw = yaml.safe_load(path.read_text())
    assert isinstance(raw, dict)
    params = raw["/**"]["ros__parameters"]
    assert isinstance(params, dict)
    return params


@pytest.mark.parametrize(
    ("sensor", "expected_lid_topic", "expected_imu_topic", "scan_line", "extrinsic_t"),
    [
        (
            "mid360",
            "/livox/mid360/lidar",
            "/livox/mid360/imu",
            4,
            [-0.011, -0.02329, 0.04412],
        ),
        (
            "avia",
            "/livox/avia/lidar_v2",
            "/livox/avia/imu",
            6,
            [0.04165, 0.02326, -0.0284],
        ),
    ],
)
def test_fast_lio2_sensor_configs(
    sensor: str,
    expected_lid_topic: str,
    expected_imu_topic: str,
    scan_line: int,
    extrinsic_t: list[float],
) -> None:
    cfg_path = REPO_ROOT / "configs" / "fast_lio2" / f"{sensor}.yaml"
    params = _load_ros_params(cfg_path)

    assert params["use_sim_time"] is True
    assert params["common"]["lid_topic"] == expected_lid_topic
    assert params["common"]["imu_topic"] == expected_imu_topic
    assert params["common"]["time_sync_en"] is False

    pre = params["preprocess"]
    assert pre["lidar_type"] == 1
    assert pre["scan_line"] == scan_line
    assert float(pre["blind"]) >= 1.0
    assert pre["timestamp_unit"] == 3

    mapping = params["mapping"]
    assert mapping["extrinsic_est_en"] is False
    assert mapping["extrinsic_T"] == pytest.approx(extrinsic_t)
    assert mapping["extrinsic_R"] == pytest.approx([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0])
    assert params["pcd_save"]["pcd_save_en"] is False


@pytest.mark.parametrize("sensor", ["mid360", "avia"])
def test_fast_lio2_evaluation_configs_valid(sensor: str) -> None:
    eval_path = REPO_ROOT / "configs" / "evaluation" / f"fast_lio2_{sensor}.yaml"
    cfg = EvaluationConfig.model_validate(yaml.safe_load(eval_path.read_text()))
    assert cfg.estimate_world_frame == "camera_init"
    assert cfg.estimate_body_frame == f"{sensor}_imu"
    assert cfg.with_scale is False
    assert cfg.lever_arm_body_m == (0.0, 0.0, 0.0)
