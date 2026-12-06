"""Validation tests for KISS-SLAM configs and runner schema."""

from __future__ import annotations

from pathlib import Path
from typing import Any

import pytest
import yaml
from container_kiss_slam import SlamRunConfig
from pydantic import ValidationError

from m3dgr.io.config import load_yaml
from m3dgr.pipelines.evaluation import EvaluationConfig
from m3dgr.pipelines.lidar_odometry import OdometryConfig

REPO_ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize("sensor", ["mid360", "avia"])
def test_kiss_slam_matches_kiss_icp_frontend_ablation(sensor: str) -> None:
    icp_cfg = OdometryConfig.model_validate(
        load_yaml(REPO_ROOT / "configs" / "kiss_icp" / f"{sensor}.yaml")
    )
    slam_cfg = SlamRunConfig.model_validate(
        load_yaml(REPO_ROOT / "configs" / "kiss_slam" / f"{sensor}.yaml")
    )

    assert slam_cfg.bag == icp_cfg.bag
    assert slam_cfg.topic == icp_cfg.topic
    assert slam_cfg.frame == icp_cfg.frame
    assert slam_cfg.kiss_slam.odometry == icp_cfg.kiss_icp
    assert slam_cfg.kiss_slam.local_mapper.splitting_distance == pytest.approx(40.0)


def test_kiss_slam_config_rejects_typos_and_bad_range(tmp_path: Path) -> None:
    raw: dict[str, Any] = yaml.safe_load(
        (REPO_ROOT / "configs" / "kiss_slam" / "mid360.yaml").read_text()
    )
    bad_typo = {**raw, "extra_unknown_key": 1}
    with pytest.raises(ValidationError):
        SlamRunConfig.model_validate(bad_typo)

    bad_range_path = tmp_path / "bad.yaml"
    raw_bad = yaml.safe_load(
        (REPO_ROOT / "configs" / "kiss_slam" / "mid360.yaml").read_text().replace("1.0", "150.0", 1)
    )
    bad_range_path.write_text(yaml.safe_dump(raw_bad))
    with pytest.raises(ValidationError, match="min_range"):
        SlamRunConfig.model_validate(load_yaml(bad_range_path))


@pytest.mark.parametrize("sensor", ["mid360", "avia"])
def test_kiss_slam_evaluation_configs_valid(sensor: str) -> None:
    eval_path = REPO_ROOT / "configs" / "evaluation" / f"kiss_slam_{sensor}.yaml"
    cfg = EvaluationConfig.model_validate(load_yaml(eval_path))
    assert cfg.estimate_world_frame == "map"
    assert cfg.estimate_body_frame == sensor
    assert cfg.with_scale is False
    assert cfg.lever_arm_body_m == (0.0, 0.0, 0.0)
