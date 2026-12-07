"""Validation tests for C++ ROS 2 Livox preprocessing configs, CI job, and benchmark plotter."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any

import pytest
import yaml
from conftest import REPO
from plot_cpp_benchmark import plot_cpp_vs_python


def _load_node_params(path: Path) -> dict[str, Any]:
    raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    assert isinstance(raw, dict)
    params = raw["m3dgr_livox_preprocess"]["ros__parameters"]
    assert isinstance(params, dict)
    return params


@pytest.mark.parametrize(
    ("sensor", "msg_type", "in_topic"),
    [
        ("mid360", "v2", "/livox/mid360/lidar"),
        ("avia", "v1", "/livox/avia/lidar"),
    ],
)
def test_ros2_preprocess_sensor_configs(sensor: str, msg_type: str, in_topic: str) -> None:
    cfg_path = REPO / "ros2_ws" / "src" / "m3dgr_livox_preprocess" / "config" / f"{sensor}.yaml"
    params = _load_node_params(cfg_path)

    assert params["input_topic"] == in_topic
    assert params["input_msg_type"] == msg_type
    assert params["output_points_topic"] == f"/livox/{sensor}/points_filtered"
    assert params["output_custom_topic"] == f"/livox/{sensor}/lidar_filtered"
    assert params["output_frame_id"] == f"{sensor}_lidar"
    assert float(params["min_range_m"]) == pytest.approx(1.0)
    assert float(params["max_range_m"]) == pytest.approx(100.0)
    assert float(params["voxel_size_m"]) == pytest.approx(0.0)
    assert params["qos_reliability"] == "reliable"
    assert params["publish_pointcloud2"] is True
    assert params["publish_custom_msg"] is True


def test_package_mit_license_and_ci_cpp_job() -> None:
    pkg_xml = (REPO / "ros2_ws" / "src" / "m3dgr_livox_preprocess" / "package.xml").read_text(
        encoding="utf-8"
    )
    assert "<license>MIT</license>" in pkg_xml

    ci_cfg = yaml.safe_load((REPO / ".github" / "workflows" / "ci.yml").read_text(encoding="utf-8"))
    cpp_job = ci_cfg["jobs"]["cpp-ros2"]
    steps_text = "\n".join(str(s.get("run", "")) for s in cpp_job["steps"])
    assert "clang-format --dry-run --Werror" in steps_text
    assert "colcon test --packages-select m3dgr_livox_preprocess" in steps_text


def test_plot_cpp_vs_python_renders_png(tmp_path: Path) -> None:
    def _stats(impl: str, mult: float) -> dict[str, Any]:
        return {
            "implementation": impl,
            "scans_processed": 100,
            "wall_s": 10.0,
            "cpu_user_s": 0.2 * mult,
            "cpu_sys_s": 0.05 * mult,
            "peak_rss_kb": int(20_000 * (1.0 + 0.2 * mult)),
            "latency_us": {
                "count": 100,
                "min_us": 200.0 * mult,
                "mean_us": 400.0 * mult,
                "median_us": 380.0 * mult,
                "p95_us": 700.0 * mult,
                "p99_us": 900.0 * mult,
                "max_us": 1200.0 * mult,
            },
        }

    mid_dir = tmp_path / "mid360"
    avia_dir = tmp_path / "avia"
    mid_dir.mkdir()
    avia_dir.mkdir()
    (mid_dir / "cpp_stats.json").write_text(json.dumps(_stats("cpp", 1.0)))
    (mid_dir / "python_stats.json").write_text(json.dumps(_stats("python", 150.0)))
    (avia_dir / "cpp_stats.json").write_text(json.dumps(_stats("cpp", 1.2)))
    (avia_dir / "python_stats.json").write_text(json.dumps(_stats("python", 200.0)))

    out_png = tmp_path / "bench.png"
    plot_cpp_vs_python(mid_dir, avia_dir, out_png)
    assert out_png.is_file()
    assert out_png.stat().st_size > 10_000
