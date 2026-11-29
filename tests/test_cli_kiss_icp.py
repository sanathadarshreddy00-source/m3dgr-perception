"""Tests for the m3dgr-kiss-icp command and m3dgr.io.provenance.

The command runs on the synthetic bag from conftest.py. Its scans are tiny
(5 points), so this checks the outputs and their bookkeeping, not accuracy;
accuracy is tested on the simulated scene in test_lidar_odometry.py.
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

import pytest
import yaml
from conftest import N_MESSAGES, N_ZERO_POINTS, REPO

from m3dgr.cli.kiss_icp import main
from m3dgr.io.provenance import recorded_sha256
from m3dgr.io.tum import read_tum


def write_config(tmp_path: Path, bag: Path) -> Path:
    config = yaml.safe_load((REPO / "configs" / "kiss_icp" / "mid360.yaml").read_text())
    config.update(bag=str(bag), output_dir=str(tmp_path / "runs"))
    path = tmp_path / "test_run.yaml"
    path.write_text(yaml.safe_dump(config))
    return path


def write_sums(tmp_path: Path, bag: Path) -> Path:
    sums = tmp_path / "SHA256SUMS"
    digest = hashlib.sha256(bag.read_bytes()).hexdigest()
    sums.write_text(f"{digest} *{bag.relative_to(tmp_path).as_posix()}\n")
    return sums


@pytest.fixture
def bag_copy(raw_bag: Path, tmp_path: Path) -> Path:
    bag = tmp_path / "data" / "synthetic.bag"
    bag.parent.mkdir()
    bag.write_bytes(raw_bag.read_bytes())
    return bag


def test_run_writes_trajectory_config_and_record(bag_copy: Path, tmp_path: Path) -> None:
    config = write_config(tmp_path, bag_copy)
    sums = write_sums(tmp_path, bag_copy)
    main([str(config), "--sums", str(sums)])

    (run,) = (tmp_path / "runs").iterdir()
    assert run.name.startswith("test_run_")
    assert (run / "config.yaml").read_text() == config.read_text()
    trajectory = read_tum(run / "trajectory.tum", "odom", "mid360")
    assert len(trajectory) == N_MESSAGES

    record = json.loads((run / "run.json").read_text())
    assert record["run_id"] == run.name
    assert record["input"]["sha256_recorded"] == recorded_sha256(bag_copy, sums)
    assert record["input"]["topic"] == "/livox/mid360/lidar"
    assert record["scans"] == N_MESSAGES
    assert record["points_per_scan_mean"]["zero_points_removed"] == N_ZERO_POINTS
    assert len(record["git_commit"]) == 40


def test_max_scans(bag_copy: Path, tmp_path: Path) -> None:
    config = write_config(tmp_path, bag_copy)
    main([str(config), "--sums", str(write_sums(tmp_path, bag_copy)), "--max-scans", "7"])
    (run,) = (tmp_path / "runs").iterdir()
    assert len(read_tum(run / "trajectory.tum", "odom", "mid360")) == 7
    assert json.loads((run / "run.json").read_text())["input"]["max_scans"] == 7


def test_bag_missing_from_sums_fails_before_running(bag_copy: Path, tmp_path: Path) -> None:
    config = write_config(tmp_path, bag_copy)
    sums = tmp_path / "SHA256SUMS"
    sums.write_text("0" * 64 + " *data/other.bag\n")
    with pytest.raises(KeyError):
        main([str(config), "--sums", str(sums)])
    assert not (tmp_path / "runs").exists()


def test_typo_in_config_fails(bag_copy: Path, tmp_path: Path) -> None:
    config = write_config(tmp_path, bag_copy)
    config.write_text(config.read_text().replace("min_range", "min_rnage"))
    with pytest.raises(ValueError, match="min_rnage"):
        main([str(config), "--sums", str(write_sums(tmp_path, bag_copy))])


def test_recorded_sha256_resolves_relative_to_sums_file(tmp_path: Path) -> None:
    (tmp_path / "raw").mkdir()
    sums = tmp_path / "SUMS"
    sums.write_text("ab" * 32 + " *raw/x.bag\n")
    assert recorded_sha256(tmp_path / "raw" / "x.bag", sums) == "ab" * 32
    with pytest.raises(KeyError):
        recorded_sha256(tmp_path / "raw" / "y.bag", sums)
