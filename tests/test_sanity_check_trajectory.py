"""Tests for scripts/sanity_check_trajectory.py."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
from sanity_check_trajectory import plane_fit, read_reference
from scipy.spatial.transform import Rotation


def test_plane_fit_recovers_known_tilt() -> None:
    rng = np.random.default_rng(0)
    flat = np.column_stack([rng.uniform(0, 100, 500), rng.uniform(0, 20, 500), np.zeros(500)])
    flat[:, 2] = rng.uniform(-0.1, 0.1, 500)
    tilted = flat @ Rotation.from_euler("y", 28.0, degrees=True).as_matrix().T
    fit = plane_fit(tilted)
    assert fit["tilt_deg"] == pytest.approx(28.0, abs=0.1)
    # Uniform noise in [-0.1, 0.1] m has a standard deviation of 0.1 / sqrt(3).
    assert fit["out_of_plane_std_m"] == pytest.approx(0.1 / np.sqrt(3), rel=0.1)
    extent = fit["extent_in_plane_m"]
    assert isinstance(extent, list)
    assert extent[0] == pytest.approx(100.0, abs=1.0)


def test_read_reference_drops_exact_duplicates_and_sorts(tmp_path: Path) -> None:
    path = tmp_path / "ref.txt"
    path.write_text("2.000000 1 0 0 0 0 0 1\n1.000000 0 0 0 0 0 0 1\n2.000000 1 0 0 0 0 0 1\n")
    stamps, xyz, counts = read_reference(path)
    np.testing.assert_array_equal(stamps, [1_000_000_000, 2_000_000_000])
    np.testing.assert_array_equal(xyz[:, 0], [0.0, 1.0])
    assert counts == {"rows": 3, "unique_rows": 2}


def test_read_reference_rejects_conflicting_rows(tmp_path: Path) -> None:
    path = tmp_path / "ref.txt"
    path.write_text("1.000000 0 0 0 0 0 0 1\n1.000000 5 0 0 0 0 0 1\n")
    with pytest.raises(ValueError, match="same timestamp"):
        read_reference(path)
