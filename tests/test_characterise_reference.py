"""Tests for scripts/characterise_reference.py."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
from characterise_reference import (
    load_reference_triplets,
    smoothness_residuals,
    stationary_intervals,
    stationary_scatter,
)


def test_load_reference_triplets_collapses_exact_and_shifted_triplets(tmp_path: Path) -> None:
    path = tmp_path / "ref.txt"
    path.write_text(
        "\n".join(
            [
                "10.000000 0.0 0.0 0.0 0 0 0 1",
                "10.000000 0.0 0.0 0.0 0 0 0 1",
                "10.000000 0.0 0.0 0.0 0 0 0 1",
                # 1 Hz stamp shift: copies 2 and 3 shifted by +3 ms, copy 3 5 us before copy 2.
                "10.200000 0.2 0.0 0.0 0 0 0 1",
                "10.203005 0.2 0.0 0.0 0 0 0 1",
                "10.203000 0.2 0.0 0.0 0 0 0 1",
                "10.400000 0.4 0.0 0.0 0 0 0 1",
                "10.400000 0.4 0.0 0.0 0 0 0 1",
                "10.400000 0.4 0.0 0.0 0 0 0 1",
            ]
        )
        + "\n"
    )
    stamps_ns, xyz_m, stats = load_reference_triplets(path)
    np.testing.assert_array_equal(stamps_ns, [10_000_000_000, 10_200_000_000, 10_400_000_000])
    np.testing.assert_allclose(xyz_m[:, 0], [0.0, 0.2, 0.4])
    assert stats["rows"] == 9
    assert stats["triplets"] == 3
    assert stats["triplets_with_stamp_shift"] == 1
    assert stats["raw_out_of_order_steps"] == 1
    assert stats["raw_min_dt_us"] == pytest.approx(-5.0)
    assert stats["within_triplet_shift_ms"]["median"] == pytest.approx(3.005)
    assert stats["consecutive_identical_triplets"] == 0


def test_load_reference_triplets_rejects_invalid_inputs(tmp_path: Path) -> None:
    not_divisible = tmp_path / "bad_len.txt"
    not_divisible.write_text("1.0 0 0 0 0 0 0 1\n1.0 0 0 0 0 0 0 1\n")
    with pytest.raises(ValueError, match="triplet size"):
        load_reference_triplets(not_divisible)

    mismatched_xyz = tmp_path / "bad_xyz.txt"
    mismatched_xyz.write_text("1.0 0 0 0 0 0 0 1\n1.0 1 0 0 0 0 0 1\n1.0 0 0 0 0 0 0 1\n")
    with pytest.raises(ValueError, match="identical"):
        load_reference_triplets(mismatched_xyz)

    non_increasing = tmp_path / "bad_time.txt"
    non_increasing.write_text(
        "\n".join(
            [
                "2.0 0 0 0 0 0 0 1",
                "2.0 0 0 0 0 0 0 1",
                "2.0 0 0 0 0 0 0 1",
                "2.0 1 0 0 0 0 0 1",
                "2.0 1 0 0 0 0 0 1",
                "2.0 1 0 0 0 0 0 1",
            ]
        )
        + "\n"
    )
    with pytest.raises(ValueError, match="strictly increasing"):
        load_reference_triplets(non_increasing)


def test_stationary_intervals_and_scatter() -> None:
    # 10 Hz /odom over 8 s: 1.0 s stop (ignored), moving, 4.0 s stop (kept).
    odom_t_ns = np.arange(0, 81) * 100_000_000
    v = np.ones(81, dtype=np.float64)
    w = np.zeros(81, dtype=np.float64)
    v[0:11] = 0.0  # 1.0 s < 2.0 s minimum
    v[30:71] = 0.0  # 4.0 s >= 2.0 s minimum

    intervals = stationary_intervals(odom_t_ns, v, w)
    assert intervals == [(3_000_000_000, 7_000_000_000)]

    # Four fixes inside [3s, 7s] on a 0.01 m circle in xy and alternating +/- 0.02 m in z.
    stamps_ns = np.array(
        [3_000_000_000, 4_000_000_000, 5_000_000_000, 6_000_000_000],
        dtype=np.int64,
    )
    xyz_m = np.array(
        [
            [0.01, 0.0, 0.02],
            [-0.01, 0.0, -0.02],
            [0.0, 0.01, 0.02],
            [0.0, -0.01, -0.02],
        ],
        dtype=np.float64,
    )
    scatter = stationary_scatter(stamps_ns, xyz_m, intervals)
    assert len(scatter) == 1
    entry = scatter[0]
    assert entry["n_fixes"] == 4
    assert entry["duration_s"] == pytest.approx(4.0)
    assert entry["horizontal_rms_m"] == pytest.approx(0.01)
    assert entry["horizontal_max_radius_m"] == pytest.approx(0.01)
    assert entry["vertical_std_m"] == pytest.approx(0.02)
    assert entry["vertical_ptp_m"] == pytest.approx(0.04)


def test_smoothness_residuals_linear_and_impulse() -> None:
    stamps_ns = np.arange(5, dtype=np.int64) * 200_000_000 + 1_000_000_000_000
    xyz_m = np.column_stack(
        [
            np.arange(5, dtype=np.float64) * 0.1,
            np.zeros(5, dtype=np.float64),
            np.zeros(5, dtype=np.float64),
        ]
    )
    linear = smoothness_residuals(stamps_ns, xyz_m)
    assert linear["horizontal_m"]["max"] == pytest.approx(0.0)
    assert linear["vertical_m"]["max"] == pytest.approx(0.0)
    assert linear["quantization_step_min_m"] == {
        "x": pytest.approx(0.1),
        "y": None,
        "z": None,
    }

    xyz_perturbed = xyz_m.copy()
    xyz_perturbed[2] += [0.0, 0.05, 0.02]
    perturbed = smoothness_residuals(stamps_ns, xyz_perturbed)
    assert perturbed["horizontal_m"]["max"] == pytest.approx(0.05)
    assert perturbed["vertical_m"]["max"] == pytest.approx(0.02)
