"""Tests for m3dgr.core.evaluation."""

from __future__ import annotations

import numpy as np
import pytest
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from m3dgr.core.evaluation import (
    SEGMENT_STATIONARY,
    SEGMENT_STRAIGHT,
    SEGMENT_TURNING,
    AlignmentResult,
    apply_lever_arm,
    breakdown_by_segment,
    classify_segments,
    compute_ate,
    compute_rpe_distance,
    match_positions,
    umeyama_align,
)
from m3dgr.core.types import Trajectory

UNIX_BASE_NS = 1_735_888_008_000_000_000  # ~2025-01-03 epoch in ns


def _make_trajectory(
    stamps_ns: NDArray[np.int64],
    xyz_m: NDArray[np.float64],
    world_frame: str = "world",
    body_frame: str = "body",
) -> Trajectory:
    T = np.tile(np.eye(4, dtype=np.float64), (len(stamps_ns), 1, 1))
    T[:, :3, 3] = xyz_m
    return Trajectory(
        stamps_ns=stamps_ns,
        T_world_body=T,
        world_frame=world_frame,
        body_frame=body_frame,
    )


def test_alignment_result_apply_and_validation() -> None:
    R = Rotation.from_euler("z", 90.0, degrees=True).as_matrix()
    t = np.array([1.0, -2.0, 0.5], dtype=np.float64)
    res = AlignmentResult(
        R_ref_est=R,
        t_ref_est=t,
        scale=2.0,
        ref_frame="enu",
        est_frame="odom",
    )
    pts = np.array([[1.0, 0.0, 0.0], [0.0, 1.0, 1.0]], dtype=np.float64)
    expected = np.array([[1.0, 0.0, 0.5], [-1.0, -2.0, 2.5]], dtype=np.float64)
    np.testing.assert_allclose(res.apply(pts), expected, atol=1e-12)

    reflection = np.diag([1.0, 1.0, -1.0])
    with pytest.raises(ValueError, match="determinant"):
        AlignmentResult(R_ref_est=reflection, t_ref_est=t, scale=1.0, ref_frame="a", est_frame="b")
    with pytest.raises(ValueError, match="scale"):
        AlignmentResult(R_ref_est=R, t_ref_est=t, scale=0.0, ref_frame="a", est_frame="b")


def test_match_positions_linear_interpolation_at_unix_ns() -> None:
    # 10 Hz estimate moving at constant velocity (1.0, -0.5, 0.2) m/s.
    est_rel_ns = np.arange(0, 11, dtype=np.int64) * 100_000_000
    est_stamps = UNIX_BASE_NS + est_rel_ns
    vel = np.array([1.0, -0.5, 0.2], dtype=np.float64)
    est_xyz = (est_rel_ns[:, None] / 1e9) * vel[None, :]
    est = _make_trajectory(est_stamps, est_xyz, world_frame="odom", body_frame="mid360")

    # Reference points at s=0.25 of interval 1, s=0.75 of interval 2, and exact endpoint.
    ref_rel_ns = np.array([125_000_000, 275_000_000, 1_000_000_000], dtype=np.int64)
    ref_stamps = UNIX_BASE_NS + ref_rel_ns
    ref_xyz = np.zeros((3, 3), dtype=np.float64)
    ref = _make_trajectory(ref_stamps, ref_xyz, world_frame="enu", body_frame="gnss")

    matched = match_positions(ref, est)
    assert len(matched) == 3
    assert matched.n_dropped_outside_span == 0
    assert matched.ref_frame == "enu"
    assert matched.est_frame == "odom"
    np.testing.assert_array_equal(matched.stamps_ns, ref_stamps)
    expected_est = (ref_rel_ns[:, None] / 1e9) * vel[None, :]
    np.testing.assert_allclose(matched.est_xyz_m, expected_est, atol=1e-12)


def test_match_positions_drops_outside_span_and_counts() -> None:
    est_stamps = UNIX_BASE_NS + np.array([200_000_000, 400_000_000, 600_000_000], dtype=np.int64)
    est = _make_trajectory(est_stamps, np.zeros((3, 3), dtype=np.float64))

    # 1 before, 2 inside, 2 after.
    ref_stamps = UNIX_BASE_NS + np.array(
        [100_000_000, 200_000_000, 500_000_000, 650_000_000, 800_000_000],
        dtype=np.int64,
    )
    ref = _make_trajectory(ref_stamps, np.ones((5, 3), dtype=np.float64))

    matched = match_positions(ref, est)
    assert len(matched) == 2
    assert matched.n_dropped_outside_span == 3
    np.testing.assert_array_equal(matched.stamps_ns, ref_stamps[1:3])


def test_match_positions_rejects_non_overlapping() -> None:
    est = _make_trajectory(
        UNIX_BASE_NS + np.array([0, 100_000_000], dtype=np.int64),
        np.zeros((2, 3), dtype=np.float64),
    )
    ref = _make_trajectory(
        UNIX_BASE_NS + np.array([200_000_000, 400_000_000], dtype=np.int64),
        np.zeros((2, 3), dtype=np.float64),
    )
    with pytest.raises(ValueError):
        match_positions(ref, est)


def _sample_3d_curve(n: int = 50) -> NDArray[np.float64]:
    s = np.linspace(0.0, 2.5 * np.pi, n)
    return np.column_stack([np.cos(s), np.sin(s), 0.3 * s]).astype(np.float64)


def test_umeyama_align_se3_recovers_known_transform() -> None:
    est_xyz = _sample_3d_curve()
    R_true = Rotation.from_euler("zyx", [35.0, -28.0, 12.0], degrees=True).as_matrix()
    t_true = np.array([12.5, -4.2, 3.1], dtype=np.float64)
    ref_xyz = est_xyz @ R_true.T + t_true

    res = umeyama_align(est_xyz, ref_xyz, with_scale=False, ref_frame="enu", est_frame="odom")
    assert res.scale == 1.0
    np.testing.assert_allclose(res.R_ref_est, R_true, atol=1e-12)
    np.testing.assert_allclose(res.t_ref_est, t_true, atol=1e-12)
    np.testing.assert_allclose(res.apply(est_xyz), ref_xyz, atol=1e-11)


def test_umeyama_align_sim3_recovers_scale_and_se3_does_not() -> None:
    est_xyz = _sample_3d_curve()
    R_true = Rotation.from_euler("zyx", [-40.0, 15.0, 5.0], degrees=True).as_matrix()
    t_true = np.array([-3.0, 7.0, 1.5], dtype=np.float64)
    scale_true = 2.5
    ref_xyz = scale_true * (est_xyz @ R_true.T) + t_true

    sim3 = umeyama_align(est_xyz, ref_xyz, with_scale=True, ref_frame="enu", est_frame="colmap")
    assert sim3.scale == pytest.approx(scale_true, abs=1e-12)
    np.testing.assert_allclose(sim3.R_ref_est, R_true, atol=1e-12)
    np.testing.assert_allclose(sim3.t_ref_est, t_true, atol=1e-12)
    np.testing.assert_allclose(sim3.apply(est_xyz), ref_xyz, atol=1e-11)

    se3 = umeyama_align(est_xyz, ref_xyz, with_scale=False, ref_frame="enu", est_frame="colmap")
    assert se3.scale == 1.0
    rms_err = float(np.sqrt(np.mean(np.sum((se3.apply(est_xyz) - ref_xyz) ** 2, axis=1))))
    assert rms_err > 1.0


def test_umeyama_align_enforces_proper_rotation_on_reflection() -> None:
    est_xyz = _sample_3d_curve()
    ref_xyz = est_xyz.copy()
    ref_xyz[:, 2] = -ref_xyz[:, 2]  # mirror across z=0 -> det = -1 if unguarded

    res = umeyama_align(est_xyz, ref_xyz, with_scale=False, ref_frame="enu", est_frame="odom")
    assert float(np.linalg.det(res.R_ref_est)) == pytest.approx(1.0, abs=1e-9)


def test_umeyama_align_rejects_degenerate_inputs() -> None:
    two_pts = np.array([[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]], dtype=np.float64)
    with pytest.raises(ValueError):
        umeyama_align(two_pts, two_pts, ref_frame="a", est_frame="b")

    a = _sample_3d_curve(10)
    b = _sample_3d_curve(12)
    with pytest.raises(ValueError):
        umeyama_align(a, b, ref_frame="a", est_frame="b")

    identical = np.ones((5, 3), dtype=np.float64)
    with pytest.raises(ValueError):
        umeyama_align(identical, _sample_3d_curve(5), ref_frame="a", est_frame="b")


def test_compute_ate_known_five_gaps() -> None:
    ref = np.zeros((5, 3), dtype=np.float64)
    gaps = np.array([0.1, 0.2, 0.2, 0.3, 1.0], dtype=np.float64)
    est = np.column_stack([gaps, np.zeros(5), np.zeros(5)])

    stats = compute_ate(est, ref)
    assert stats.count == 5
    assert stats.median_m == pytest.approx(0.20)
    assert stats.mean_m == pytest.approx(0.36)
    assert stats.rms_m == pytest.approx(float(np.sqrt(0.236)))
    assert stats.max_m == pytest.approx(1.00)
    np.testing.assert_allclose(stats.errors_m, gaps, atol=1e-12)


def test_compute_ate_zero_and_invalid_shapes() -> None:
    pts = _sample_3d_curve(10)
    zero = compute_ate(pts, pts)
    assert zero.rms_m == pytest.approx(0.0)
    assert zero.max_m == pytest.approx(0.0)

    with pytest.raises(ValueError):
        compute_ate(pts, pts[:5])
    with pytest.raises(ValueError):
        compute_ate(np.empty((0, 3), dtype=np.float64), np.empty((0, 3), dtype=np.float64))


def test_compute_rpe_distance_constant_scale_error() -> None:
    ref = np.column_stack([np.arange(101, dtype=np.float64), np.zeros(101), np.zeros(101)])
    est = 1.01 * ref

    stats = compute_rpe_distance(est, ref, delta_m=10.0)
    assert stats.count == 91
    assert stats.mean_m == pytest.approx(0.10)
    assert stats.median_m == pytest.approx(0.10)
    assert stats.rms_m == pytest.approx(0.10)
    assert stats.max_m == pytest.approx(0.10)


def test_compute_rpe_distance_ignores_stationary_pause() -> None:
    first = np.arange(0, 51, dtype=np.float64)
    pause = np.full(50, 50.0, dtype=np.float64)
    second = np.arange(51, 101, dtype=np.float64)
    x = np.concatenate([first, pause, second])
    ref = np.column_stack([x, np.zeros_like(x), np.zeros_like(x)])
    est = 1.01 * ref

    stats = compute_rpe_distance(est, ref, delta_m=10.0)
    assert stats.mean_m == pytest.approx(0.10)
    assert stats.median_m == pytest.approx(0.10)
    assert stats.rms_m == pytest.approx(0.10)
    assert stats.max_m == pytest.approx(0.10)


def test_compute_rpe_distance_invalid_inputs() -> None:
    ref = np.column_stack([np.arange(6, dtype=np.float64), np.zeros(6), np.zeros(6)])
    with pytest.raises(ValueError):
        compute_rpe_distance(ref, ref, delta_m=0.0)
    with pytest.raises(ValueError):
        compute_rpe_distance(ref, ref[:4], delta_m=1.0)
    with pytest.raises(ValueError):
        compute_rpe_distance(ref, ref, delta_m=10.0)


def test_apply_lever_arm_horizontal_vs_vertical_in_90deg_yaw() -> None:
    stamps = UNIX_BASE_NS + np.array([0, 1_000_000_000], dtype=np.int64)
    T = np.tile(np.eye(4, dtype=np.float64), (2, 1, 1))
    T[1, :3, :3] = Rotation.from_euler("z", 90.0, degrees=True).as_matrix()
    traj = Trajectory(stamps_ns=stamps, T_world_body=T, world_frame="odom", body_frame="lidar")

    # Pure horizontal offset [0.5, 0, 0] rotates to [0, 0.5, 0], moving by sqrt(2) * 0.5.
    horiz = apply_lever_arm(traj, np.array([0.5, 0.0, 0.0], dtype=np.float64), "gnss")
    assert horiz.body_frame == "gnss"
    np.testing.assert_allclose(horiz.T_world_body[0, :3, 3], [0.5, 0.0, 0.0], atol=1e-12)
    np.testing.assert_allclose(horiz.T_world_body[1, :3, 3], [0.0, 0.5, 0.0], atol=1e-12)
    horiz_sep = float(np.linalg.norm(horiz.T_world_body[1, :3, 3] - horiz.T_world_body[0, :3, 3]))
    assert horiz_sep == pytest.approx(np.sqrt(2.0) * 0.5)

    # Pure vertical offset [0, 0, 0.5] stays fixed under pure yaw.
    vert = apply_lever_arm(traj, np.array([0.0, 0.0, 0.5], dtype=np.float64), "gnss")
    np.testing.assert_allclose(vert.T_world_body[:, :3, 3], [[0.0, 0.0, 0.5], [0.0, 0.0, 0.5]])


def test_classify_segments_and_breakdown() -> None:
    odom_t = UNIX_BASE_NS + np.array([0, 1, 2, 3, 4], dtype=np.int64) * 1_000_000_000
    v = np.array([0.0, 0.0, 1.0, 1.0, 1.0], dtype=np.float64)
    w = np.array([0.0, 0.0, 0.02, 0.02, 0.25], dtype=np.float64)
    query_t = UNIX_BASE_NS + np.array([500, 2_500, 4_000], dtype=np.int64) * 1_000_000

    labels = classify_segments(
        query_t,
        odom_t,
        v,
        w,
        min_moving_speed_mps=0.05,
        min_turn_rate_radps=0.10,
    )
    assert labels.tolist() == [SEGMENT_STATIONARY, SEGMENT_STRAIGHT, SEGMENT_TURNING]

    errors = np.array([0.01, 0.05, 0.40], dtype=np.float64)
    grouped = breakdown_by_segment(errors, labels)
    assert list(grouped) == [SEGMENT_STATIONARY, SEGMENT_STRAIGHT, SEGMENT_TURNING]
    assert grouped[SEGMENT_STATIONARY].rms_m == pytest.approx(0.01)
    assert grouped[SEGMENT_STRAIGHT].rms_m == pytest.approx(0.05)
    assert grouped[SEGMENT_TURNING].rms_m == pytest.approx(0.40)
