"""Synthetic unit tests for scripts/diagnose_lever_arm.py."""

from __future__ import annotations

import numpy as np
from diagnose_lever_arm import (
    angular_rate_xcorr,
    estimate_joint_lever_and_lag,
    estimate_turn_lever_arm_2d,
    refine_extrinsic_icp,
)
from scipy.spatial.transform import Rotation


def _make_turning_trajectory(
    n: int = 300,
    dt_s: float = 0.2,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Build a planar trajectory with turns, speed ramps, and exact body rotations."""
    t_s = np.arange(n, dtype=np.float64) * dt_s
    stamps_ns = np.round(t_s * 1e9).astype(np.int64)
    speed = 0.8 + 0.5 * np.sin(0.25 * t_s)
    yaw = 0.35 * np.sin(0.18 * t_s) + 0.04 * t_s
    vx = speed * np.cos(yaw)
    vy = speed * np.sin(yaw)
    x = np.cumsum(vx) * dt_s
    y = np.cumsum(vy) * dt_s
    xyz = np.column_stack([x, y, np.zeros_like(x)])
    R = Rotation.from_euler("z", yaw[:, None]).as_matrix().astype(np.float64)
    return stamps_ns, xyz, R


def test_turn_lever_arm_recovers_known_offset() -> None:
    stamps_ns, est_xyz, R_enu = _make_turning_trajectory(n=400, dt_s=0.2)
    true_lever_xy = np.array([-0.24, 0.09], dtype=np.float64)
    lever_3d = np.array([true_lever_xy[0], true_lever_xy[1], 0.0], dtype=np.float64)
    # Add slow linear world drift (0.5 mm/s) that should barely bias short turn differences.
    t_s = (stamps_ns - stamps_ns[0]).astype(np.float64) * 1e-9
    slow_drift = np.column_stack([0.0005 * t_s, -0.0004 * t_s, np.zeros_like(t_s)])
    ref_xyz = est_xyz + np.einsum("nij,j->ni", R_enu, lever_3d) + slow_drift

    res = estimate_turn_lever_arm_2d(
        stamps_ns,
        ref_xyz,
        est_xyz,
        R_enu,
        window_steps=(15, 25),
        stride=2,
        min_turn_deg=20.0,
    )
    np.testing.assert_allclose(res.p_level_xy_m, true_lever_xy, atol=1e-2)
    assert res.rms_before_m > 5.0 * res.rms_after_m


def test_joint_lever_and_lag_breaks_degeneracy() -> None:
    stamps_ns, est_xyz, R_enu = _make_turning_trajectory(n=450, dt_s=0.1)
    true_lever = np.array([-0.20, 0.05, 0.0], dtype=np.float64)
    true_lag_s = 0.035

    t_s = (stamps_ns - stamps_ns[0]).astype(np.float64) * 1e-9
    t_eval = t_s - true_lag_s
    # Interpolate position and yaw at delayed timestamps t - true_lag_s.
    est_delayed = np.column_stack([np.interp(t_eval, t_s, est_xyz[:, k]) for k in range(3)])
    yaw_raw = np.unwrap(np.arctan2(R_enu[:, 1, 0], R_enu[:, 0, 0]))
    R_delayed = Rotation.from_euler("z", np.interp(t_eval, t_s, yaw_raw)[:, None]).as_matrix()
    ref_xyz = est_delayed + np.einsum("nij,j->ni", R_delayed, true_lever)

    # Trim edge samples so central-difference velocity and interpolation stay interior.
    sl = slice(10, -10)
    res = estimate_joint_lever_and_lag(
        stamps_ns[sl],
        ref_xyz[sl],
        est_xyz[sl],
        R_enu[sl],
        window_steps=25,
        stride=2,
    )
    np.testing.assert_allclose(res.p_sensor_m[:2], true_lever[:2], atol=5e-3)
    assert abs(res.ref_lag_s - true_lag_s) < 2e-3


def test_angular_rate_xcorr_recovers_lag() -> None:
    t_s = np.arange(0.0, 20.0, 0.01, dtype=np.float64)
    t_ns = np.round(t_s * 1e9).astype(np.int64)
    sig = np.sin(1.7 * t_s) + 0.6 * np.cos(4.1 * t_s)

    for true_lag_s in (0.03, -0.02):
        # w_b lags w_a by true_lag_s => w_b(t) = f(t - true_lag_s)
        t_eval = t_s - true_lag_s
        w_b = np.sin(1.7 * t_eval) + 0.6 * np.cos(4.1 * t_eval)
        res = angular_rate_xcorr(t_ns, sig, t_ns, w_b, dt_s=0.01, max_lag_s=0.2)
        assert abs(res.best_lag_s - true_lag_s) < 1e-3
        assert res.best_corr > 0.99


def test_refine_extrinsic_icp_recovers_transform() -> None:
    rng = np.random.default_rng(42)
    # Build an asymmetric 3D cloud with floor + two orthogonal walls so all 6 DOF are constrained.
    n_face = 300
    floor = np.column_stack(
        [rng.uniform(2.0, 8.0, n_face), rng.uniform(-3.0, 3.0, n_face), np.zeros(n_face)]
    )
    wall_x = np.column_stack(
        [np.full(n_face, 8.0), rng.uniform(-3.0, 3.0, n_face), rng.uniform(0.0, 3.0, n_face)]
    )
    wall_y = np.column_stack(
        [rng.uniform(2.0, 8.0, n_face), np.full(n_face, 3.0), rng.uniform(0.0, 3.0, n_face)]
    )
    src = np.vstack([floor, wall_x, wall_y]).astype(np.float64)

    R_true = Rotation.from_euler("xyz", [1.5, -26.0, 2.0], degrees=True).as_matrix()
    t_true = np.array([0.35, -0.02, -0.40], dtype=np.float64)
    dst = (src @ R_true.T) + t_true

    R_pert = Rotation.from_euler("xyz", [2.5, 1.5, -1.0], degrees=True).as_matrix()
    R_init = R_pert @ R_true
    t_init = t_true + np.array([-0.14, 0.05, 0.04], dtype=np.float64)

    res = refine_extrinsic_icp(
        src, dst, R_init, t_init, max_corr_m=0.5, init_corr_m=1.0, n_iters=60
    )
    R_err = res.R_dst_src @ R_true.T
    ang_err_deg = float(np.degrees(np.arccos(np.clip((np.trace(R_err) - 1.0) * 0.5, -1.0, 1.0))))
    assert ang_err_deg < 0.1
    np.testing.assert_allclose(res.t_dst_src, t_true, atol=5e-3)
