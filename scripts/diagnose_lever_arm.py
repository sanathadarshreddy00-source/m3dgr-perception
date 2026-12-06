"""Diagnose GNSS lever-arm, Livox extrinsic, and inter-sensor time lag on Outdoor01.

Separates three effects that are confounded on constant-speed out-and-back trajectories:
1. Static point-cloud ICP between Livox Avia and Livox Mid-360 during stationary windows
   (zero motion, zero odometry, zero GNSS).
2. Drift-free 2D turn-window lever-arm least squares in level Avia coordinates, checking
   triangle closure ``(gnss - mid360) - (gnss - avia) == (avia - mid360)``.
3. Inter-sensor time sync via ENU angular-rate cross-correlation and drift-free 5 s
   joint ``(lever_arm, dt)`` least squares, contrasted against a naive global ``dt``
   ATE sweep.

Usage:
    uv run python scripts/diagnose_lever_arm.py \
        --bag data/raw/Outdoor01.bag \
        --reference data/raw/Outdoor01.txt \
        --mid360 outputs/kiss_icp/mid360_20261129T103930Z_aace908/trajectory.tum \
        --avia outputs/kiss_icp/avia_20261129T105210Z_aace908/trajectory.tum \
        --odom outputs/odom/outdoor01_20261206T095633Z_1269aac/trajectory.tum \
        --out-dir outputs/diagnostics
"""

from __future__ import annotations

import argparse
import json
import logging
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from numpy.typing import NDArray
from rosbags.highlevel import AnyReader
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from m3dgr.core.evaluation import apply_lever_arm, compute_ate, match_positions, umeyama_align
from m3dgr.core.types import Trajectory
from m3dgr.io.tum import read_reference_triplets, read_tum

log = logging.getLogger(__name__)

PLOT_DPI = 150

# M3DGR calibration.md section 1.7: p_mid = R_MID_AVIA_CAL @ p_avia + T_MID_AVIA_CAL
R_MID_AVIA_CAL = np.array(
    [
        [0.849802, -0.0398291, -0.525594],
        [0.0393196, 0.999153, -0.0121414],
        [0.525632, -0.0103484, 0.850649],
    ],
    dtype=np.float64,
)
T_MID_AVIA_CAL = np.array([0.259632, -0.0425554, -0.431109], dtype=np.float64)
# M3DGR calibration.md section 1.7: GNSS antenna origin in Avia frame (m)
P_AVIA_GNSS_CAL = np.array([-0.358, 0.086, 0.429], dtype=np.float64)

STATIC_WINDOWS_S: tuple[tuple[str, float, float], ...] = (
    ("start (2-5 s)", 2.0, 5.0),
    ("mid-still (225-228 s)", 225.0, 228.0),
    ("end-still (398-401 s)", 398.0, 401.0),
)


@dataclass(frozen=True)
class IcpResult:
    """Result of point-to-point ICP refining ``T_dst_src`` from initial guess."""

    R_dst_src: NDArray[np.float64]
    t_dst_src: NDArray[np.float64]
    p_src_of_dst_m: NDArray[np.float64]
    initial_median_m: float
    final_median_m: float
    n_src: int
    n_inliers: int
    rotation_diff_deg: float
    euler_xyz_deg: NDArray[np.float64]


@dataclass(frozen=True)
class TurnLeverArmResult:
    """2D horizontal lever arm estimated from short turning windows."""

    p_level_xy_m: NDArray[np.float64]
    n_windows: int
    rms_before_m: float
    rms_after_m: float
    err_before_m: NDArray[np.float64]
    err_after_m: NDArray[np.float64]


@dataclass(frozen=True)
class JointLeverLagResult:
    """Joint 3D body-frame lever arm and reference lag from short motion windows."""

    p_sensor_m: NDArray[np.float64]
    ref_lag_s: float
    n_windows: int
    rms_before_m: float
    rms_after_m: float


@dataclass(frozen=True)
class XcorrResult:
    """Normalized Pearson cross-correlation across uniform time lags."""

    lags_s: NDArray[np.float64]
    corrs: NDArray[np.float64]
    best_lag_s: float
    best_corr: float


@dataclass(frozen=True)
class LagSweepResult:
    """Global SE(3) ATE RMS across timestamp shifts of ``est``."""

    lags_ms: NDArray[np.float64]
    ate_rms_m: NDArray[np.float64]
    best_lag_ms: float
    best_ate_rms_m: float


def voxelize_points(
    points_m: NDArray[np.float64],
    voxel_size_m: float,
    min_range_m: float,
    max_range_m: float,
) -> NDArray[np.float64]:
    """Filter points to ``[min_range_m, max_range_m]`` and keep one point per voxel."""
    dists = np.linalg.norm(points_m, axis=1)
    kept = points_m[(dists >= min_range_m) & (dists <= max_range_m)]
    if len(kept) == 0:
        return kept
    keys = np.floor(kept / voxel_size_m).astype(np.int64)
    _, unique_idx = np.unique(keys, axis=0, return_index=True)
    return kept[np.sort(unique_idx)]


def _query_nn(
    tree: cKDTree,
    points_m: NDArray[np.float64],
    max_dist_m: float,
) -> tuple[NDArray[np.float64], NDArray[np.intp]]:
    raw_dists, raw_idx = tree.query(points_m, distance_upper_bound=max_dist_m)
    return np.asarray(raw_dists, dtype=np.float64), np.asarray(raw_idx, dtype=np.intp)


def refine_extrinsic_icp(
    src_pts_m: NDArray[np.float64],
    dst_pts_m: NDArray[np.float64],
    R_init: NDArray[np.float64],
    t_init: NDArray[np.float64],
    *,
    max_corr_m: float = 0.25,
    init_corr_m: float = 0.5,
    n_iters: int = 40,
) -> IcpResult:
    """Refine rigid transform ``T_dst_src`` by point-to-point ICP."""
    tree = cKDTree(dst_pts_m)
    src0 = (src_pts_m @ R_init.T) + t_init
    d0, _ = _query_nn(tree, src0, init_corr_m)
    valid0 = d0 < init_corr_m
    if not bool(valid0.any()):
        raise ValueError("no initial correspondences within init_corr_m")
    initial_median_m = float(np.median(d0[valid0]))

    R_cur = R_init.copy()
    t_cur = t_init.copy()
    for _ in range(n_iters):
        transformed = (src_pts_m @ R_cur.T) + t_cur
        dists, nn_idx = _query_nn(tree, transformed, max_corr_m)
        valid = dists < max_corr_m
        if int(valid.sum()) < 3:
            raise ValueError("fewer than 3 ICP correspondences within max_corr_m")
        step = umeyama_align(
            transformed[valid],
            dst_pts_m[nn_idx[valid]],
            with_scale=False,
            ref_frame="dst",
            est_frame="src",
        )
        R_cur = step.R_ref_est @ R_cur
        t_cur = step.R_ref_est @ t_cur + step.t_ref_est

    final_pts = (src_pts_m @ R_cur.T) + t_cur
    d_final, _ = _query_nn(tree, final_pts, max_corr_m)
    valid_final = d_final < max_corr_m
    R_delta = R_cur @ R_init.T
    cos_ang = np.clip((np.trace(R_delta) - 1.0) * 0.5, -1.0, 1.0)
    rotation_diff_deg = float(np.degrees(np.arccos(cos_ang)))
    euler_xyz_deg = np.asarray(
        Rotation.from_matrix(R_delta).as_euler("xyz", degrees=True),
        dtype=np.float64,
    )
    p_src_of_dst_m = np.asarray(-(R_cur.T @ t_cur), dtype=np.float64)
    return IcpResult(
        R_dst_src=R_cur,
        t_dst_src=t_cur,
        p_src_of_dst_m=p_src_of_dst_m,
        initial_median_m=initial_median_m,
        final_median_m=float(np.median(d_final[valid_final])),
        n_src=len(src_pts_m),
        n_inliers=int(valid_final.sum()),
        rotation_diff_deg=rotation_diff_deg,
        euler_xyz_deg=euler_xyz_deg,
    )


def estimate_turn_lever_arm_2d(
    stamps_ns: NDArray[np.int64],
    ref_xyz_m: NDArray[np.float64],
    est_xyz_m: NDArray[np.float64],
    R_enu_level: NDArray[np.float64],
    *,
    window_steps: tuple[int, ...] = (15, 25, 40),
    stride: int = 5,
    min_turn_deg: float = 25.0,
) -> TurnLeverArmResult:
    """Solve horizontal lever arm ``p_level(ref - est)`` over turning windows.

    Over short turning windows ``[i, i + k]``, slow global drift is nearly constant
    while a rigid body-frame lever arm rotates by ``dR = R(i + k) - R(i)``.
    """
    rows_A: list[NDArray[np.float64]] = []
    rows_b: list[NDArray[np.float64]] = []
    n = len(stamps_ns)
    for k in window_steps:
        for i in range(0, n - k, stride):
            R_rel = R_enu_level[i].T @ R_enu_level[i + k]
            ang_deg = float(
                np.degrees(np.arccos(np.clip((np.trace(R_rel) - 1.0) * 0.5, -1.0, 1.0)))
            )
            if ang_deg > min_turn_deg:
                dR_xy = (R_enu_level[i + k] - R_enu_level[i])[:2, :2]
                dp_xy = (ref_xyz_m[i + k] - ref_xyz_m[i])[:2] - (est_xyz_m[i + k] - est_xyz_m[i])[
                    :2
                ]
                rows_A.append(dR_xy)
                rows_b.append(dp_xy)
    if not rows_A:
        raise ValueError("no turning windows exceeded min_turn_deg")

    A = np.vstack(rows_A)
    b = np.concatenate(rows_b)
    p_xy, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
    err_before = np.linalg.norm(b.reshape(-1, 2), axis=1)
    err_after = np.linalg.norm((b - A @ p_xy).reshape(-1, 2), axis=1)
    return TurnLeverArmResult(
        p_level_xy_m=np.asarray(p_xy, dtype=np.float64),
        n_windows=len(rows_A),
        rms_before_m=float(np.sqrt(np.mean(err_before**2))),
        rms_after_m=float(np.sqrt(np.mean(err_after**2))),
        err_before_m=np.asarray(err_before, dtype=np.float64),
        err_after_m=np.asarray(err_after, dtype=np.float64),
    )


def estimate_joint_lever_and_lag(
    stamps_ns: NDArray[np.int64],
    ref_xyz_m: NDArray[np.float64],
    est_xyz_m: NDArray[np.float64],
    R_enu_sensor: NDArray[np.float64],
    *,
    window_steps: int = 25,
    stride: int = 2,
) -> JointLeverLagResult:
    """Jointly estimate 3D lever arm and ``ref`` time lag from short motion differences.

    Linearises ``p_ref(t) - p_est(t) ≈ R_enu_sensor(t) @ p_lever - v_enu(t) * ref_lag_s``
    so rotation events separate ``p_lever`` from speed changes that isolate ``ref_lag_s``.
    """
    t_s = (stamps_ns - stamps_ns[0]).astype(np.float64) * 1e-9
    vel_enu = np.gradient(est_xyz_m, t_s, axis=0)
    rows_A: list[NDArray[np.float64]] = []
    rows_b: list[NDArray[np.float64]] = []
    for i in range(0, len(stamps_ns) - window_steps, stride):
        dR = R_enu_sensor[i + window_steps] - R_enu_sensor[i]
        dv = -(vel_enu[i + window_steps] - vel_enu[i])[:, None]
        rows_A.append(np.hstack([dR, dv]))
        dp = (ref_xyz_m[i + window_steps] - ref_xyz_m[i]) - (
            est_xyz_m[i + window_steps] - est_xyz_m[i]
        )
        rows_b.append(dp)
    if not rows_A:
        raise ValueError("trajectory too short for joint window_steps")

    A = np.vstack(rows_A)
    b = np.concatenate(rows_b)
    sol, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
    err_before = np.linalg.norm(b.reshape(-1, 3), axis=1)
    err_after = np.linalg.norm((b - A @ sol).reshape(-1, 3), axis=1)
    return JointLeverLagResult(
        p_sensor_m=np.asarray(sol[:3], dtype=np.float64),
        ref_lag_s=float(sol[3]),
        n_windows=len(rows_A),
        rms_before_m=float(np.sqrt(np.mean(err_before**2))),
        rms_after_m=float(np.sqrt(np.mean(err_after**2))),
    )


def trajectory_enu_yaw_rate(
    traj: Trajectory,
    R_enu_world: NDArray[np.float64],
) -> tuple[NDArray[np.int64], NDArray[np.float64]]:
    """Compute signed ENU Z angular velocity ``(M,)`` at interval midpoints."""
    R_enu_s = R_enu_world[None, :, :] @ traj.T_world_body[:, :3, :3]
    stamps = traj.stamps_ns
    mid_stamps = stamps[:-1] + (stamps[1:] - stamps[:-1]) // 2
    dt_s = (stamps[1:] - stamps[:-1]).astype(np.float64) * 1e-9
    R_delta_enu = np.einsum("nij,nkj->nik", R_enu_s[1:], R_enu_s[:-1])
    rotvecs = Rotation.from_matrix(R_delta_enu).as_rotvec()
    yaw_rate_radps = rotvecs[:, 2] / dt_s
    return mid_stamps.astype(np.int64), yaw_rate_radps.astype(np.float64)


def angular_rate_xcorr(
    t_a_ns: NDArray[np.int64],
    w_a: NDArray[np.float64],
    t_b_ns: NDArray[np.int64],
    w_b: NDArray[np.float64],
    *,
    dt_s: float = 0.01,
    max_lag_s: float = 0.5,
) -> XcorrResult:
    """Compute Pearson correlation of ``w_a(t)`` against ``w_b(t + lag_s)``.

    A positive ``best_lag_s`` means ``w_b`` lags ``w_a`` by ``best_lag_s`` seconds.
    """
    t0_ns = int(max(t_a_ns[0], t_b_ns[0]))
    t1_ns = int(min(t_a_ns[-1], t_b_ns[-1]))
    margin_ns = round(max_lag_s * 1e9)
    if t1_ns - t0_ns <= 2 * margin_ns:
        raise ValueError("signal overlap is shorter than 2 * max_lag_s")

    ta_rel = (t_a_ns - t0_ns).astype(np.float64) * 1e-9
    tb_rel = (t_b_ns - t0_ns).astype(np.float64) * 1e-9
    duration_s = (t1_ns - t0_ns) * 1e-9
    t_grid = np.arange(max_lag_s, duration_s - max_lag_s, dt_s, dtype=np.float64)
    sig_a = np.interp(t_grid, ta_rel, w_a)
    sig_a_c = sig_a - sig_a.mean()
    norm_a = float(np.linalg.norm(sig_a_c))
    if norm_a == 0.0:
        raise ValueError("signal w_a has zero variance on overlap")

    n_half = round(max_lag_s / dt_s)
    lags_s = np.arange(-n_half, n_half + 1, dtype=np.float64) * dt_s
    corrs = np.empty(len(lags_s), dtype=np.float64)
    for k, lag_s in enumerate(lags_s):
        sig_b = np.interp(t_grid + lag_s, tb_rel, w_b)
        sig_b_c = sig_b - sig_b.mean()
        norm_b = float(np.linalg.norm(sig_b_c))
        corrs[k] = float(np.dot(sig_a_c, sig_b_c) / (norm_a * norm_b)) if norm_b > 0.0 else 0.0

    best_idx = int(np.argmax(corrs))
    return XcorrResult(
        lags_s=lags_s,
        corrs=corrs,
        best_lag_s=float(lags_s[best_idx]),
        best_corr=float(corrs[best_idx]),
    )


def sweep_global_time_lag(
    ref: Trajectory,
    est: Trajectory,
    *,
    lever_arm_sensor_m: NDArray[np.float64],
    lags_ms: NDArray[np.float64],
) -> LagSweepResult:
    """Sweep global SE(3) ATE RMS while shifting ``est`` timestamps by ``lags_ms``."""
    base = (
        apply_lever_arm(est, lever_arm_sensor_m, target_frame="shifted")
        if bool(np.any(lever_arm_sensor_m != 0.0))
        else est
    )
    ate_rms = np.empty(len(lags_ms), dtype=np.float64)
    for idx, lag_ms in enumerate(lags_ms):
        shifted = Trajectory(
            stamps_ns=base.stamps_ns + np.int64(round(float(lag_ms) * 1_000_000.0)),
            T_world_body=base.T_world_body,
            world_frame=base.world_frame,
            body_frame=base.body_frame,
        )
        matched = match_positions(ref, shifted)
        aln = umeyama_align(
            matched.est_xyz_m,
            matched.ref_xyz_m,
            with_scale=False,
            ref_frame=matched.ref_frame,
            est_frame=matched.est_frame,
        )
        ate_rms[idx] = compute_ate(aln.apply(matched.est_xyz_m), matched.ref_xyz_m).rms_m

    best_idx = int(np.argmin(ate_rms))
    return LagSweepResult(
        lags_ms=np.asarray(lags_ms, dtype=np.float64),
        ate_rms_m=ate_rms,
        best_lag_ms=float(lags_ms[best_idx]),
        best_ate_rms_m=float(ate_rms[best_idx]),
    )


def _read_static_lidar_windows(
    bag: Path,
    windows_s: tuple[tuple[str, float, float], ...],
    *,
    voxel_size_m: float = 0.05,
    min_range_m: float = 2.0,
    max_range_m: float = 25.0,
) -> dict[str, tuple[NDArray[np.float64], NDArray[np.float64]]]:
    """Read and voxelize Avia + Mid-360 point clouds in stationary bag windows."""
    clouds: dict[str, tuple[NDArray[np.float64], NDArray[np.float64]]] = {}
    with AnyReader([bag]) as reader:
        t0_ns = reader.start_time
        conns = [
            c for c in reader.connections if c.topic in ("/livox/avia/lidar", "/livox/mid360/lidar")
        ]
        for label, s0, s1 in windows_s:
            pts_avia: list[NDArray[np.float64]] = []
            pts_mid: list[NDArray[np.float64]] = []
            start_ns = t0_ns + round(s0 * 1e9)
            stop_ns = t0_ns + round(s1 * 1e9)
            for conn, _, raw in reader.messages(connections=conns, start=start_ns, stop=stop_ns):
                msg: Any = reader.deserialize(raw, conn.msgtype)
                arr = np.array(
                    [
                        [p.x, p.y, p.z]
                        for p in msg.points
                        if (p.x * p.x + p.y * p.y + p.z * p.z) > 1.0
                    ],
                    dtype=np.float64,
                )
                if len(arr) == 0:
                    continue
                if conn.topic == "/livox/avia/lidar":
                    pts_avia.append(arr)
                else:
                    pts_mid.append(arr)
            clouds[label] = (
                voxelize_points(np.vstack(pts_avia), voxel_size_m, min_range_m, max_range_m),
                voxelize_points(np.vstack(pts_mid), voxel_size_m, min_range_m, max_range_m),
            )
    return clouds


def _read_odom_signed_yaw_rate(
    bag: Path,
    topic: str = "/odom",
) -> tuple[NDArray[np.int64], NDArray[np.float64]]:
    """Read signed ``twist.twist.angular.z`` and ``header.stamp`` from ``/odom``."""
    stamps: list[int] = []
    yaw_rates: list[float] = []
    with AnyReader([bag]) as reader:
        conns = [c for c in reader.connections if c.topic == topic]
        if not conns:
            raise ValueError(f"topic {topic!r} not in {bag}")
        for conn, _, raw in reader.messages(connections=conns):
            msg: Any = reader.deserialize(raw, conn.msgtype)
            stamps.append(int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec))
            yaw_rates.append(float(msg.twist.twist.angular.z))
    return np.array(stamps, dtype=np.int64), np.array(yaw_rates, dtype=np.float64)


def _ate_with_level_lever(
    ref: Trajectory,
    est: Trajectory,
    p_sensor_m: NDArray[np.float64],
) -> float:
    shifted = (
        apply_lever_arm(est, p_sensor_m, target_frame="gnss_eval")
        if bool(np.any(p_sensor_m != 0.0))
        else est
    )
    m = match_positions(ref, shifted)
    aln = umeyama_align(
        m.est_xyz_m,
        m.ref_xyz_m,
        with_scale=False,
        ref_frame=m.ref_frame,
        est_frame=m.est_frame,
    )
    return compute_ate(aln.apply(m.est_xyz_m), m.ref_xyz_m).rms_m


def _save_figure(fig: Figure, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    FigureCanvasAgg(fig)
    fig.savefig(path, dpi=PLOT_DPI)


def _plot_static_icp(
    va: NDArray[np.float64],
    vm: NDArray[np.float64],
    icp: IcpResult,
    out_path: Path,
) -> None:
    rng = np.random.default_rng(0)
    va_sub = va[rng.choice(len(va), size=min(4500, len(va)), replace=False)]
    vm_sub = vm[rng.choice(len(vm), size=min(4500, len(vm)), replace=False)]

    va_cal = (va_sub @ R_MID_AVIA_CAL.T) + T_MID_AVIA_CAL
    va_icp = (va_sub @ icp.R_dst_src.T) + icp.t_dst_src

    fig = Figure(figsize=(11.5, 8.2), layout="constrained")
    axes = fig.subplots(2, 2)

    panels = [
        (axes[0, 0], va_cal[:, :2], vm_sub[:, :2], "Top-down XY — calibration.md", "y [m]"),
        (axes[0, 1], va_icp[:, :2], vm_sub[:, :2], "Top-down XY — static ICP", "y [m]"),
        (axes[1, 0], va_cal[:, [0, 2]], vm_sub[:, [0, 2]], "Side XZ — calibration.md", "z [m]"),
        (axes[1, 1], va_icp[:, [0, 2]], vm_sub[:, [0, 2]], "Side XZ — static ICP", "z [m]"),
    ]
    for idx, (ax, a_pts, m_pts, title, ylab) in enumerate(panels):
        ax.scatter(m_pts[:, 0], m_pts[:, 1], s=1.5, alpha=0.35, color="#1f77b4", label="Mid-360")
        ax.scatter(a_pts[:, 0], a_pts[:, 1], s=1.5, alpha=0.35, color="#d62728", label="Avia")
        ax.set_xlabel("x_mid360 [m]")
        ax.set_ylabel(ylab)
        ax.set_title(title)
        ax.set_aspect("equal", adjustable="box")
        ax.grid(True, alpha=0.25)
        if idx % 2 == 0:
            ax.set_xlim(-6.0, 22.0)
        else:
            ax.set_xlim(-6.0, 22.0)
        if idx < 2:
            ax.set_ylim(-14.0, 14.0)
        else:
            ax.set_ylim(-3.0, 9.0)
        if idx == 0:
            ax.legend(loc="upper left", markerscale=4, fontsize=8)

    axes[0, 0].text(
        0.02,
        0.04,
        f"median nn = {icp.initial_median_m * 100:.1f} cm",
        transform=axes[0, 0].transAxes,
        fontsize=9,
        bbox={"facecolor": "white", "alpha": 0.85, "edgecolor": "#cccccc"},
    )
    axes[0, 1].text(
        0.02,
        0.04,
        f"median nn = {icp.final_median_m * 100:.1f} cm\ndR = {icp.rotation_diff_deg:.2f}°",
        transform=axes[0, 1].transAxes,
        fontsize=9,
        bbox={"facecolor": "white", "alpha": 0.85, "edgecolor": "#cccccc"},
    )
    fig.suptitle("Static point-cloud alignment (start 2-5 s, Mid-360 frame)")
    _save_figure(fig, out_path)


def _plot_sensor_layout_and_turns(
    p_avia_mid_cal: NDArray[np.float64],
    icp_results: dict[str, IcpResult],
    turn_gnss_avia: TurnLeverArmResult,
    turn_gnss_mid: TurnLeverArmResult,
    turn_avia_mid: TurnLeverArmResult,
    ate_summary: dict[str, dict[str, float]],
    out_path: Path,
) -> None:
    fig = Figure(figsize=(12.2, 5.4), layout="constrained")
    ax_map, ax_bar = fig.subplots(1, 2)

    p_avia_mid_turns = -turn_avia_mid.p_level_xy_m
    p_avia_mid_triangle = turn_gnss_avia.p_level_xy_m - turn_gnss_mid.p_level_xy_m
    p_avia_gnss_via_mid = p_avia_mid_turns + turn_gnss_mid.p_level_xy_m

    ax_map.scatter(
        [0.0], [0.0], s=110, marker="s", color="#2c3e50", zorder=5, label="Avia (origin)"
    )
    ax_map.scatter(
        [p_avia_mid_cal[0]],
        [p_avia_mid_cal[1]],
        s=90,
        marker="^",
        color="#7f8c8d",
        zorder=4,
        label="Mid-360 (calibration.md)",
    )
    icp_start = icp_results["start (2-5 s)"].p_src_of_dst_m
    icp_end = icp_results["end-still (398-401 s)"].p_src_of_dst_m
    ax_map.scatter(
        [icp_start[0], icp_end[0]],
        [icp_start[1], icp_end[1]],
        s=75,
        marker="o",
        color="#1f77b4",
        zorder=5,
        label="Mid-360 (static ICP start/end)",
    )
    ax_map.scatter(
        [p_avia_mid_turns[0]],
        [p_avia_mid_turns[1]],
        s=95,
        marker="D",
        color="#17becf",
        zorder=5,
        label="Mid-360 (direct Avia-Mid turns)",
    )
    ax_map.scatter(
        [p_avia_mid_triangle[0]],
        [p_avia_mid_triangle[1]],
        s=90,
        marker="+",
        linewidths=2.0,
        color="#9467bd",
        zorder=6,
        label="Mid-360 (GNSS triangle closure)",
    )
    ax_map.scatter(
        [P_AVIA_GNSS_CAL[0]],
        [P_AVIA_GNSS_CAL[1]],
        s=95,
        marker="*",
        color="#e67e22",
        zorder=5,
        label="GNSS antenna (calibration.md)",
    )
    ax_map.scatter(
        [turn_gnss_avia.p_level_xy_m[0]],
        [turn_gnss_avia.p_level_xy_m[1]],
        s=105,
        marker="o",
        color="#d62728",
        zorder=5,
        label="RTK Outdoor01.txt (vs Avia turns)",
    )
    ax_map.scatter(
        [p_avia_gnss_via_mid[0]],
        [p_avia_gnss_via_mid[1]],
        s=85,
        marker="x",
        linewidths=2.0,
        color="#2ca02c",
        zorder=6,
        label="RTK Outdoor01.txt (via Mid-360 turns)",
    )

    ax_map.annotate(
        "",
        xy=tuple(p_avia_mid_turns),
        xytext=(0.0, 0.0),
        arrowprops={"arrowstyle": "->", "color": "#17becf", "lw": 1.2},
    )
    ax_map.annotate(
        "",
        xy=tuple(p_avia_gnss_via_mid),
        xytext=tuple(p_avia_mid_turns),
        arrowprops={"arrowstyle": "->", "color": "#2ca02c", "lw": 1.2},
    )
    ax_map.annotate(
        "",
        xy=tuple(turn_gnss_avia.p_level_xy_m),
        xytext=(0.0, 0.0),
        arrowprops={"arrowstyle": "->", "color": "#d62728", "lw": 1.2},
    )

    ax_map.axhline(0.0, color="#cccccc", lw=0.8, zorder=0)
    ax_map.axvline(0.0, color="#cccccc", lw=0.8, zorder=0)
    ax_map.set_xlim(-0.46, 0.14)
    ax_map.set_ylim(-0.18, 0.24)
    ax_map.set_aspect("equal", adjustable="box")
    ax_map.set_xlabel("x_avia (forward) [m]")
    ax_map.set_ylabel("y_avia (left) [m]")
    ax_map.set_title("Horizontal sensor layout in level Avia frame")
    ax_map.grid(True, alpha=0.25)
    ax_map.legend(loc="upper left", fontsize=7.5, ncol=1)

    labels = [
        "Turn RMS:\nGNSS-Avia",
        "Turn RMS:\nGNSS-Mid360",
        "Turn RMS:\nAvia-Mid360",
        "Global ATE:\nAvia",
        "Global ATE:\nMid-360",
    ]
    raw_vals = [
        turn_gnss_avia.rms_before_m,
        turn_gnss_mid.rms_before_m,
        turn_avia_mid.rms_before_m,
        ate_summary["avia"]["raw_m"],
        ate_summary["mid360"]["raw_m"],
    ]
    fit_vals = [
        turn_gnss_avia.rms_after_m,
        turn_gnss_mid.rms_after_m,
        turn_avia_mid.rms_after_m,
        ate_summary["avia"]["turn_lever_m"],
        ate_summary["mid360"]["turn_lever_m"],
    ]
    x = np.arange(len(labels))
    w = 0.26
    bars_raw = ax_bar.bar(x - w, raw_vals, width=w, color="#7f8c8d", label="No lever arm")
    bars_fit = ax_bar.bar(x, fit_vals, width=w, color="#1f77b4", label="Turn-fitted 2D lever")
    cal_x = np.array([3, 4], dtype=np.float64) + w
    cal_vals = [ate_summary["avia"]["cal_md_m"], ate_summary["mid360"]["cal_md_m"]]
    bars_cal = ax_bar.bar(cal_x, cal_vals, width=w, color="#e67e22", label="calibration.md lever")

    for bars in (bars_raw, bars_fit, bars_cal):
        for rect in bars:
            h = rect.get_height()
            ax_bar.text(
                rect.get_x() + rect.get_width() * 0.5,
                h + 0.005,
                f"{h:.3f}",
                ha="center",
                va="bottom",
                fontsize=7.5,
            )

    ax_bar.set_xticks(x)
    ax_bar.set_xticklabels(labels, fontsize=8.5)
    ax_bar.set_ylabel("RMS error [m]")
    ax_bar.set_ylim(0.0, 0.40)
    ax_bar.set_title("Effect of empirical vs calibration.md lever arms")
    ax_bar.grid(True, axis="y", alpha=0.25)
    ax_bar.legend(loc="upper left", fontsize=8)

    _save_figure(fig, out_path)


def _plot_time_lag_degeneracy(
    sweep_mid: LagSweepResult,
    sweep_avia: LagSweepResult,
    joint_mid: JointLeverLagResult,
    joint_avia: JointLeverLagResult,
    xcorr_odom_mid: XcorrResult,
    xcorr_mid_avia: XcorrResult,
    xcorr_odom_avia: XcorrResult,
    out_path: Path,
) -> None:
    fig = Figure(figsize=(12.2, 4.8), layout="constrained")
    ax_sweep, ax_xcorr = fig.subplots(1, 2)

    ax_sweep.plot(
        sweep_mid.lags_ms,
        sweep_mid.ate_rms_m,
        color="#1f77b4",
        lw=1.8,
        label=f"Mid-360 (min {sweep_mid.best_ate_rms_m:.3f} m @ {sweep_mid.best_lag_ms:+.0f} ms)",
    )
    ax_sweep.plot(
        sweep_avia.lags_ms,
        sweep_avia.ate_rms_m,
        color="#d62728",
        lw=1.8,
        label=f"Avia (min {sweep_avia.best_ate_rms_m:.3f} m @ {sweep_avia.best_lag_ms:+.0f} ms)",
    )
    ax_sweep.axvline(0.0, color="#7f8c8d", ls=":", lw=1.0)
    ax_sweep.axvline(
        joint_mid.ref_lag_s * 1000.0,
        color="#1f77b4",
        ls="--",
        lw=1.2,
        label=f"Joint LS Mid-360 lag ({joint_mid.ref_lag_s * 1000:+.1f} ms)",
    )
    ax_sweep.axvline(
        joint_avia.ref_lag_s * 1000.0,
        color="#d62728",
        ls="--",
        lw=1.2,
        label=f"Joint LS Avia lag ({joint_avia.ref_lag_s * 1000:+.1f} ms)",
    )
    ax_sweep.set_xlabel("Assumed reference time lag relative to LiDAR [ms]")
    ax_sweep.set_ylabel("Global SE(3) ATE RMS [m]")
    ax_sweep.set_title("Naive global lag sweep (lever arm = 0 illusion)")
    ax_sweep.set_ylim(0.0, 0.58)
    ax_sweep.grid(True, alpha=0.25)
    ax_sweep.legend(loc="upper right", fontsize=7.5)

    def _xcorr_label(name: str, res: XcorrResult) -> str:
        lag_ms = res.best_lag_s * 1000.0
        return f"{name} (peak {lag_ms:+.0f} ms, r={res.best_corr:.3f})"

    for res, color, label in (
        (xcorr_mid_avia, "#2ca02c", _xcorr_label("Mid-360 vs Avia", xcorr_mid_avia)),
        (xcorr_odom_mid, "#1f77b4", _xcorr_label("/odom vs Mid-360", xcorr_odom_mid)),
        (xcorr_odom_avia, "#d62728", _xcorr_label("/odom vs Avia", xcorr_odom_avia)),
    ):
        ax_xcorr.plot(res.lags_s * 1000.0, res.corrs, color=color, lw=1.6, label=label)

    ax_xcorr.axvline(0.0, color="#7f8c8d", ls=":", lw=1.0)
    ax_xcorr.set_xlabel("Lag of second signal relative to first [ms]")
    ax_xcorr.set_ylabel("Normalized ENU yaw-rate correlation")
    ax_xcorr.set_title("Rigid-body angular-rate cross-correlation")
    ax_xcorr.set_xlim(-350.0, 350.0)
    ax_xcorr.set_ylim(0.0, 1.05)
    ax_xcorr.grid(True, alpha=0.25)
    ax_xcorr.legend(loc="lower center", fontsize=7.5)

    _save_figure(fig, out_path)


def run_diagnostics(
    bag: Path,
    reference_path: Path,
    mid360_tum: Path,
    avia_tum: Path,
    odom_tum: Path,
    out_dir: Path,
) -> dict[str, Any]:
    """Run all lever-arm, extrinsic, and time-lag diagnostics and save JSON + plots."""
    out_dir.mkdir(parents=True, exist_ok=True)
    ref, _ = read_reference_triplets(reference_path)
    mid = read_tum(mid360_tum, "odom", "mid360")
    avia = read_tum(avia_tum, "odom", "avia")
    _ = read_tum(odom_tum, "odom_combined", "base_footprint")

    log.info("Running static point-cloud ICP across %d windows", len(STATIC_WINDOWS_S))
    static_clouds = _read_static_lidar_windows(bag, STATIC_WINDOWS_S)
    icp_results: dict[str, IcpResult] = {}
    for label, (va, vm) in static_clouds.items():
        icp_results[label] = refine_extrinsic_icp(va, vm, R_MID_AVIA_CAL, T_MID_AVIA_CAL)

    p_avia_mid_cal = np.asarray(-(R_MID_AVIA_CAL.T @ T_MID_AVIA_CAL), dtype=np.float64)

    # Global alignments for extracting horizontal/ENU frames cleanly
    m_avia_ref = match_positions(ref, avia)
    aln_avia_ref = umeyama_align(
        m_avia_ref.est_xyz_m,
        m_avia_ref.ref_xyz_m,
        with_scale=False,
        ref_frame=m_avia_ref.ref_frame,
        est_frame=m_avia_ref.est_frame,
    )
    idx_avia = np.clip(np.searchsorted(avia.stamps_ns, m_avia_ref.stamps_ns), 0, len(avia) - 1)
    R_enu_avia_at_ref = aln_avia_ref.R_ref_est[None, :, :] @ avia.T_world_body[idx_avia, :3, :3]
    turn_gnss_avia = estimate_turn_lever_arm_2d(
        m_avia_ref.stamps_ns,
        m_avia_ref.ref_xyz_m,
        aln_avia_ref.apply(m_avia_ref.est_xyz_m),
        R_enu_avia_at_ref,
    )
    joint_avia = estimate_joint_lever_and_lag(
        m_avia_ref.stamps_ns,
        m_avia_ref.ref_xyz_m,
        aln_avia_ref.apply(m_avia_ref.est_xyz_m),
        R_enu_avia_at_ref,
    )

    m_mid_ref = match_positions(ref, mid)
    aln_mid_ref = umeyama_align(
        m_mid_ref.est_xyz_m,
        m_mid_ref.ref_xyz_m,
        with_scale=False,
        ref_frame=m_mid_ref.ref_frame,
        est_frame=m_mid_ref.est_frame,
    )
    idx_mid = np.clip(np.searchsorted(mid.stamps_ns, m_mid_ref.stamps_ns), 0, len(mid) - 1)
    R_enu_mid_at_ref = aln_mid_ref.R_ref_est[None, :, :] @ mid.T_world_body[idx_mid, :3, :3]
    R_enu_level_mid_at_ref = R_enu_mid_at_ref @ R_MID_AVIA_CAL[None, :, :]
    turn_gnss_mid = estimate_turn_lever_arm_2d(
        m_mid_ref.stamps_ns,
        m_mid_ref.ref_xyz_m,
        aln_mid_ref.apply(m_mid_ref.est_xyz_m),
        R_enu_level_mid_at_ref,
    )
    joint_mid = estimate_joint_lever_and_lag(
        m_mid_ref.stamps_ns,
        m_mid_ref.ref_xyz_m,
        aln_mid_ref.apply(m_mid_ref.est_xyz_m),
        R_enu_mid_at_ref,
    )

    # Direct Avia vs Mid-360 turns (no GNSS)
    m_am = match_positions(mid, avia)
    aln_am = umeyama_align(
        m_am.est_xyz_m,
        m_am.ref_xyz_m,
        with_scale=False,
        ref_frame="mid360",
        est_frame="avia",
    )
    avia_enu = aln_mid_ref.apply(aln_am.apply(m_am.est_xyz_m))
    mid_enu = aln_mid_ref.apply(m_am.ref_xyz_m)
    idx_am = np.clip(np.searchsorted(mid.stamps_ns, m_am.stamps_ns), 0, len(mid) - 1)
    R_enu_level_am = (
        aln_mid_ref.R_ref_est[None, :, :]
        @ mid.T_world_body[idx_am, :3, :3]
        @ R_MID_AVIA_CAL[None, :, :]
    )
    turn_avia_mid = estimate_turn_lever_arm_2d(
        m_am.stamps_ns,
        avia_enu,
        mid_enu,
        R_enu_level_am,
        window_steps=(30, 50, 80),
        stride=10,
    )

    p_mid_gnss_fit_sensor = R_MID_AVIA_CAL @ np.array(
        [turn_gnss_mid.p_level_xy_m[0], turn_gnss_mid.p_level_xy_m[1], 0.0],
        dtype=np.float64,
    )
    p_mid_gnss_cal_sensor = R_MID_AVIA_CAL @ (P_AVIA_GNSS_CAL - p_avia_mid_cal)
    p_avia_gnss_fit_sensor = np.array(
        [turn_gnss_avia.p_level_xy_m[0], turn_gnss_avia.p_level_xy_m[1], 0.0],
        dtype=np.float64,
    )
    ate_summary = {
        "avia": {
            "raw_m": _ate_with_level_lever(ref, avia, np.zeros(3, dtype=np.float64)),
            "turn_lever_m": _ate_with_level_lever(ref, avia, p_avia_gnss_fit_sensor),
            "cal_md_m": _ate_with_level_lever(ref, avia, P_AVIA_GNSS_CAL),
        },
        "mid360": {
            "raw_m": _ate_with_level_lever(ref, mid, np.zeros(3, dtype=np.float64)),
            "turn_lever_m": _ate_with_level_lever(ref, mid, p_mid_gnss_fit_sensor),
            "cal_md_m": _ate_with_level_lever(ref, mid, p_mid_gnss_cal_sensor),
        },
    }

    t_odom_ns, w_odom = _read_odom_signed_yaw_rate(bag)
    t_mid_w_ns, w_mid = trajectory_enu_yaw_rate(mid, aln_mid_ref.R_ref_est)
    t_avia_w_ns, w_avia = trajectory_enu_yaw_rate(avia, aln_avia_ref.R_ref_est)
    xcorr_odom_mid = angular_rate_xcorr(t_odom_ns, w_odom, t_mid_w_ns, w_mid)
    xcorr_mid_avia = angular_rate_xcorr(t_mid_w_ns, w_mid, t_avia_w_ns, w_avia)
    xcorr_odom_avia = angular_rate_xcorr(t_odom_ns, w_odom, t_avia_w_ns, w_avia)

    lags_ms = np.arange(-400.0, 501.0, 20.0, dtype=np.float64)
    sweep_mid = sweep_global_time_lag(
        ref,
        mid,
        lever_arm_sensor_m=np.zeros(3, dtype=np.float64),
        lags_ms=lags_ms,
    )
    sweep_avia = sweep_global_time_lag(
        ref,
        avia,
        lever_arm_sensor_m=np.zeros(3, dtype=np.float64),
        lags_ms=lags_ms,
    )

    first_label = STATIC_WINDOWS_S[0][0]
    va_start, vm_start = static_clouds[first_label]
    _plot_static_icp(
        va_start, vm_start, icp_results[first_label], out_dir / "static_icp_alignment.png"
    )
    _plot_sensor_layout_and_turns(
        p_avia_mid_cal,
        icp_results,
        turn_gnss_avia,
        turn_gnss_mid,
        turn_avia_mid,
        ate_summary,
        out_dir / "sensor_layout_and_turns.png",
    )
    _plot_time_lag_degeneracy(
        sweep_mid,
        sweep_avia,
        joint_mid,
        joint_avia,
        xcorr_odom_mid,
        xcorr_mid_avia,
        xcorr_odom_avia,
        out_dir / "time_lag_degeneracy.png",
    )

    summary: dict[str, Any] = {
        "calibration_md": {
            "p_avia_mid360_m": p_avia_mid_cal.round(6).tolist(),
            "p_avia_gnss_m": P_AVIA_GNSS_CAL.tolist(),
        },
        "static_icp": {
            label: {
                "p_avia_mid360_m": res.p_src_of_dst_m.round(6).tolist(),
                "t_mid_avia_m": res.t_dst_src.round(6).tolist(),
                "initial_median_m": round(res.initial_median_m, 6),
                "final_median_m": round(res.final_median_m, 6),
                "n_src": res.n_src,
                "n_inliers": res.n_inliers,
                "rotation_diff_deg": round(res.rotation_diff_deg, 4),
                "euler_xyz_deg": res.euler_xyz_deg.round(4).tolist(),
            }
            for label, res in icp_results.items()
        },
        "turn_window_2d": {
            "gnss_minus_avia_level_xy_m": turn_gnss_avia.p_level_xy_m.round(6).tolist(),
            "gnss_minus_avia_rms_m": [
                round(turn_gnss_avia.rms_before_m, 6),
                round(turn_gnss_avia.rms_after_m, 6),
            ],
            "gnss_minus_avia_windows": turn_gnss_avia.n_windows,
            "gnss_minus_mid360_level_xy_m": turn_gnss_mid.p_level_xy_m.round(6).tolist(),
            "gnss_minus_mid360_rms_m": [
                round(turn_gnss_mid.rms_before_m, 6),
                round(turn_gnss_mid.rms_after_m, 6),
            ],
            "gnss_minus_mid360_windows": turn_gnss_mid.n_windows,
            "avia_minus_mid360_direct_xy_m": turn_avia_mid.p_level_xy_m.round(6).tolist(),
            "avia_minus_mid360_triangle_xy_m": (
                turn_gnss_avia.p_level_xy_m - turn_gnss_mid.p_level_xy_m
            )
            .round(6)
            .tolist(),
            "avia_minus_mid360_rms_m": [
                round(turn_avia_mid.rms_before_m, 6),
                round(turn_avia_mid.rms_after_m, 6),
            ],
            "avia_minus_mid360_windows": turn_avia_mid.n_windows,
        },
        "global_ate_rms_m": {
            k: {sub_k: round(sub_v, 6) for sub_k, sub_v in v.items()}
            for k, v in ate_summary.items()
        },
        "joint_5s_lever_and_lag": {
            "mid360": {
                "p_sensor_m": joint_mid.p_sensor_m.round(6).tolist(),
                "ref_lag_ms": round(joint_mid.ref_lag_s * 1000.0, 3),
                "rms_before_m": round(joint_mid.rms_before_m, 6),
                "rms_after_m": round(joint_mid.rms_after_m, 6),
                "n_windows": joint_mid.n_windows,
            },
            "avia": {
                "p_sensor_m": joint_avia.p_sensor_m.round(6).tolist(),
                "ref_lag_ms": round(joint_avia.ref_lag_s * 1000.0, 3),
                "rms_before_m": round(joint_avia.rms_before_m, 6),
                "rms_after_m": round(joint_avia.rms_after_m, 6),
                "n_windows": joint_avia.n_windows,
            },
        },
        "angular_rate_xcorr": {
            "odom_vs_mid360": {
                "best_lag_ms": round(xcorr_odom_mid.best_lag_s * 1000.0, 2),
                "best_corr": round(xcorr_odom_mid.best_corr, 4),
            },
            "mid360_vs_avia": {
                "best_lag_ms": round(xcorr_mid_avia.best_lag_s * 1000.0, 2),
                "best_corr": round(xcorr_mid_avia.best_corr, 4),
            },
            "odom_vs_avia": {
                "best_lag_ms": round(xcorr_odom_avia.best_lag_s * 1000.0, 2),
                "best_corr": round(xcorr_odom_avia.best_corr, 4),
            },
        },
        "naive_global_lag_sweep_zero_lever": {
            "mid360_best_lag_ms": sweep_mid.best_lag_ms,
            "mid360_best_ate_rms_m": round(sweep_mid.best_ate_rms_m, 6),
            "avia_best_lag_ms": sweep_avia.best_lag_ms,
            "avia_best_ate_rms_m": round(sweep_avia.best_ate_rms_m, 6),
        },
    }
    json_path = out_dir / "lever_arm_diagnostics.json"
    json_path.write_text(json.dumps(summary, indent=2) + "\n", newline="\n")
    log.info("Wrote diagnostics JSON and 3 plots to %s", out_dir)
    return summary


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bag", type=Path, required=True, help="Path to Outdoor01.bag")
    parser.add_argument("--reference", type=Path, required=True, help="Path to Outdoor01.txt")
    parser.add_argument(
        "--mid360", type=Path, required=True, help="KISS-ICP Mid-360 trajectory.tum"
    )
    parser.add_argument("--avia", type=Path, required=True, help="KISS-ICP Avia trajectory.tum")
    parser.add_argument("--odom", type=Path, required=True, help="Wheel /odom trajectory.tum")
    parser.add_argument("--out-dir", type=Path, required=True, help="Directory for JSON and PNGs")
    args = parser.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    run_diagnostics(
        args.bag,
        args.reference,
        args.mid360,
        args.avia,
        args.odom,
        args.out_dir,
    )


if __name__ == "__main__":
    main()
