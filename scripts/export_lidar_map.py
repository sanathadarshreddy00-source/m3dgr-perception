"""Export the leveled FAST-LIO2 Mid-360 3D PLY map and curated README figures.

Generates:
1. ``outputs/maps/fast_lio2_mid360_outdoor01.ply`` (gitignored binary PLY in
   leveled ENU coordinates, ``0.15 m`` voxel-averaged centroids + intensity +
   height-colored RGB).
2. ``docs/assets/lidar_suite_overview.png`` (aligned XY paths + 8-way RMS bars).
3. ``docs/assets/outdoor01_map_3d.png`` (BEV + 3D render of the exported map).
"""

from __future__ import annotations

import argparse
import json
import logging
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from numpy.typing import NDArray
from prepare_glim_bag import decode_livox_cdr
from rosbags.highlevel import AnyReader
from scipy.spatial.transform import Rotation, Slerp

from m3dgr.io.config import load_yaml
from m3dgr.io.odom import read_odom_speeds
from m3dgr.io.tum import read_reference_triplets, read_tum
from m3dgr.pipelines.evaluation import EvaluationConfig, EvaluationOutputs, evaluate_trajectory

log = logging.getLogger(__name__)

# Built-in Mid-360 IMU offset T_imu_lidar from configs/fast_lio2/mid360.yaml (R = I).
DEFAULT_T_IMU_LIDAR = np.array([-0.011, -0.02329, 0.04412], dtype=np.float64)

_VOXEL_KEY_DTYPE = np.dtype([("kx", "<i8"), ("ky", "<i8"), ("kz", "<i8")])
_PLY_VERTEX_DTYPE = np.dtype(
    [
        ("x", "<f4"),
        ("y", "<f4"),
        ("z", "<f4"),
        ("intensity", "<f4"),
        ("r", "u1"),
        ("g", "u1"),
        ("b", "u1"),
    ]
)

DEFAULT_EVAL_RUNS: tuple[tuple[str, Path], ...] = (
    ("KISS-ICP Mid-360", Path("configs/evaluation/kiss_icp_mid360.yaml")),
    ("KISS-SLAM Mid-360", Path("configs/evaluation/kiss_slam_mid360.yaml")),
    ("FAST-LIO2 Mid-360", Path("configs/evaluation/fast_lio2_mid360.yaml")),
    ("GLIM Mid-360", Path("configs/evaluation/glim_mid360.yaml")),
    ("KISS-ICP Avia", Path("configs/evaluation/kiss_icp_avia.yaml")),
    ("KISS-SLAM Avia", Path("configs/evaluation/kiss_slam_avia.yaml")),
    ("FAST-LIO2 Avia", Path("configs/evaluation/fast_lio2_avia.yaml")),
    ("GLIM Avia", Path("configs/evaluation/glim_avia.yaml")),
)


def voxel_downsample(
    xyz: NDArray[np.float64],
    intensity: NDArray[np.float32],
    voxel_size_m: float,
    counts: NDArray[np.float64] | None = None,
) -> tuple[NDArray[np.float64], NDArray[np.float32], NDArray[np.float64]]:
    """Average points per occupied 3D voxel, optionally weighted by ``counts``."""
    if voxel_size_m <= 0.0:
        raise ValueError(f"voxel_size_m must be > 0, got {voxel_size_m}")
    if len(xyz) == 0:
        return (
            np.empty((0, 3), dtype=np.float64),
            np.empty((0,), dtype=np.float32),
            np.empty((0,), dtype=np.float64),
        )

    w = np.ones(len(xyz), dtype=np.float64) if counts is None else counts.astype(np.float64)
    keys = np.ascontiguousarray(np.floor(xyz / voxel_size_m).astype(np.int64))
    key_view = keys.view(_VOXEL_KEY_DTYPE).ravel()
    _, inv = np.unique(key_view, return_inverse=True)

    total_w = np.bincount(inv, weights=w).astype(np.float64)
    out_xyz = np.column_stack(
        [
            np.bincount(inv, weights=xyz[:, 0] * w) / total_w,
            np.bincount(inv, weights=xyz[:, 1] * w) / total_w,
            np.bincount(inv, weights=xyz[:, 2] * w) / total_w,
        ]
    )
    out_int = (np.bincount(inv, weights=intensity.astype(np.float64) * w) / total_w).astype(
        np.float32
    )
    return out_xyz, out_int, total_w


def height_colors_rgb(
    z_m: NDArray[np.float64],
    *,
    z_min_m: float = -0.5,
    z_max_m: float = 10.0,
) -> NDArray[np.uint8]:
    """Map ENU heights ``z_m`` into ``(N, 3)`` uint8 RGB colors using ``turbo``."""
    norm = np.clip((z_m - z_min_m) / (z_max_m - z_min_m), 0.0, 1.0)
    rgba = plt.get_cmap("turbo")(norm)
    return (rgba[:, :3] * 255.0).round().astype(np.uint8)


def write_binary_ply(
    path: Path,
    xyz: NDArray[np.float64],
    intensity: NDArray[np.float32],
    rgb: NDArray[np.uint8],
) -> None:
    """Write a little-endian binary PLY file with position, intensity, and RGB color."""
    if not (len(xyz) == len(intensity) == len(rgb)):
        raise ValueError("xyz, intensity, and rgb must have identical length")
    path.parent.mkdir(parents=True, exist_ok=True)
    n = len(xyz)
    header = (
        "ply\n"
        "format binary_little_endian 1.0\n"
        f"element vertex {n}\n"
        "property float x\n"
        "property float y\n"
        "property float z\n"
        "property float intensity\n"
        "property uchar red\n"
        "property uchar green\n"
        "property uchar blue\n"
        "end_header\n"
    ).encode("ascii")

    verts = np.empty(n, dtype=_PLY_VERTEX_DTYPE)
    verts["x"] = xyz[:, 0].astype("<f4")
    verts["y"] = xyz[:, 1].astype("<f4")
    verts["z"] = xyz[:, 2].astype("<f4")
    verts["intensity"] = intensity.astype("<f4")
    verts["r"] = rgb[:, 0]
    verts["g"] = rgb[:, 1]
    verts["b"] = rgb[:, 2]

    with path.open("wb") as f:
        f.write(header)
        f.write(verts.tobytes())


def build_leveled_mid360_map(
    bag_dir: Path,
    traj_path: Path,
    metrics_path: Path,
    *,
    voxel_size_m: float = 0.15,
    min_range_m: float = 1.0,
    max_range_m: float = 50.0,
    chunk_scans: int = 200,
) -> tuple[NDArray[np.float64], NDArray[np.float32], NDArray[np.float64]]:
    """Accumulate Mid-360 scans along the FAST-LIO2 trajectory aligned to ENU."""
    traj = read_tum(traj_path, world_frame="camera_init", body_frame="mid360_imu")
    metrics = json.loads(metrics_path.read_text(encoding="utf-8"))
    align = metrics["alignment"]
    R_enu_cam = np.asarray(align["R_ref_est"], dtype=np.float64)
    t_enu_cam = np.asarray(align["t_ref_est"], dtype=np.float64)

    stamps_ns = traj.stamps_ns
    pos_cam = traj.T_world_body[:, :3, 3]
    slerp = Slerp(stamps_ns, Rotation.from_matrix(traj.T_world_body[:, :3, :3]))

    acc_xyz: list[NDArray[np.float64]] = []
    acc_int: list[NDArray[np.float32]] = []
    acc_cnt: list[NDArray[np.float64]] = []

    buf_xyz: list[NDArray[np.float64]] = []
    buf_int: list[NDArray[np.float32]] = []
    scans_used = 0

    def _flush_chunk() -> None:
        if not buf_xyz:
            return
        vx, vi, vc = voxel_downsample(
            np.vstack(buf_xyz), np.concatenate(buf_int), voxel_size_m=voxel_size_m
        )
        acc_xyz.append(vx)
        acc_int.append(vi)
        acc_cnt.append(vc)
        buf_xyz.clear()
        buf_int.clear()

    with AnyReader([bag_dir]) as reader:
        conns = [c for c in reader.connections if c.topic == "/livox/mid360/lidar"]
        if not conns:
            raise ValueError(f"missing /livox/mid360/lidar in {bag_dir}")
        for _, _, raw in reader.messages(connections=conns):
            decoded, refl = decode_livox_cdr(raw, "mid360")
            scan = decoded.scan
            # Use sweep midpoint (+50 ms) inside the trajectory time span.
            mid_ns = int(scan.stamp_ns) + 50_000_000
            if mid_ns < int(stamps_ns[0]) or mid_ns > int(stamps_ns[-1]):
                continue

            pts = scan.points
            ranges = np.linalg.norm(pts, axis=1)
            keep = (ranges >= min_range_m) & (ranges <= max_range_m)
            if not bool(keep.any()):
                continue
            pts_imu = pts[keep] + DEFAULT_T_IMU_LIDAR

            R_cam_imu = slerp([mid_ns]).as_matrix()[0]
            t_cam_imu = np.array([np.interp(mid_ns, stamps_ns, pos_cam[:, k]) for k in range(3)])
            pts_cam = pts_imu @ R_cam_imu.T + t_cam_imu
            pts_enu = pts_cam @ R_enu_cam.T + t_enu_cam

            buf_xyz.append(pts_enu)
            buf_int.append(refl[keep])
            scans_used += 1
            if len(buf_xyz) >= chunk_scans:
                _flush_chunk()

    _flush_chunk()
    out_xyz, out_int, _ = voxel_downsample(
        np.vstack(acc_xyz),
        np.concatenate(acc_int),
        voxel_size_m=voxel_size_m,
        counts=np.concatenate(acc_cnt),
    )
    traj_enu = pos_cam @ R_enu_cam.T + t_enu_cam
    log.info(
        "Accumulated %d scans -> %d voxels (%.2f m grid)", scans_used, len(out_xyz), voxel_size_m
    )
    return out_xyz, out_int, traj_enu


def render_overview_figure(out_path: Path) -> None:
    """Render ``lidar_suite_overview.png`` with aligned XY tracks and 8-way RMS bars."""
    ref, _ = read_reference_triplets(Path("data/raw/Outdoor01.txt"))
    odom_stamps, odom_lin, odom_ang = read_odom_speeds(Path("data/raw/Outdoor01.bag"), "/odom")

    evals: list[tuple[str, EvaluationOutputs]] = []
    for label, cfg_path in DEFAULT_EVAL_RUNS:
        cfg = EvaluationConfig.model_validate(load_yaml(cfg_path))
        est = read_tum(
            cfg.estimate_tum,
            world_frame=cfg.estimate_world_frame,
            body_frame=cfg.estimate_body_frame,
        )
        ev = evaluate_trajectory(
            ref,
            est,
            odom_stamps,
            odom_lin,
            odom_ang,
            with_scale=cfg.with_scale,
            lever_arm_body_m=cfg.lever_arm_body_m,
            rpe_deltas_m=cfg.rpe_deltas_m,
            segment_thresholds=cfg.segment_thresholds,
        )
        evals.append((label, ev))

    fig, (ax_xy, ax_bar) = plt.subplots(
        1, 2, figsize=(14.0, 5.4), gridspec_kw={"width_ratios": [1.0, 1.18]}
    )

    ref_xyz = ref.T_world_body[:, :3, 3]
    ax_xy.plot(ref_xyz[:, 0], ref_xyz[:, 1], color="#1f2937", lw=2.2, label="Reference (RTK GNSS)")
    xy_picks = [
        ("KISS-ICP Mid-360", "#1f77b4", 1.2, "-"),
        ("KISS-SLAM Mid-360", "#17becf", 1.2, "--"),
        ("FAST-LIO2 Mid-360", "#2ca02c", 1.4, "-"),
        ("FAST-LIO2 Avia", "#8c564b", 1.2, "-."),
        ("GLIM Avia", "#d62728", 1.2, ":"),
    ]
    by_label = dict(evals)
    for name, col, lw, ls in xy_picks:
        pts = by_label[name].aligned_est_xyz_m
        ax_xy.plot(pts[:, 0], pts[:, 1], color=col, lw=lw, ls=ls, alpha=0.92, label=name)
    ax_xy.scatter(
        [ref_xyz[0, 0]], [ref_xyz[0, 1]], color="#10b981", s=45, zorder=5, label="Start / End"
    )
    ax_xy.set_title("Aligned trajectories in ENU (SE(3))", fontsize=11.5)
    ax_xy.set_xlabel("East x [m]")
    ax_xy.set_ylabel("North y [m]")
    ax_xy.set_aspect("equal", adjustable="datalim")
    ax_xy.grid(True, alpha=0.28)
    ax_xy.legend(loc="lower left", fontsize=8.0, framealpha=0.94)

    cats = ["ATE overall", "RPE 10 m", "RPE 50 m"]
    x = np.arange(len(cats))
    n = len(evals)
    width = 0.82 / n
    colors = [
        "#1f77b4",
        "#17becf",
        "#2ca02c",
        "#ff7f0e",
        "#9467bd",
        "#e377c2",
        "#8c564b",
        "#d62728",
    ]
    max_val = 0.0
    for i, ((label, ev), col) in enumerate(zip(evals, colors, strict=True)):
        vals = [
            ev.ate.rms_m,
            ev.rpe_by_delta_m[10.0].rms_m,
            ev.rpe_by_delta_m[50.0].rms_m,
        ]
        max_val = max(max_val, max(vals))
        offs = x + (i - (n - 1) / 2.0) * width
        bars = ax_bar.bar(offs, vals, width=width * 0.92, color=col, label=label)
        for bar, v in zip(bars, vals, strict=True):
            ax_bar.text(
                bar.get_x() + bar.get_width() / 2.0,
                v + 0.010,
                f"{v:.3f}",
                ha="center",
                va="bottom",
                rotation=90,
                fontsize=7.3,
            )

    ax_bar.axhline(
        0.13, color="0.45", ls="--", lw=1.0, label="D-019 lever-arm floor (~0.10-0.13 m)"
    )
    ax_bar.set_title("8-way LiDAR RMS errors (lever_arm = 0)", fontsize=11.5)
    ax_bar.set_ylabel("RMS error [m]")
    ax_bar.set_xticks(x)
    ax_bar.set_xticklabels(cats)
    ax_bar.set_ylim(0.0, max_val * 1.28)
    ax_bar.grid(True, axis="y", alpha=0.28)
    ax_bar.legend(loc="upper left", ncol=2, fontsize=7.6, framealpha=0.94)

    fig.suptitle("M3DGR Outdoor01 — LiDAR & LiDAR-Inertial Benchmark Summary", fontsize=13.0)
    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=135)
    plt.close(fig)
    log.info("Wrote %s (%.1f KB)", out_path, out_path.stat().st_size / 1024.0)


def render_map_figure(
    xyz: NDArray[np.float64],
    traj_enu: NDArray[np.float64],
    out_path: Path,
) -> None:
    """Render BEV + 3D perspective PNG preview of the leveled ENU map."""
    fig = plt.figure(figsize=(14.0, 5.6), facecolor="#0d1117")
    ax_bev = fig.add_subplot(1, 2, 1, facecolor="#0d1117")
    ax_3d = fig.add_subplot(1, 2, 2, projection="3d", facecolor="#0d1117")

    # Sort low-to-high so tall trees/buildings paint cleanly above ground points.
    order = np.argsort(xyz[:, 2])
    xyz_s = xyz[order]
    stride_bev = max(1, len(xyz_s) // 110_000)
    bev = xyz_s[::stride_bev]

    sc = ax_bev.scatter(
        bev[:, 0],
        bev[:, 1],
        c=np.clip(bev[:, 2], -0.5, 10.0),
        cmap="turbo",
        s=0.40,
        alpha=0.85,
        linewidths=0,
    )
    ax_bev.plot(
        traj_enu[:, 0], traj_enu[:, 1], color="#ffffff", lw=1.3, alpha=0.9, label="FAST-LIO2 path"
    )
    ax_bev.set_title("Top-down ENU map (0.15 m voxels)", color="#e6edf3", fontsize=11.5)
    ax_bev.set_xlabel("East x [m]", color="#c9d1d9")
    ax_bev.set_ylabel("North y [m]", color="#c9d1d9")
    ax_bev.set_aspect("equal", adjustable="datalim")
    ax_bev.tick_params(colors="#c9d1d9")
    for spine in ax_bev.spines.values():
        spine.set_color("#30363d")
    ax_bev.legend(loc="lower left", fontsize=8.5, facecolor="#161b22", labelcolor="#e6edf3")

    cbar = fig.colorbar(sc, ax=ax_bev, fraction=0.042, pad=0.03)
    cbar.set_label("Height z [m]", color="#c9d1d9")
    cbar.ax.tick_params(colors="#c9d1d9")

    stride_3d = max(1, len(xyz_s) // 70_000)
    p3 = xyz_s[::stride_3d]
    ax_3d.scatter(
        p3[:, 0],
        p3[:, 1],
        p3[:, 2],
        c=np.clip(p3[:, 2], -0.5, 10.0),
        cmap="turbo",
        s=0.40,
        alpha=0.80,
        linewidths=0,
    )
    ax_3d.plot(traj_enu[:, 0], traj_enu[:, 1], traj_enu[:, 2] + 0.3, color="#ffffff", lw=1.2)
    ax_3d.view_init(elev=30, azim=-126)
    ax_3d.set_xlim(-175.0, 25.0)
    ax_3d.set_ylim(-60.0, 75.0)
    ax_3d.set_zlim(-1.0, 22.0)
    ax_3d.set_box_aspect((200.0, 135.0, 38.0))
    ax_3d.set_title("3D perspective (leveled ENU)", color="#e6edf3", fontsize=11.5)
    ax_3d.set_xlabel("East [m]", color="#c9d1d9", labelpad=6)
    ax_3d.set_ylabel("North [m]", color="#c9d1d9", labelpad=6)
    ax_3d.set_zlabel("Up [m]", color="#c9d1d9", labelpad=4)
    ax_3d.tick_params(colors="#c9d1d9", labelsize=8)
    for pane in (ax_3d.xaxis.pane, ax_3d.yaxis.pane, ax_3d.zaxis.pane):
        pane.set_facecolor((0.08, 0.10, 0.14, 1.0))
        pane.set_edgecolor("#30363d")

    fig.suptitle(
        f"FAST-LIO2 Mid-360 Point-Cloud Map on M3DGR Outdoor01 ({len(xyz):,} voxels)",
        color="#f0f6fc",
        fontsize=13.0,
    )
    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=112, facecolor=fig.get_facecolor())
    plt.close(fig)
    log.info("Wrote %s (%.1f KB)", out_path, out_path.stat().st_size / 1024.0)


def read_binary_ply_xyz(path: Path) -> NDArray[np.float64]:
    """Read vertex ``(N, 3)`` coordinates from a binary PLY written by :func:`write_binary_ply`."""
    raw = path.read_bytes()
    marker = b"end_header\n"
    idx = raw.index(marker)
    payload = raw[idx + len(marker) :]
    verts = np.frombuffer(payload, dtype=_PLY_VERTEX_DTYPE)
    return np.column_stack([verts["x"], verts["y"], verts["z"]]).astype(np.float64)


def main(argv: list[str] | None = None) -> int:
    """Export PLY map and generate README summary PNGs."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--bag", type=Path, default=Path("data/interim/Outdoor01_ros2"))
    parser.add_argument(
        "--traj",
        type=Path,
        default=Path("outputs/fast_lio2/mid360_20261206T122307Z_b90e3e4/trajectory.tum"),
    )
    parser.add_argument(
        "--metrics",
        type=Path,
        default=Path("outputs/evaluation/fast_lio2_mid360_20261206T123624Z_b90e3e4/metrics.json"),
    )
    parser.add_argument(
        "--ply-out",
        type=Path,
        default=Path("outputs/maps/fast_lio2_mid360_outdoor01.ply"),
    )
    parser.add_argument(
        "--overview-out",
        type=Path,
        default=Path("docs/assets/lidar_suite_overview.png"),
    )
    parser.add_argument(
        "--map-fig-out",
        type=Path,
        default=Path("docs/assets/outdoor01_map_3d.png"),
    )
    parser.add_argument("--voxel-size-m", type=float, default=0.15)
    parser.add_argument("--reuse-ply", action="store_true")
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")

    if args.reuse_ply and args.ply_out.is_file():
        xyz = read_binary_ply_xyz(args.ply_out)
        traj = read_tum(args.traj, world_frame="camera_init", body_frame="mid360_imu")
        align = json.loads(args.metrics.read_text(encoding="utf-8"))["alignment"]
        R_enu_cam = np.asarray(align["R_ref_est"], dtype=np.float64)
        t_enu_cam = np.asarray(align["t_ref_est"], dtype=np.float64)
        traj_enu = traj.T_world_body[:, :3, 3] @ R_enu_cam.T + t_enu_cam
    else:
        xyz, intensity, traj_enu = build_leveled_mid360_map(
            args.bag,
            args.traj,
            args.metrics,
            voxel_size_m=args.voxel_size_m,
        )
        rgb = height_colors_rgb(xyz[:, 2])
        write_binary_ply(args.ply_out, xyz, intensity, rgb)
        log.info(
            "Wrote %s (%d vertices, %.2f MB)",
            args.ply_out,
            len(xyz),
            args.ply_out.stat().st_size / (1024.0 * 1024.0),
        )
    render_overview_figure(args.overview_out)
    render_map_figure(xyz, traj_enu, args.map_fig_out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
