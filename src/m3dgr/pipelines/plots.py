"""Headless matplotlib visualizations for trajectory evaluation runs."""

from __future__ import annotations

from pathlib import Path

import numpy as np
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure

from m3dgr.core.evaluation import (
    SEGMENT_ORDER,
    SEGMENT_STATIONARY,
    SEGMENT_STRAIGHT,
    SEGMENT_TURNING,
)
from m3dgr.pipelines.evaluation import EvaluationOutputs

PLOT_DPI = 150
REFERENCE_RESOLUTION_FLOOR_M = 0.02  # ~2 cm horizontal precision floor (docs/data.md)

_SEGMENT_COLORS = {
    SEGMENT_STATIONARY: "#7f8c8d",
    SEGMENT_STRAIGHT: "#1f77b4",
    SEGMENT_TURNING: "#d62728",
}


def _save_figure(fig: Figure, path: Path) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    FigureCanvasAgg(fig)
    fig.savefig(path, dpi=PLOT_DPI)


def _plot_trajectory_xy(outputs: EvaluationOutputs, out_path: Path, title_prefix: str) -> None:
    ref = outputs.matched.ref_xyz_m
    est = outputs.aligned_est_xyz_m
    err = outputs.ate.errors_m

    fig = Figure(figsize=(12, 5.2), layout="constrained")
    ax_path, ax_err = fig.subplots(1, 2)

    ax_path.plot(ref[:, 0], ref[:, 1], color="#2c3e50", lw=1.6, label="Reference (GNSS)")
    ax_path.plot(est[:, 0], est[:, 1], color="#e67e22", lw=1.2, alpha=0.9, label="Aligned estimate")
    ax_path.scatter(ref[0, 0], ref[0, 1], color="#27ae60", s=45, zorder=5, label="Start")
    ax_path.scatter(
        ref[-1, 0], ref[-1, 1], color="#c0392b", marker="x", s=50, zorder=5, label="End"
    )
    ax_path.set_aspect("equal", adjustable="datalim")
    ax_path.set_xlabel("x [m]")
    ax_path.set_ylabel("y [m]")
    ax_path.set_title("Top-down aligned path")
    ax_path.grid(True, alpha=0.3)
    ax_path.legend(loc="best", fontsize=8)

    sc = ax_err.scatter(est[:, 0], est[:, 1], c=err, cmap="viridis", s=10)
    ax_err.set_aspect("equal", adjustable="datalim")
    ax_err.set_xlabel("x [m]")
    ax_err.set_ylabel("y [m]")
    ax_err.set_title("ATE along trajectory")
    ax_err.grid(True, alpha=0.3)
    cbar = fig.colorbar(sc, ax=ax_err, shrink=0.9)
    cbar.set_label("ATE [m]")

    fig.suptitle(f"{title_prefix} — aligned trajectory (ATE RMS = {outputs.ate.rms_m:.3f} m)")
    _save_figure(fig, out_path)


def _plot_ate_over_time(outputs: EvaluationOutputs, out_path: Path, title_prefix: str) -> None:
    stamps = outputs.matched.stamps_ns
    t_s = (stamps - stamps[0]).astype(np.float64) / 1e9
    err = outputs.ate.errors_m
    labels = outputs.segment_labels

    fig = Figure(figsize=(10.5, 4.2), layout="constrained")
    ax = fig.subplots(1, 1)

    ax.plot(t_s, err, color="#bdc3c7", lw=0.8, zorder=1)
    for seg in SEGMENT_ORDER:
        mask = labels == seg
        if bool(mask.any()):
            ax.scatter(
                t_s[mask],
                err[mask],
                color=_SEGMENT_COLORS[seg],
                s=10,
                label=f"{seg} (n={int(mask.sum())})",
                zorder=2,
            )

    ax.axhline(
        outputs.ate.rms_m,
        color="#2c3e50",
        ls="--",
        lw=1.2,
        label=f"RMS = {outputs.ate.rms_m:.3f} m",
    )
    ax.axhline(
        outputs.ate.median_m,
        color="#27ae60",
        ls=":",
        lw=1.2,
        label=f"Median = {outputs.ate.median_m:.3f} m",
    )
    ax.axhline(
        REFERENCE_RESOLUTION_FLOOR_M,
        color="#7f8c8d",
        ls="-.",
        lw=1.0,
        label=f"Ref noise floor (~{REFERENCE_RESOLUTION_FLOOR_M:.2f} m)",
    )
    ax.set_xlabel("Time from first matched fix [s]")
    ax.set_ylabel("Position ATE [m]")
    ax.set_title(f"{title_prefix} — ATE over time by motion segment")
    ax.set_ylim(bottom=0.0)
    ax.grid(True, alpha=0.3)
    ax.legend(loc="best", fontsize=8, ncol=2)
    _save_figure(fig, out_path)


def _plot_error_breakdown(outputs: EvaluationOutputs, out_path: Path, title_prefix: str) -> None:
    fig = Figure(figsize=(11.5, 4.4), layout="constrained")
    ax_bar, ax_cdf = fig.subplots(1, 2)

    categories = ["overall", *[s for s in SEGMENT_ORDER if s in outputs.ate_by_segment]]
    stats_list = [
        outputs.ate,
        *[outputs.ate_by_segment[s] for s in SEGMENT_ORDER if s in outputs.ate_by_segment],
    ]
    x = np.arange(len(categories), dtype=np.float64)
    width = 0.36
    rms_vals = [st.rms_m for st in stats_list]
    med_vals = [st.median_m for st in stats_list]

    bars_rms = ax_bar.bar(x - width / 2, rms_vals, width, color="#2980b9", label="RMS")
    bars_med = ax_bar.bar(x + width / 2, med_vals, width, color="#16a085", label="Median")
    for bar in (*bars_rms, *bars_med):
        h = bar.get_height()
        ax_bar.text(
            bar.get_x() + bar.get_width() / 2,
            h,
            f"{h:.3f}",
            ha="center",
            va="bottom",
            fontsize=7.5,
        )
    ax_bar.axhline(REFERENCE_RESOLUTION_FLOOR_M, color="#7f8c8d", ls="-.", lw=1.0)
    ax_bar.set_xticks(x, categories)
    ax_bar.set_ylabel("ATE [m]")
    ax_bar.set_title("ATE by motion segment")
    ax_bar.set_ylim(bottom=0.0, top=max(rms_vals) * 1.18)
    ax_bar.grid(True, axis="y", alpha=0.3)
    ax_bar.legend(loc="best", fontsize=8)

    for delta_m, rpe_stats in sorted(outputs.rpe_by_delta_m.items()):
        sorted_err = np.sort(rpe_stats.errors_m)
        cdf = np.arange(1, len(sorted_err) + 1, dtype=np.float64) / len(sorted_err)
        ax_cdf.plot(
            sorted_err,
            cdf,
            lw=1.5,
            label=f"delta={delta_m:g} m (RMS={rpe_stats.rms_m:.3f} m)",
        )
    ax_cdf.set_xlabel("Relative displacement error [m]")
    ax_cdf.set_ylabel("Cumulative fraction")
    ax_cdf.set_title("RPE empirical CDF")
    ax_cdf.set_xlim(left=0.0)
    ax_cdf.set_ylim(0.0, 1.02)
    ax_cdf.grid(True, alpha=0.3)
    ax_cdf.legend(loc="lower right", fontsize=8)

    fig.suptitle(f"{title_prefix} — segment breakdown & RPE distribution")
    _save_figure(fig, out_path)


def save_evaluation_plots(
    outputs: EvaluationOutputs,
    out_dir: Path,
    title_prefix: str,
) -> list[Path]:
    """Generate the per-run evaluation PNG figures in ``out_dir``."""
    paths = [
        out_dir / "trajectory_xy.png",
        out_dir / "ate_over_time.png",
        out_dir / "error_breakdown.png",
    ]
    _plot_trajectory_xy(outputs, paths[0], title_prefix)
    _plot_ate_over_time(outputs, paths[1], title_prefix)
    _plot_error_breakdown(outputs, paths[2], title_prefix)
    return paths


def save_comparison_plots(
    runs: dict[str, EvaluationOutputs],
    out_path: Path,
    title: str = "Trajectory evaluation comparison",
    *,
    log_scale: bool = False,
) -> Path:
    """Save a multi-method comparison plot (ATE over time and metric summary bars)."""
    if not runs:
        raise ValueError("runs must not be empty")
    fig = Figure(figsize=(12, 4.6), layout="constrained")
    ax_time, ax_bar = fig.subplots(1, 2)

    for label, outputs in runs.items():
        stamps = outputs.matched.stamps_ns
        t_s = (stamps - stamps[0]).astype(np.float64) / 1e9
        ax_time.plot(
            t_s, outputs.ate.errors_m, lw=1.2, label=f"{label} (RMS={outputs.ate.rms_m:.3f} m)"
        )
    ax_time.axhline(
        REFERENCE_RESOLUTION_FLOOR_M,
        color="#7f8c8d",
        ls="-.",
        lw=1.0,
        label=f"Ref floor (~{REFERENCE_RESOLUTION_FLOOR_M:.2f} m)",
    )
    ax_time.set_xlabel("Time from first matched fix [s]")
    ax_time.set_ylabel("Position ATE [m]")
    ax_time.set_title("ATE over time")
    if log_scale:
        ax_time.set_yscale("log")
        ax_time.set_ylim(bottom=0.01)
    else:
        ax_time.set_ylim(bottom=0.0)
    ax_time.grid(True, alpha=0.3)
    ax_time.legend(loc="best", fontsize=8)

    metric_names = ["ATE\noverall", "ATE\nstraight", "ATE\nturning", "RPE\n10 m", "RPE\n50 m"]
    x = np.arange(len(metric_names), dtype=np.float64)
    n_runs = len(runs)
    width = 0.72 / n_runs
    max_val = 0.0
    for idx, (label, outputs) in enumerate(runs.items()):
        vals = [
            outputs.ate.rms_m,
            outputs.ate_by_segment[SEGMENT_STRAIGHT].rms_m
            if SEGMENT_STRAIGHT in outputs.ate_by_segment
            else 0.0,
            outputs.ate_by_segment[SEGMENT_TURNING].rms_m
            if SEGMENT_TURNING in outputs.ate_by_segment
            else 0.0,
            outputs.rpe_by_delta_m[10.0].rms_m if 10.0 in outputs.rpe_by_delta_m else 0.0,
            outputs.rpe_by_delta_m[50.0].rms_m if 50.0 in outputs.rpe_by_delta_m else 0.0,
        ]
        max_val = max(max_val, *vals)
        offset = (idx - (n_runs - 1) / 2) * width
        bars = ax_bar.bar(x + offset, vals, width, label=label)
        for bar in bars:
            h = bar.get_height()
            label_text = f"{h:.2f}" if h >= 1.0 else f"{h:.3f}"
            ax_bar.text(
                bar.get_x() + bar.get_width() / 2,
                h,
                label_text,
                ha="center",
                va="bottom",
                fontsize=7.0,
            )

    ax_bar.set_xticks(x, metric_names)
    ax_bar.set_ylabel("RMS error [m]")
    ax_bar.set_title("RMS summary across metrics and segments")
    if log_scale:
        ax_bar.set_yscale("log")
        ax_bar.set_ylim(bottom=0.01, top=max_val * 2.2 if max_val > 0.0 else 1.0)
    else:
        ax_bar.set_ylim(bottom=0.0, top=max_val * 1.18 if max_val > 0.0 else 1.0)
    ax_bar.grid(True, axis="y", alpha=0.3)
    ax_bar.legend(loc="best", fontsize=8)

    fig.suptitle(title)
    _save_figure(fig, out_path)
    return out_path
