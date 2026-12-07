"""Plot C++ vs Python ROS 2 Livox preprocessing latency, CPU, and RSS benchmarks."""

from __future__ import annotations

import argparse
import json
import logging
import sys
from pathlib import Path
from typing import Any

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

log = logging.getLogger(__name__)


def _load_stats(path: Path) -> dict[str, Any]:
    data = json.loads(path.read_text(encoding="utf-8"))
    assert isinstance(data, dict)
    return data


def plot_cpp_vs_python(
    mid360_dir: Path,
    avia_dir: Path,
    out_path: Path,
) -> None:
    """Render latency percentile + resource comparison PNG from benchmark directories."""
    pairs = [
        ("Mid-360 C++", _load_stats(mid360_dir / "cpp_stats.json"), "#1f77b4"),
        ("Mid-360 Python", _load_stats(mid360_dir / "python_stats.json"), "#ff7f0e"),
        ("Avia C++", _load_stats(avia_dir / "cpp_stats.json"), "#2ca02c"),
        ("Avia Python", _load_stats(avia_dir / "python_stats.json"), "#d62728"),
    ]

    fig, (ax_lat, ax_res) = plt.subplots(1, 2, figsize=(13.5, 5.2))

    metrics = ["median_us", "p95_us", "p99_us", "max_us"]
    labels = ["Median", "p95", "p99", "Max"]
    x = np.arange(len(metrics))
    width = 0.20

    max_ms = 0.0
    for i, (name, st, col) in enumerate(pairs):
        vals_ms = [float(st["latency_us"][k]) * 1e-3 for k in metrics]
        max_ms = max(max_ms, max(vals_ms))
        offs = x + (i - 1.5) * width
        bars = ax_lat.bar(offs, vals_ms, width=width * 0.92, color=col, label=name)
        for bar, v in zip(bars, vals_ms, strict=True):
            txt = f"{v:.2f}" if v < 10.0 else f"{v:.1f}"
            ax_lat.text(
                bar.get_x() + bar.get_width() / 2.0,
                v * 1.12,
                txt,
                ha="center",
                va="bottom",
                rotation=90,
                fontsize=7.8,
            )

    ax_lat.axhline(100.0, color="#dc2626", ls="--", lw=1.3, label="10 Hz budget (100 ms)")
    ax_lat.set_yscale("log")
    ax_lat.set_ylim(0.1, max(1600.0, max_ms * 5.0))
    ax_lat.set_xticks(x)
    ax_lat.set_xticklabels(labels)
    ax_lat.set_ylabel("Per-scan latency [ms] (log scale)")
    ax_lat.set_title("Decode + Filter + Pack Latency")
    ax_lat.grid(True, axis="y", which="both", alpha=0.25)
    ax_lat.legend(loc="upper left", fontsize=8.0, framealpha=0.92)

    # Right panel: CPU% and Peak RSS (MB) normalized / grouped.
    names = [p[0] for p in pairs]
    cpu_pct = [
        100.0
        * (float(p[1]["cpu_user_s"]) + float(p[1]["cpu_sys_s"]))
        / max(float(p[1]["wall_s"]), 1e-6)
        for p in pairs
    ]
    rss_mb = [float(p[1]["peak_rss_kb"]) / 1024.0 for p in pairs]

    y = np.arange(len(names))
    bar_h = 0.36
    ax_res.barh(
        y - bar_h / 2.0, cpu_pct, height=bar_h, color="#2563eb", label="Single-core CPU [%]"
    )
    ax_res.barh(y + bar_h / 2.0, rss_mb, height=bar_h, color="#64748b", label="Peak RSS [MB]")
    for yi, (c_val, r_val) in enumerate(zip(cpu_pct, rss_mb, strict=True)):
        ax_res.text(c_val + 1.5, yi - bar_h / 2.0, f"{c_val:.1f}%", va="center", fontsize=8.2)
        ax_res.text(r_val + 1.5, yi + bar_h / 2.0, f"{r_val:.1f} MB", va="center", fontsize=8.2)

    ax_res.set_yticks(y)
    ax_res.set_yticklabels(names)
    ax_res.invert_yaxis()
    ax_res.set_xlim(0.0, max(max(cpu_pct), max(rss_mb)) * 1.25)
    ax_res.set_xlabel("CPU % / Peak RSS [MB]")
    ax_res.set_title("Resource Footprint at 1.0x Playback")
    ax_res.grid(True, axis="x", alpha=0.25)
    ax_res.legend(loc="upper right", fontsize=8.5, framealpha=0.92)

    fig.suptitle("ROS 2 Jazzy Livox Preprocessing: C++17 Lifecycle vs Python rclpy", fontsize=12.5)
    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=140)
    plt.close(fig)
    log.info("Saved %s", out_path)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mid360-dir", type=Path, required=True)
    parser.add_argument("--avia-dir", type=Path, required=True)
    parser.add_argument(
        "--out",
        type=Path,
        default=Path("outputs/benchmarks/cpp_vs_python_livox_preprocess.png"),
    )
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    plot_cpp_vs_python(args.mid360_dir, args.avia_dir, args.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
