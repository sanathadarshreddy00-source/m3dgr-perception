"""Measure every scan of one Livox LiDAR topic, to choose KISS-ICP parameters.

Reports, over the whole sequence:

- points per scan and the share of ``(0, 0, 0)`` placeholder points,
- scan timing: header-stamp intervals, whether stamps always increase, and how
  long each sweep lasts (largest ``offset_time``),
- the range distribution of real points, to choose ``min_range`` and
  ``max_range``,
- near points fixed relative to the sensor: points within ``--near`` metres
  are binned into ``--cell`` cubes in the sensor frame, and cells filled in at
  least half of all scans are reported. While the robot moves, such cells hold
  either the robot itself or flat ground near it, which also stays fixed
  relative to the sensor; the report does not tell the two apart,
- decoding time per scan.

Usage:
    uv run python scripts/measure_lidar_scans.py data/raw/Outdoor01.bag \
        /livox/mid360/lidar mid360 outputs/lidar_stats/mid360.json
"""

from __future__ import annotations

import argparse
import json
import logging
import time
from collections import Counter
from pathlib import Path
from typing import Any

import numpy as np

from m3dgr.io.livox import read_livox_scans

log = logging.getLogger(__name__)

RANGE_PERCENTILES = [0.0, 0.1, 1.0, 5.0, 50.0, 95.0, 99.0, 99.9, 100.0]
RANGE_THRESHOLDS_M = [0.3, 0.5, 1.0, 2.0, 50.0, 70.0, 100.0, 200.0]


def summary(values: np.ndarray) -> dict[str, float]:
    return {
        "min": float(values.min()),
        "median": float(np.median(values)),
        "max": float(values.max()),
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("bag", type=Path)
    parser.add_argument("topic")
    parser.add_argument("frame")
    parser.add_argument("out", type=Path)
    parser.add_argument("--near", type=float, default=2.0, help="near-point radius, m")
    parser.add_argument("--cell", type=float, default=0.05, help="near-point cell size, m")
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")

    stamps: list[int] = []
    n_points: list[int] = []
    n_zero: list[int] = []
    sweep_ns: list[int] = []
    decode_s: list[float] = []
    ranges: list[np.ndarray] = []
    near_cells: Counter[tuple[int, int, int]] = Counter()

    t_prev = time.perf_counter()
    for i, (scan, zeros) in enumerate(read_livox_scans(args.bag, args.topic, args.frame)):
        t_now = time.perf_counter()
        decode_s.append(t_now - t_prev)
        stamps.append(scan.stamp_ns)
        n_points.append(len(scan.points) + zeros)
        n_zero.append(zeros)
        if len(scan.points):
            sweep_ns.append(int(scan.point_time_ns.max() - scan.stamp_ns))
            r = np.linalg.norm(scan.points, axis=1)
            ranges.append(r.astype(np.float32))  # halves memory; ample for statistics
            near = scan.points[r < args.near]
            # Each cell is counted once per scan.
            near_cells.update({tuple(c) for c in np.floor(near / args.cell).astype(int).tolist()})
        if i % 500 == 0:
            log.info("scan %d", i)
        t_prev = time.perf_counter()

    n_scans = len(stamps)
    all_r = np.concatenate(ranges)
    dt_ms = np.diff(np.array(stamps, dtype=np.int64)) / 1e6
    zero_share = np.array(n_zero) / np.array(n_points)
    fixed = sorted(
        ((cell, count) for cell, count in near_cells.items() if count >= n_scans / 2),
        key=lambda item: -item[1],
    )
    fixed_centres = np.array([[(c + 0.5) * args.cell for c in cell] for cell, _ in fixed])
    report: dict[str, Any] = {
        "topic": args.topic,
        "n_scans": n_scans,
        "points_per_scan_including_zero": summary(np.array(n_points)),
        "zero_points_total_share": float(sum(n_zero) / sum(n_points)),
        "zero_points_share_per_scan": summary(zero_share),
        "scans_without_real_points": int(
            sum(1 for n, z in zip(n_points, n_zero, strict=True) if n == z)
        ),
        "stamp_interval_ms": summary(dt_ms),
        "stamps_not_increasing": int((dt_ms <= 0).sum()),
        "sweep_duration_ms": summary(np.array(sweep_ns) / 1e6),
        "real_points_total": len(all_r),
        "range_percentiles_m": {
            str(p): float(v)
            for p, v in zip(RANGE_PERCENTILES, np.percentile(all_r, RANGE_PERCENTILES), strict=True)
        },
        "range_share_below_m": {str(t): float((all_r < t).mean()) for t in RANGE_THRESHOLDS_M},
        "near_fixed_cells": {
            "near_radius_m": args.near,
            "cell_m": args.cell,
            "rule": "cell holds a point in at least half of all scans",
            "count": len(fixed),
            "max_range_of_cell_centres_m": (
                float(np.linalg.norm(fixed_centres, axis=1).max()) if fixed else None
            ),
            "top": [
                {
                    "centre_m": [round(float(v), 3) for v in (np.array(cell) + 0.5) * args.cell],
                    "share_of_scans": round(count / n_scans, 3),
                }
                for cell, count in fixed[:20]
            ],
        },
        "decode_ms_per_scan": {
            "mean": 1e3 * float(np.mean(decode_s)),
            "p95": 1e3 * float(np.percentile(decode_s, 95)),
        },
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2))
    log.info("wrote %s", args.out)


if __name__ == "__main__":
    main()
