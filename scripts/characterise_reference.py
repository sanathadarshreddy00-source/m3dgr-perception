"""Characterise the Outdoor01.txt GNSS reference trajectory and its bag topics.

Checks and measures:
1. Triplet structure of ``Outdoor01.txt`` (each GNSS fix is repeated 3 times,
   with a 1 Hz timestamp shift on copies 2 and 3 that causes raw backward steps).
2. Stationary noise floor over ``/odom``-verified stationary intervals.
3. Whole-sequence smoothness via linear-interpolation midpoint residuals and
   coordinate quantization step sizes.
4. Reported covariance and status distribution on ``/mavros/global_position/raw/fix``.

Usage:
    uv run python scripts/characterise_reference.py data/raw/Outdoor01.txt \
        data/raw/Outdoor01.bag outputs/inventory/reference_characterisation.json
"""

from __future__ import annotations

import argparse
import json
import logging
from collections import Counter
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray
from rosbags.highlevel import AnyReader

from m3dgr.io.tum import parse_stamp_ns

log = logging.getLogger(__name__)

TRIPLET_SIZE = 3
STATIONARY_LINEAR_SPEED_MPS = 0.005  # m/s
STATIONARY_ANGULAR_SPEED_RADPS = 0.005  # rad/s
MIN_STATIONARY_DURATION_S = 2.0  # s
NONZERO_STEP_EPS_M = 1e-7  # m; filter out floating-point equality noise
TUM_COLUMNS = 8


def load_reference_triplets(
    path: Path,
) -> tuple[NDArray[np.int64], NDArray[np.float64], dict[str, Any]]:
    """Load ``Outdoor01.txt`` as cleaned 5 Hz triplets (first row of each triplet).

    Args:
        path: Path to a TUM-layout trajectory file whose rows form exact
            position triplets.

    Returns:
        ``(stamps_ns, xyz_m, stats)`` with strictly increasing ``int64``
        timestamps in nanoseconds and ``(N, 3)`` ``float64`` positions in metres
        in the file's local frame.

    Raises:
        ValueError: If the file is empty, malformed, not divisible into exact
            position triplets, or has non-increasing triplet timestamps.
    """
    rows = [
        ln.split()
        for ln in path.read_text().splitlines()
        if ln.strip() and not ln.lstrip().startswith("#")
    ]
    if not rows:
        raise ValueError(f"{path}: no trajectory rows")
    for number, fields in enumerate(rows, start=1):
        if len(fields) != TUM_COLUMNS:
            raise ValueError(f"{path}: row {number} has {len(fields)} columns, expected 8")
    if len(rows) % TRIPLET_SIZE != 0:
        raise ValueError(
            f"{path}: row count {len(rows)} is not divisible by triplet size {TRIPLET_SIZE}"
        )

    t_raw = np.array([parse_stamp_ns(r[0]) for r in rows], dtype=np.int64)
    xyz_raw = np.array([[float(v) for v in r[1:4]] for r in rows], dtype=np.float64)

    xyz_triplets = xyz_raw.reshape(-1, TRIPLET_SIZE, 3)
    same_xyz = (xyz_triplets[:, 1:, :] == xyz_triplets[:, :1, :]).all(axis=(1, 2))
    if not bool(same_xyz.all()):
        bad_idx = int(np.flatnonzero(~same_xyz)[0])
        raise ValueError(f"{path}: triplet {bad_idx} does not share identical (x, y, z)")

    stamps_ns = t_raw[::TRIPLET_SIZE]
    xyz_m = xyz_raw[::TRIPLET_SIZE]
    dt_ns = np.diff(stamps_ns)
    if len(dt_ns) > 0 and not bool((dt_ns > 0).all()):
        raise ValueError(f"{path}: triplet first-row timestamps are not strictly increasing")

    raw_dt_ns = np.diff(t_raw)
    t_triplets = t_raw.reshape(-1, TRIPLET_SIZE)
    within_spread_ns = t_triplets.max(axis=1) - t_triplets.min(axis=1)
    shifted = within_spread_ns > 0
    within_shift_ms: dict[str, float] | None = None
    if bool(shifted.any()):
        shifted_ms = within_spread_ns[shifted].astype(np.float64) / 1e6
        within_shift_ms = {
            "min": float(shifted_ms.min()),
            "median": float(np.median(shifted_ms)),
            "max": float(shifted_ms.max()),
        }

    consec_identical = int((xyz_m[1:] == xyz_m[:-1]).all(axis=1).sum()) if len(xyz_m) > 1 else 0
    dt_s_vals = dt_ns.astype(np.float64) / 1e9 if len(dt_ns) > 0 else np.array([0.0])

    stats: dict[str, Any] = {
        "rows": len(rows),
        "triplets": len(stamps_ns),
        "raw_out_of_order_steps": int((raw_dt_ns < 0).sum()),
        "raw_min_dt_us": float(raw_dt_ns.min() / 1e3),
        "triplets_with_stamp_shift": int(shifted.sum()),
        "within_triplet_shift_ms": within_shift_ms,
        "consecutive_identical_triplets": consec_identical,
        "dt_s": {
            "min": float(dt_s_vals.min()),
            "median": float(np.median(dt_s_vals)),
            "max": float(dt_s_vals.max()),
        },
    }
    return stamps_ns, xyz_m, stats


def stationary_intervals(
    odom_t_ns: NDArray[np.int64],
    linear_speed_mps: NDArray[np.float64],
    angular_speed_radps: NDArray[np.float64],
    *,
    max_linear_mps: float = STATIONARY_LINEAR_SPEED_MPS,
    max_angular_radps: float = STATIONARY_ANGULAR_SPEED_RADPS,
    min_duration_s: float = MIN_STATIONARY_DURATION_S,
) -> list[tuple[int, int]]:
    """Find contiguous ``(start_ns, end_ns)`` intervals where wheel odometry is stationary.

    Args:
        odom_t_ns: Strictly or non-decreasing ``int64`` odometry timestamps in ns.
        linear_speed_mps: Planar linear speed magnitude in m/s.
        angular_speed_radps: Yaw-rate magnitude in rad/s.
        max_linear_mps: Threshold below which linear speed counts as still, in m/s.
        max_angular_radps: Threshold below which angular speed counts as still, in rad/s.
        min_duration_s: Minimum contiguous duration in seconds to keep.
    """
    if len(odom_t_ns) == 0:
        return []
    still = (linear_speed_mps < max_linear_mps) & (angular_speed_radps < max_angular_radps)
    padded = np.concatenate(([0], still.astype(np.int8), [0]))
    edges = np.diff(padded)
    starts = np.flatnonzero(edges == 1)
    ends = np.flatnonzero(edges == -1) - 1
    intervals: list[tuple[int, int]] = []
    for s, e in zip(starts, ends, strict=True):
        t0 = int(odom_t_ns[s])
        t1 = int(odom_t_ns[e])
        if (t1 - t0) / 1e9 >= min_duration_s:
            intervals.append((t0, t1))
    return intervals


def stationary_scatter(
    stamps_ns: NDArray[np.int64],
    xyz_m: NDArray[np.float64],
    intervals_ns: list[tuple[int, int]],
) -> list[dict[str, float | int]]:
    """Measure horizontal RMS and vertical std scatter inside stationary intervals.

    Times are reported relative to ``stamps_ns[0]`` in seconds; scatter is
    computed relative to each interval's sample mean position, in metres.
    """
    if len(stamps_ns) == 0:
        return []
    t_ref0 = int(stamps_ns[0])
    results: list[dict[str, float | int]] = []
    for t0_ns, t1_ns in intervals_ns:
        mask = (stamps_ns >= t0_ns) & (stamps_ns <= t1_ns)
        pts = xyz_m[mask]
        if len(pts) < 2:
            continue
        centred = pts - pts.mean(axis=0)
        horiz_r2 = centred[:, 0] ** 2 + centred[:, 1] ** 2
        results.append(
            {
                "start_rel_s": float((t0_ns - t_ref0) / 1e9),
                "end_rel_s": float((t1_ns - t_ref0) / 1e9),
                "duration_s": float((t1_ns - t0_ns) / 1e9),
                "n_fixes": len(pts),
                "horizontal_rms_m": float(np.sqrt(np.mean(horiz_r2))),
                "horizontal_max_radius_m": float(np.sqrt(horiz_r2.max())),
                "vertical_std_m": float(np.std(pts[:, 2])),
                "vertical_ptp_m": float(np.ptp(pts[:, 2])),
            }
        )
    return results


def smoothness_residuals(
    stamps_ns: NDArray[np.int64],
    xyz_m: NDArray[np.float64],
) -> dict[str, Any]:
    """Measure midpoint linear-interpolation residuals and minimum coordinate step sizes.

    Each interior fix ``i`` is compared against the linear interpolation of
    neighbours ``i - 1`` and ``i + 1`` at ``stamps_ns[i]`` (all in metres).

    Raises:
        ValueError: If fewer than 3 fixes are given.
    """
    if len(stamps_ns) < 3:
        raise ValueError(f"need at least 3 fixes for midpoint residuals, got {len(stamps_ns)}")
    t_rel_ns = stamps_ns - stamps_ns[0]
    frac = (t_rel_ns[1:-1] - t_rel_ns[:-2]).astype(np.float64) / (
        t_rel_ns[2:] - t_rel_ns[:-2]
    ).astype(np.float64)
    interp_mid = xyz_m[:-2] + frac[:, None] * (xyz_m[2:] - xyz_m[:-2])
    resid = xyz_m[1:-1] - interp_mid
    resid_h = np.linalg.norm(resid[:, :2], axis=1)
    resid_z = np.abs(resid[:, 2])

    def quantiles(vals: NDArray[np.float64]) -> dict[str, float]:
        return {
            "median": float(np.median(vals)),
            "p95": float(np.percentile(vals, 95)),
            "p99": float(np.percentile(vals, 99)),
            "max": float(vals.max()),
        }

    quant_step: dict[str, float | None] = {}
    for axis_name, col in (("x", 0), ("y", 1), ("z", 2)):
        diffs = np.abs(np.diff(xyz_m[:, col]))
        nonzero = diffs[diffs > NONZERO_STEP_EPS_M]
        quant_step[axis_name] = float(nonzero.min()) if len(nonzero) > 0 else None

    return {
        "horizontal_m": quantiles(resid_h),
        "vertical_m": quantiles(resid_z),
        "quantization_step_min_m": quant_step,
    }


def read_bag_signals(
    bag: Path,
    odom_topic: str,
    fix_topic: str,
) -> tuple[NDArray[np.int64], NDArray[np.float64], NDArray[np.float64], dict[str, Any]]:
    """Read wheel-odometry speeds and GNSS fix metadata from a ROS bag.

    Returns:
        ``(odom_t_ns, odom_v_mps, odom_w_radps, fix_summary)``.

    Raises:
        ValueError: If either topic is absent from ``bag``.
    """
    odom_t: list[int] = []
    odom_v: list[float] = []
    odom_w: list[float] = []
    fix_status: Counter[int] = Counter()
    fix_cov_type: Counter[int] = Counter()
    fix_cov_xx: Counter[str] = Counter()
    n_fix = 0

    with AnyReader([bag]) as reader:
        odom_conns = [c for c in reader.connections if c.topic == odom_topic]
        fix_conns = [c for c in reader.connections if c.topic == fix_topic]
        if not odom_conns:
            raise ValueError(f"topic {odom_topic!r} not in {bag}")
        if not fix_conns:
            raise ValueError(f"topic {fix_topic!r} not in {bag}")

        for conn, _, raw in reader.messages(connections=[*odom_conns, *fix_conns]):
            # Deserialised message types are generated dynamically from the bag schema.
            msg: Any = reader.deserialize(raw, conn.msgtype)
            if conn.topic == odom_topic:
                stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
                odom_t.append(stamp_ns)
                odom_v.append(float(np.hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y)))
                odom_w.append(float(abs(msg.twist.twist.angular.z)))
            else:
                n_fix += 1
                fix_status[int(msg.status.status)] += 1
                fix_cov_type[int(msg.position_covariance_type)] += 1
                fix_cov_xx[f"{float(msg.position_covariance[0]):.2f}"] += 1

    fix_summary: dict[str, Any] = {
        "n_messages": n_fix,
        "fix_status_counts": {str(k): v for k, v in sorted(fix_status.items())},
        "covariance_type_counts": {str(k): v for k, v in sorted(fix_cov_type.items())},
        "cov_xx_m2_counts": dict(sorted(fix_cov_xx.items(), key=lambda kv: float(kv[0]))),
    }
    return (
        np.array(odom_t, dtype=np.int64),
        np.array(odom_v, dtype=np.float64),
        np.array(odom_w, dtype=np.float64),
        fix_summary,
    )


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("traj", type=Path, help="Reference trajectory file (Outdoor01.txt)")
    parser.add_argument("bag", type=Path, help="ROS bag containing /odom and GNSS fix topics")
    parser.add_argument("out", type=Path, help="Output JSON report path")
    parser.add_argument("--odom-topic", default="/odom")
    parser.add_argument("--fix-topic", default="/mavros/global_position/raw/fix")
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")

    stamps_ns, xyz_m, triplet_stats = load_reference_triplets(args.traj)
    odom_t_ns, odom_v_mps, odom_w_radps, fix_summary = read_bag_signals(
        args.bag, args.odom_topic, args.fix_topic
    )

    intervals_ns = stationary_intervals(odom_t_ns, odom_v_mps, odom_w_radps)
    scatter = stationary_scatter(stamps_ns, xyz_m, intervals_ns)
    smoothness = smoothness_residuals(stamps_ns, xyz_m)

    consec_mask = (xyz_m[1:] == xyz_m[:-1]).all(axis=1) if len(xyz_m) > 1 else np.array([], bool)
    max_identical_speed_mps: float | None = None
    if bool(consec_mask.any()) and len(odom_t_ns) > 0:
        t0 = odom_t_ns[0]
        v_at_trip = np.interp(
            (stamps_ns[:-1] - t0).astype(np.float64),
            (odom_t_ns - t0).astype(np.float64),
            odom_v_mps,
        )
        max_identical_speed_mps = float(v_at_trip[consec_mask].max())

    report: dict[str, Any] = {
        "trajectory": args.traj.as_posix(),
        "bag": args.bag.as_posix(),
        "triplets": triplet_stats,
        "max_odom_speed_at_identical_triplets_mps": max_identical_speed_mps,
        "stationary_intervals": scatter,
        "smoothness": smoothness,
        "fix_topic_summary": fix_summary,
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2) + "\n", newline="\n")
    log.info("wrote %s", args.out)


if __name__ == "__main__":
    main()
