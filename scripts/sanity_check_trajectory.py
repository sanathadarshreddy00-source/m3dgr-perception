"""Compare an estimated trajectory with Outdoor01.txt, without aligning them.

Sanity checks, not metrics (ATE and RPE come with the evaluation stage). Both
quantities are unchanged by rotating either trajectory, so no alignment is
needed:

- **Path length**, against the reference's unique positions (about 5 Hz). The
  estimate is also measured at every 2nd pose (5 Hz), because sensor noise
  lengthens a path sampled more often.
- **Distance from the start point over time**: ``|p(t) - p(t0)|`` for both,
  with the reference interpolated linearly to the estimate's stamps.
- **Best-fit plane** through each path: how far the path leaves it, and the
  plane's tilt from the path's own z axis (the sensor's mounting tilt, for an
  estimate on flat ground).

Known limits: the reference is a GNSS antenna position and the estimate a
LiDAR position, a lever arm apart (unknown for the Mid-360, docs/data.md);
distances can differ by up to twice that lever arm when the robot turns. The
reference accuracy itself is unknown.

Usage:
    uv run python scripts/sanity_check_trajectory.py \
        outputs/kiss_icp/<run>/trajectory.tum mid360 data/raw/Outdoor01.txt \
        outputs/kiss_icp/<run>/sanity.json
"""

from __future__ import annotations

import argparse
import json
import logging
from pathlib import Path
from typing import Any

import numpy as np
from numpy.typing import NDArray

from m3dgr.io.tum import parse_stamp_ns, read_tum

log = logging.getLogger(__name__)


def read_reference(path: Path) -> tuple[NDArray[np.int64], NDArray[np.float64], dict[str, int]]:
    """Unique reference positions sorted by time, and what was dropped.

    docs/data.md: rows repeat exactly (timestamp included), and a few rows are
    out of order by up to 19 µs.
    """
    rows = [ln.split() for ln in path.read_text().splitlines() if ln.strip() and ln[0] != "#"]
    unique = sorted({tuple(r) for r in rows}, key=lambda r: parse_stamp_ns(r[0]))
    stamps = np.array([parse_stamp_ns(r[0]) for r in unique], dtype=np.int64)
    if (np.diff(stamps) <= 0).any():
        raise ValueError("reference has different rows with the same timestamp")
    xyz = np.array([[float(v) for v in r[1:4]] for r in unique])
    return stamps, xyz, {"rows": len(rows), "unique_rows": len(unique)}


def path_length(xyz: NDArray[np.float64]) -> float:
    return float(np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum())


def plane_fit(xyz: NDArray[np.float64]) -> dict[str, float | list[float]]:
    """Best-fit plane through a path, in the path's own frame.

    A path on flat ground lies in a plane whatever the sensor's tilt, so the
    spread out of the plane is comparable between trajectories, while a
    height read off a tilted z axis is not. ``tilt_deg`` is the angle between
    the plane's normal and the frame's z axis.
    """
    centred = xyz - xyz.mean(axis=0)
    _, _, vt = np.linalg.svd(centred, full_matrices=False)
    normal = vt[2] * np.sign(vt[2, 2])
    height = centred @ normal
    return {
        "normal": [float(v) for v in normal],
        "tilt_deg": float(np.degrees(np.arccos(abs(normal[2])))),
        "out_of_plane_min_m": float(height.min()),
        "out_of_plane_max_m": float(height.max()),
        "out_of_plane_std_m": float(height.std()),
        "extent_in_plane_m": [float(np.ptp(centred @ vt[0])), float(np.ptp(centred @ vt[1]))],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("trajectory", type=Path)
    parser.add_argument("body_frame")
    parser.add_argument("reference", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")

    est = read_tum(args.trajectory, "odom", args.body_frame)
    ref_t, ref_xyz, ref_counts = read_reference(args.reference)

    # Estimate poses inside the reference's time span.
    inside = (est.stamps_ns >= ref_t[0]) & (est.stamps_ns <= ref_t[-1])
    t = est.stamps_ns[inside]
    p_est = est.T_world_body[inside, :3, 3]
    # Interpolate on int64 offsets from a common origin: exact before the float cast.
    rel = (t - ref_t[0]).astype(np.float64)
    ref_rel = (ref_t - ref_t[0]).astype(np.float64)
    p_ref = np.column_stack([np.interp(rel, ref_rel, ref_xyz[:, i]) for i in range(3)])

    d_est = np.linalg.norm(p_est - p_est[0], axis=1)
    d_ref = np.linalg.norm(p_ref - p_ref[0], axis=1)
    diff = d_est - d_ref
    report: dict[str, Any] = {
        "trajectory": args.trajectory.as_posix(),
        "reference": {**ref_counts, "path_length_m": path_length(ref_xyz)},
        "estimate": {
            "poses": len(est),
            "poses_inside_reference_span": int(inside.sum()),
            "first_pose_after_reference_start_s": float((t[0] - ref_t[0]) / 1e9),
            "path_length_m": path_length(est.T_world_body[:, :3, 3]),
            "path_length_every_2nd_pose_m": path_length(est.T_world_body[::2, :3, 3]),
        },
        "distance_from_start": {
            "estimate_final_m": float(d_est[-1]),
            "reference_final_m": float(d_ref[-1]),
            "difference_rms_m": float(np.sqrt((diff**2).mean())),
            "difference_max_abs_m": float(np.abs(diff).max()),
            "difference_at_end_m": float(diff[-1]),
            "time_of_max_abs_s": float((t[np.argmax(np.abs(diff))] - t[0]) / 1e9),
        },
        "plane_fit": {
            "reference": plane_fit(ref_xyz),
            "estimate": plane_fit(est.T_world_body[:, :3, 3]),
        },
    }
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(report, indent=2) + "\n", newline="\n")
    log.info("wrote %s", args.out)


if __name__ == "__main__":
    main()
