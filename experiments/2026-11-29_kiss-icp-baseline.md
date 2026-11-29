# KISS-ICP baseline on both LiDARs

**Date:** 2026-11-29 · **Commit:** `aace908` (clean tree) · **Stage:** goal 1,
LiDAR-only odometry (D-007, D-015)

## Question

Does KISS-ICP, with its default parameters apart from the range limits,
produce a trajectory over the whole of Outdoor01 from each LiDAR? Are repeat
runs identical, and do the results pass checks against the reference that
need no alignment?

## Setup

- Input: `data/raw/Outdoor01.bag`, SHA-256 `62f0d0b3…c311de77` as recorded in
  `data/SHA256SUMS`. All scans, the robot's full 411 s.
- Configs: `configs/kiss_icp/mid360.yaml` and `configs/kiss_icp/avia.yaml`.
  Both use `min_range` 1.0 m and `max_range` 100 m (reasons in the config
  headers and docs/data.md). Everything else is KISS-ICP's default, written
  out: voxel 1.0 m, adaptive threshold, `max_num_threads` 0 (all 12 cores).
- kiss-icp 1.3.0, numpy 2.5.5, Python 3.12.12, Windows 11.
- Runs, each repeated once (outputs are in `outputs/kiss_icp/`, not in git):

  | LiDAR | Run 1 | Run 2 |
  |---|---|---|
  | Mid-360 | `mid360_20261129T103930Z_aace908` | `mid360_20261129T104547Z_aace908` |
  | Avia | `avia_20261129T105210Z_aace908` | `avia_20261129T105959Z_aace908` |

- Checks: `scripts/sanity_check_trajectory.py` on each run, against
  `data/raw/Outdoor01.txt`.

## Results [measured]

| | Mid-360 | Avia |
|---|---|---|
| Poses | 4 116 (every scan) | 4 115 (every scan) |
| Repeat runs: largest position difference | 1.3 × 10⁻¹³ m | 2.1 × 10⁻¹³ m |
| Distance from start, estimate − reference: RMS | 0.10 m | 0.33 m |
| … largest (at t from start) | 0.32 m (223 s) | 0.69 m (245 s) |
| … at the end | +0.03 m | +0.39 m |
| Final distance from start (reference: 1.32 m) | 1.35 m | 1.70 m |
| Path length (reference: 345.8 m at 5 Hz) | 386.7 m | 401.4 m |
| … every 2nd pose (5 Hz) | 370.2 m | 378.2 m |
| Best-fit plane: extent (reference: 143.1 × 46.6 m) | 143.5 × 46.9 m | 143.3 × 46.5 m |
| … spread out of the plane (reference: −0.25 to 0.29 m) | −0.36 to 0.42 m | −0.33 to 0.41 m |
| … tilt from the estimate's z axis | 27.5° | 4.0° |
| First 5 s, robot still: mean step between poses | 3.6 cm | 2.9 cm |
| … largest distance from the first pose | 8.2 cm | 6.5 cm |
| Real points per scan: input / after range filter / used by ICP | 7 260 / 6 498 / 657 | 9 901 / 9 341 / 981 |
| Registration per scan: mean / p95 / max | 9.3 / 17.0 / 32.6 ms | 16.1 / 32.6 / 80.1 ms |
| Decoding per scan: mean / p95 / max | 81.7 / 205 / 1 038 ms | 97.3 / 217 / 2 063 ms |
| Wall time (sequence: 411.5 s) | 375 s | 467 s |

The repeat-run row compares run 1 with run 2; every other row is from run 1.
Run 2's sanity figures differ from run 1's only after the 12th significant
digit.

## Observations

- **Repeat runs are identical to rounding, not to the bit.** The trajectory
  files differ in their last digits; positions differ by at most 2 × 10⁻¹³ m.
  [inferred] The likely cause is the multithreaded sums in KISS-ICP adding in a
  different order; this was not tested with `max_num_threads: 1`.
- **The z axes are tilted, the paths are flat.** Each estimate lies in a plane
  as flat as the reference's, so neither shows vertical drift beyond about
  0.4 m. The planes are tilted from the estimates' z axes because the world
  frame is the sensor frame at the first pose. The Mid-360's 27.5° agrees with
  the 28° tilt measured from its ground points (docs/data.md). The Avia's
  4.0° is new. [inferred] It is a mounting tilt, not drift: fitted on each
  third of the sequence separately, it is 3.8°, 3.9° and 3.2° (the last third
  is nearly straight, so its plane is the least well defined).
- **The paths are 7–9% longer than the reference**, even when sampled at 5 Hz.
  The jitter while standing still (about 3 cm per step) accounts for some of
  this; how much was not measured. The reference is at the GNSS antenna and is
  itself of unknown accuracy (docs/data.md), so which length is closer to the
  truth is open.
- **The Mid-360 is closer to the reference than the Avia** on distance from
  start (RMS 0.10 m against 0.33 m) and on the end point. Why was not
  investigated. [unconfirmed] The Avia's narrow field of view is a common
  explanation for weaker ICP.
- **End-to-end, the Avia does not keep up with real time here.** Registration
  alone runs 6–11× faster than real time, but decoding with rosbags takes most
  of each 100 ms period, and decoding plus registration averages 113 ms per
  Avia scan. This is the Python/rosbags path on Windows; the ROS 2 node in
  goal 3 is the setup where real time matters.
- **ICP uses about 10% of the points** after voxelisation at 1.0 m, coarse
  for the Mid-360's median range of 3.8 m. A candidate for the first tuning
  experiment; not changed here.

## Limits of these checks

- They are sanity checks, not accuracy metrics. ATE and RPE come with the
  evaluation stage.
- The estimate is at the LiDAR and the reference at the GNSS antenna. Their
  lever arm, unknown for the Mid-360, can change distances by up to twice its
  length during turns.
- KISS-ICP rescales each scan's point times to [0, 1] and deskews each scan as
  if it lasted a whole frame. Mid-360 sweeps are 77.8–101.9 ms (median
  99.9 ms); how many are short, and what that does to deskewing, was not
  measured (D-015).

## Verdict

Both LiDARs give a complete trajectory from a clean commit, reproducible to
10⁻¹³ m, with no sign of divergence or vertical drift. This is the baseline for
the evaluation stage and for tuning. The Avia's larger deviation, and the
path-length excess on both LiDARs, are to be revisited once ATE and RPE exist.
