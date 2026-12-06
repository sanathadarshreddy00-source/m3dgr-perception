# Wheel odometry (`/odom`) baseline evaluation

**Date:** 2026-12-06 · **Code:** `1269aac` + `feat/odom-baseline` (working tree
uncommitted when run) · **Stage:** goal 1, onboard wheel-odometry baseline

## Question

How accurate is the robot's onboard wheel odometry (`/odom`) over `Outdoor01`
compared against the cleaned GNSS reference (`Outdoor01.txt`) and the two
LiDAR-only KISS-ICP baselines?

## Setup

- **Extraction:** `uv run m3dgr-extract-odom configs/odom/outdoor01.yaml` →
  `outputs/odom/outdoor01_20261206T095633Z_1269aac/trajectory.tum`
  - Source: `/odom` (`nav_msgs/Odometry`) in `data/raw/Outdoor01.bag`
    (SHA-256 `62f0d0b3...c311de77`)
  - `8 231` poses over `411.50 s` (steady 20.0 Hz, `odom_combined → base_footprint`)
- **Evaluation:** `uv run m3dgr-evaluate configs/evaluation/wheel_odom.yaml` →
  `outputs/evaluation/wheel_odom_20261206T095712Z_1269aac`
  - Reference: `data/raw/Outdoor01.txt` (SHA-256 `e66e7cbb...daac42aa`),
    `2 058` cleaned triplets; `2 057` matched (`1` dropped outside span)
  - Alignment: rigid `SE(3)` Umeyama (`with_scale: false`),
    `lever_arm_body_m: [0, 0, 0]`
  - Segments: `/odom` thresholds (`v < 0.05 m/s` stationary,
    `|ω_z| >= 0.10 rad/s` turning)
- **Plots (under `outputs/evaluation/`, not in git):**
  - `wheel_odom_20261206T095712Z_1269aac/plots/trajectory_xy.png`
  - `wheel_odom_20261206T095712Z_1269aac/plots/ate_over_time.png`
  - `wheel_odom_20261206T095712Z_1269aac/plots/error_breakdown.png`
  - `baseline_comparison_odom_vs_kiss_icp.png` (3-way log-scale comparison)

## Results [measured]

### Wheel odometry (`/odom`) standalone metrics

- **Path length:** **345.82 m** vs reference **345.85 m** (within 0.01%)
- **End distance from start:** **199.39 m** vs reference **1.32 m**
- **ATE (`SE(3)`, n = 2 057):** mean **43.59 m**, median **28.85 m**,
  RMS **53.33 m**, max **110.85 m**
  - `stationary` (`n = 164`, 8.0%): median 94.64 m, RMS **99.65 m**, max 110.85 m
  - `straight` (`n = 1 302`, 63.3%): median 25.83 m, RMS **47.63 m**, max 110.78 m
  - `turning` (`n = 591`, 28.7%): median 26.83 m, RMS **46.31 m**, max 110.80 m
- **RPE 10 m (`n = 1 893`):** mean 7.52 m, median 7.01 m, RMS **8.62 m**, max 14.62 m
- **RPE 50 m (`n = 1 674`):** mean 29.90 m, median 27.09 m, RMS **34.31 m**, max 66.80 m

### Comparison against KISS-ICP baselines ([2026-12-06 evaluation](2026-12-06_kiss-icp-evaluation.md))

| Method | Path length | End-to-start | ATE RMS (max) | RPE 10 m RMS | RPE 50 m RMS |
|---|---:|---:|---:|---:|---:|
| **Reference (`Outdoor01.txt`)** | 345.85 m | 1.32 m | — | — | — |
| **Wheel `/odom`** | 345.82 m | 199.39 m | **53.33 m** (110.85 m) | **8.62 m** | **34.31 m** |
| **KISS-ICP Avia** | 401.4 m (378.2 m @ 5 Hz) | 1.70 m | **0.238 m** (0.457 m) | **0.139 m** | **0.313 m** |
| **KISS-ICP Mid-360** | 386.7 m (370.2 m @ 5 Hz) | 1.35 m | **0.168 m** (0.370 m) | **0.115 m** | **0.248 m** |

## Observations

- **Distance integration is accurate, heading integration fails.** `/odom`
  recovers the 345.8 m path length almost identically to the GNSS reference
  (0.01% difference), showing forward speed/encoder distance is well calibrated.
  However, in the top-down plot (`trajectory_xy.png`), `/odom` severely
  under-rotates through turns—especially at the west-end 180° turn—bending
  partially south instead of returning east, leaving the loop open by 199.4 m.
- **Why RPE is also huge (8.62 m over 10 m) despite accurate forward speed:**
  our `SE(3)` RPE compares world-frame displacement vectors `(p_j - p_i)`. Once
  accumulated heading error turns `/odom` by 90°–180° relative to the world
  frame, even an accurate 10 m forward step points the wrong way in world
  coordinates, producing up to 14.6 m vector difference over 10 m (and 66.8 m
  over 50 m).
- **Baseline established:** LiDAR scan matching (KISS-ICP) cuts whole-run ATE
  RMS by more than **200×** (from 53.33 m down to 0.168–0.238 m) primarily by
  preventing unbounded yaw drift.
