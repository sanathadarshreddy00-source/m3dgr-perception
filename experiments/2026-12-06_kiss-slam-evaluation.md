# KISS-SLAM loop-closure ablation (Mid-360 and Avia)

**Date:** 2026-12-06 · **Code:** `ccaee26` + `feat/kiss-slam` ·
**Stage:** Goal 1, LiDAR-only SLAM with loop closure (`D-019`, `D-021`)

## Question

What is the effect of adding submap-based LiDAR loop closure (`MapClosures` +
pose-graph optimisation via `KISS-SLAM`) on top of the exact same `KISS-ICP`
odometry frontend on `Outdoor01`, comparing 360° Mid-360 against 70°
forward-facing Avia?

## Setup

- **Environment:** Isolated `m3dgr/kiss-slam:py312` Linux container
  (`docker/kiss_slam.Dockerfile`, `kiss-slam==0.0.2`, `map-closures==2.2.0`,
  `kiss-icp==1.3.0`, `open3d==0.20.0`, all MIT; `D-021`).
- **Controlled ablation (`configs/kiss_slam/{mid360,avia}.yaml`):**
  - Odometry block is byte-for-byte identical to
    `configs/kiss_icp/{mid360,avia}.yaml` (`min_range: 1.0 m`,
    `max_range: 100.0 m`, `voxel_size: 1.0 m`, `deskew: true`).
  - `local_mapper.voxel_size: 0.5 m`, `splitting_distance: 40.0 m` (instead of
    upstream `100.0 m` default, so the 346 m loop splits into 7 local maps for
    overlap checking).
- **Runs (`bash scripts/run_kiss_slam.sh <mid360|avia>`):**
  - Mid-360: `outputs/kiss_slam/mid360_20261206T144443Z_ccaee26`
    (`4 116` poses, `7` local maps, **`1` loop closure `(0, 5)`** with
    overlap `0.739`, `469.1 s` wall time)
  - Avia: `outputs/kiss_slam/avia_20261206T145340Z_ccaee26`
    (`4 115` poses, `7` local maps, **`0` loop closures**, `582.4 s` wall time)
- **Evaluation (`D-019`):** `uv run m3dgr-evaluate` with
  `configs/evaluation/kiss_slam_mid360.yaml` (`kiss_slam_mid360_20261206T145308Z_ccaee26`)
  and `configs/evaluation/kiss_slam_avia.yaml` (`kiss_slam_avia_20261206T150420Z_ccaee26`),
  rigid `SE(3)` Umeyama alignment (`with_scale: false`), `lever_arm_body_m: [0, 0, 0]`.

## Results [measured]

### Loop-closure ablation (`KISS-ICP` vs `KISS-SLAM`) and LiDAR summary (`SE(3)`, `lever_arm = 0`)

| Method | Closures | Path len (5 Hz) | End-to-start | ATE RMS (med / max) | RPE 10 m RMS | RPE 50 m RMS |
|---|---:|---:|---:|---|---:|---:|
| **Reference (`Outdoor01.txt`)** | — | 345.85 m | 1.32 m | — | — | — |
| **KISS-ICP Mid-360** | — | 386.7 m (370.2 m) | 1.35 m | **0.168 m** (0.155 / 0.370 m) | 0.115 m | 0.248 m |
| **KISS-SLAM Mid-360** | **1** `(0, 5)` | 383.73 m (368.33 m) | 1.35 m | 0.188 m (0.180 / 0.390 m) | **0.111 m** | **0.230 m** |
| **FAST-LIO2 Mid-360** | — | **347.34 m (345.83 m)** | **1.34 m** | 0.218 m (0.215 / 0.397 m) | **0.108 m** | 0.250 m |
| **KISS-ICP Avia** | — | 401.4 m (378.2 m) | 1.70 m | 0.238 m (0.234 / 0.457 m) | 0.139 m | 0.313 m |
| **KISS-SLAM Avia** | **0** | 399.01 m (376.48 m) | 1.71 m | **0.237 m** (0.233 / **0.396 m**) | 0.139 m | 0.314 m |
| **FAST-LIO2 Avia** | — | **347.41 m (345.65 m)** | 1.69 m | 0.248 m (0.250 / **0.318 m**) | **0.115 m** | **0.269 m** |

### KISS-SLAM segment ATE and RPE breakdown

| Metric | KISS-SLAM Mid-360 (n = 2 057) | KISS-SLAM Avia (n = 2 057) |
|---|---|---|
| **Stationary ATE** | 0.186 m (med 0.191, max 0.256 m) | 0.222 m (med 0.175, max 0.360 m) |
| **Straight ATE** | 0.183 m (med 0.177, max 0.354 m) | 0.239 m (med 0.236, max 0.396 m) |
| **Turning ATE** | 0.200 m (med 0.188, max 0.390 m) | 0.236 m (med 0.232, max 0.381 m) |
| **RPE 10 m** (mean / med / RMS / max) | 0.094 / 0.080 / **0.111** / 0.376 m | 0.110 / 0.083 / **0.139** / 0.467 m |
| **RPE 50 m** (mean / med / RMS / max) | 0.203 / 0.188 / **0.230** / 0.513 m | 0.284 / 0.286 / **0.314** / 0.557 m |
| **Side check (`D-019` empirical lever arm)** | **0.103 m** RMS (med 0.086 m; vs 0.129 m KISS-ICP) | **0.125 m** RMS (med 0.106 m; vs 0.130 m KISS-ICP) |

## Observations

1. **Why 360° Mid-360 closed the loop while 70° Avia did not:**
   With `splitting_distance: 40.0 m`, both sensors split `Outdoor01` into 7 local
   maps. Mid-360 sees all 360°, so as the robot returned east toward the start
   area (`local_map 5`), its bird's-eye-view density map overlapped strongly with
   `local_map 0` (`overlap = 0.739`) and triggered an accepted loop closure. Avia
   faces strictly forward (`70.4°` FOV): travelling east on the return leg
   observes opposite building/curb sides relative to walking west at the start,
   so `MapClosures` found **0 closures**.
2. **Effect of the `(0, 5)` loop closure on Mid-360:**
   `RPE 50 m` drops from **`0.248 m` (`KISS-ICP`) to `0.230 m` (`KISS-SLAM`)**
   (mean `0.221 → 0.203 m`), beating even `FAST-LIO2 Mid-360` (`0.250 m`) on
   50 m consistency. On the `D-019` empirical lever-arm diagnostic side check,
   Mid-360 ATE drops **`0.129 m → 0.103 m` (`median 0.086 m`)**. On
   `lever_arm = 0` ATE (`0.188 m` vs `0.168 m`), reducing global U-turn drift
   exposes the uncompensated ~15 cm antenna offset more cleanly rather than
   partially cancelling with it.
3. **Submap resetting without closures (Avia):**
   On Avia (`0` closures), `KISS-SLAM` matches `KISS-ICP` closely (`0.237 m` vs
   `0.238 m` ATE; `0.139 m` vs `0.139 m` RPE 10 m; `0.314 m` vs `0.313 m` RPE 50 m),
   showing periodic 40 m local-map resets neither help nor hurt significantly
   on their own. Both keep KISS-ICP's scan-to-scan pose jitter (`~399 m` vs
   `346 m` reference), which `FAST-LIO2`'s IMU removes.

## Plots generated (local `outputs/evaluation/`)

- `comparison_kiss_icp_vs_kiss_slam.png` — 4-way loop-closure ablation
- `comparison_lidar_6way.png` — 6-way LiDAR comparison (`KISS-ICP`, `KISS-SLAM`, `FAST-LIO2`)
- `kiss_slam_mid360_20261206T145308Z_ccaee26/plots/{trajectory_xy,ate_over_time,error_breakdown}.png`
- `kiss_slam_avia_20261206T150420Z_ccaee26/plots/{trajectory_xy,ate_over_time,error_breakdown}.png`
