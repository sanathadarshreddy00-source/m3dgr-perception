# FAST-LIO2 LiDAR-inertial evaluation (Mid-360 and Avia)

**Date:** 2026-12-06 · **Code:** `b90e3e4` + `feat/fast-lio2` ·
**Stage:** Goal 1, LiDAR-inertial odometry (`D-007`, `D-019`, `D-020`)

## Question

How much does tightly coupling each Livox LiDAR with its built-in 200 Hz IMU
(via FAST-LIO2's iterated extended Kalman filter) improve local smoothness,
path length, and trajectory accuracy on `Outdoor01` compared to LiDAR-only
KISS-ICP — especially given `/livox/avia/imu`'s irregular rate (up to `108 ms`
gaps) and `/livox/mid360/imu`'s `g`-scaled acceleration output?

## Setup

- **External solver:** `Ericsii/FAST_LIO_ROS2` (commit `2fffc57`, GPL-2.0) built
  externally inside `/opt/fast_lio_ws` in the `m3dgr/ros:jazzy` Docker container
  (`docker/ros.Dockerfile`, `D-003` / `D-007`).
- **Configs:**
  - Mid-360: `configs/fast_lio2/mid360.yaml` (`blind: 1.0 m`,
    `extrinsic_T: [-0.011, -0.02329, 0.04412]`, `extrinsic_est_en: false`)
  - Avia: `configs/fast_lio2/avia.yaml` (`blind: 1.0 m`,
    `extrinsic_T: [0.04165, 0.02326, -0.0284]`, `extrinsic_est_en: false`,
    subscribes to `/livox/avia/lidar_v2`)
- **Runner & bridge:** `bash scripts/run_fast_lio2.sh <mid360|avia> 1.0` plays
  `data/interim/Outdoor01_ros2` at `1.0x` (`--clock 200`) and records
  `/Odometry` (`camera_init -> <sensor>_imu`) via `scripts/ros2_fast_lio2_bridge.py`.
  - **Mid-360 run:** `outputs/fast_lio2/mid360_20261206T122307Z_b90e3e4`
    (`4 113` poses written out of `4 116` scans, `0` dropped, `411.20 s`)
  - **Avia run:** `outputs/fast_lio2/avia_20261206T124609Z_b90e3e4`
    (`4 115 / 4 115` scans relayed via `raw=True` CDR, `4 111` poses written,
    `0` dropped, `411.00 s`)
- **Evaluation (`D-019`):** `uv run m3dgr-evaluate` with
  `configs/evaluation/fast_lio2_mid360.yaml` (`fast_lio2_mid360_20261206T123624Z_b90e3e4`)
  and `configs/evaluation/fast_lio2_avia.yaml` (`fast_lio2_avia_20261206T125408Z_b90e3e4`),
  rigid `SE(3)` Umeyama alignment (`with_scale: false`), `lever_arm_body_m: [0, 0, 0]`.

## Engineering note: zero-copy CDR relay for Avia (`livox_ros_driver` -> `livox_ros_driver2`)

An initial Avia run (`avia_20261206T123602Z_b90e3e4`, not used) unpacked and
reconstructed `24 000` Python `CustomPoint` objects per scan, which took
`~63 ms` for object construction alone (`~190 ms` total) and dropped `~48%` of
scans (`2 141 / 4 115`) at `1.0x` playback. Verified that
`livox_ros_driver/msg/CustomMsg` and `livox_ros_driver2/msg/CustomMsg` have
bit-identical CDR wire layout, and switched `_on_avia_v1` to `raw=True` CDR
byte forwarding: all **`4 115 / 4 115`** Avia scans relayed cleanly at `1.0x`.

## Results [measured]

### Whole-sequence comparison (`SE(3)`, `lever_arm_body_m = [0, 0, 0]`)

| Method | Poses | Path len (5 Hz) | End-to-start | ATE RMS (med / max) | RPE 10 m RMS | RPE 50 m RMS |
|---|---:|---:|---:|---|---:|---:|
| **Reference (`Outdoor01.txt`)** | 2 058 | 345.85 m | 1.32 m | — | — | — |
| **Wheel `/odom`** | 8 231 | 345.82 m | 199.39 m | 53.33 m (28.85 / 110.85 m) | 8.62 m | 34.31 m |
| **KISS-ICP Mid-360** | 4 116 | 386.7 m (370.2 m) | 1.35 m | **0.168 m** (0.155 / 0.370 m) | 0.115 m | **0.248 m** |
| **FAST-LIO2 Mid-360** | 4 113 | **347.34 m (345.83 m)** | **1.34 m** | 0.218 m (0.215 / 0.397 m) | **0.108 m** | 0.250 m |
| **KISS-ICP Avia** | 4 115 | 401.4 m (378.2 m) | 1.70 m | 0.238 m (0.234 / 0.457 m) | 0.139 m | 0.313 m |
| **FAST-LIO2 Avia** | 4 111 | **347.41 m (345.65 m)** | 1.69 m | 0.248 m (0.250 / **0.318 m**) | **0.115 m** | **0.269 m** |

### Segment ATE RMS and RPE breakdown (FAST-LIO2)

| Metric | FAST-LIO2 Mid-360 (n = 2 056) | FAST-LIO2 Avia (n = 2 055) |
|---|---|---|
| **Stationary ATE** | 0.251 m (med 0.281, max 0.319 m) | 0.254 m (med 0.259, max 0.293 m) |
| **Straight ATE** | 0.207 m (med 0.209, max 0.397 m) | 0.249 m (med 0.250, max 0.318 m) |
| **Turning ATE** | 0.229 m (med 0.220, max 0.396 m) | 0.246 m (med 0.247, max 0.315 m) |
| **RPE 10 m** (mean / med / RMS / max) | 0.085 / 0.066 / **0.108** / 0.378 m | 0.084 / 0.059 / **0.115** / 0.423 m |
| **RPE 50 m** (mean / med / RMS / max) | 0.224 / 0.195 / **0.250** / 0.477 m | 0.233 / 0.213 / **0.269** / 0.537 m |
| **Vertical loop closure (`end - start Δz`)** | +0.036 m | -0.044 m |

## Observations

1. **Adding the IMU eliminates high-frequency scan-to-scan pose jitter.**
   KISS-ICP added 24–32 m of excess micro-jitter path length over 5 Hz (`370.2`
   and `378.2 m` vs reference `345.85 m`). FAST-LIO2 matches reference path
   length to **2 cm** (`345.83 m`, Mid-360) and **20 cm** (`345.65 m`, Avia),
   improves `RPE 10 m` on both sensors (`0.115 -> 0.108 m` Mid-360;
   `0.139 -> 0.115 m` Avia), and reduces Avia's `RPE 50 m` (`0.313 -> 0.269 m`)
   and max ATE (`0.457 -> 0.318 m`).
2. **Why `lever_arm = 0` ATE RMS is slightly higher than KISS-ICP (`0.218 / 0.248 m` vs `0.168 / 0.238 m`):**
   FAST-LIO2 estimates poses at the **IMU frame** (`mid360_imu` / `avia_imu`)
   rather than the LiDAR origin (`+4.2 cm` further forward for `avia_imu`), which
   moves its origin further from the rear RTK antenna (`D-019`). As a diagnostic
   side check only, shifting FAST-LIO2 by the `D-019` empirical horizontal
   antenna offset reduces ATE RMS to **`0.127 m` (Mid-360)** and **`0.100 m` (Avia)**
   (vs `0.129 m` and `0.130 m` for lever-adjusted KISS-ICP). Per `D-019`, primary
   reported metrics keep `lever_arm_body_m = [0, 0, 0]`.
3. **Both IMUs run stably despite quirks:** `/livox/mid360/imu` reports linear
   acceleration in `g` (`|a| = 0.998`) which `IMU_Processing.hpp` rescales to
   `9.81 m/s²` during static initialisation, and `/livox/avia/imu` shows zero
   divergences or log warnings despite `up to 108 ms` gaps (`docs/data.md`).

## Plots generated (local `outputs/evaluation/`)

- `comparison_kiss_icp_vs_fast_lio2.png` — 4-way ATE over time and metric summary bars
- `fast_lio2_mid360_20261206T123624Z_b90e3e4/plots/{trajectory_xy,ate_over_time,error_breakdown}.png`
- `fast_lio2_avia_20261206T125408Z_b90e3e4/plots/{trajectory_xy,ate_over_time,error_breakdown}.png`
