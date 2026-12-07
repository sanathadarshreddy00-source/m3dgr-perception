# GLIM LiDAR-inertial factor-graph evaluation (Mid-360 and Avia)

**Date:** 2026-12-07 · **Code:** `aa6d48c` + `feat/glim` ·
**Stage:** Goal 1, LiDAR-inertial factor-graph SLAM (`D-019`, `D-020`, `D-022`)

## Question

How does tightly-coupled LiDAR-inertial factor-graph SLAM with global submap
loop closure (**GLIM**, CPU mode) perform on `Outdoor01` across 360° Mid-360
and 70° forward-facing Avia compared with recursive IESKF (`FAST-LIO2`) and
LiDAR-only `KISS-ICP` / `KISS-SLAM`?

## Setup

- **Environment:** Isolated ROS 2 Jazzy CPU Docker container
  (`docker/glim.Dockerfile`, `m3dgr/glim:jazzy`, Koide3 Ubuntu 24.04 PPA:
  `ros-jazzy-glim 1.2.2`, `ros-jazzy-glim-ros 1.2.2`, `libgtsam-points-dev 1.2.2`,
  `libgtsam-notbb-dev 4.3.0`; `D-022`).
- **Offline `PointCloud2` MCAP adapter (`scripts/prepare_glim_bag.py`):**
  Unpacks Livox `CustomMsg` CDR payloads via NumPy, strips `(0, 0, 0)`
  placeholder points, writes `sensor_msgs/msg/PointCloud2` (`x, y, z, intensity, time`
  with `time = offset_time * 1e-9` float32 s) plus verbatim `sensor_msgs/msg/Imu`
  into `outputs/glim/_cache/{mid360,avia}` so `glim_rosbag` runs offline and
  deterministically (`auto_quit:=true`).
- **Calibration and preprocessing (`configs/glim/{mid360,avia}/`):**
  - Verified IMU units (`data/interim/Outdoor01_ros2`): Mid-360
    `acc_scale: 9.80665` (`|a| = 0.998 g`), Avia `acc_scale: 1.0` (`|a| = 9.757 m/s²`).
  - `T_lidar_imu` (`p_lidar = T_lidar_imu * p_imu`, inverse of FAST-LIO2 `T_imu_lidar`):
    Mid-360 `[0.011, 0.02329, -0.04412, 0, 0, 0, 1]`, Avia
    `[-0.04165, -0.02326, 0.0284, 0, 0, 0, 1]`.
  - Range filter `[1.0, 100.0] m` (`distance_near_thresh: 1.0` strips robot-body hits).
  - Headless container config (`libmemory_monitor.so` only; GUI extensions removed).
- **Upstream CPU defaults vs final uniform `DISPLACEMENT` configuration:**
  - *Initial baseline run* (upstream `config_sub_mapping_cpu.json` `"OVERLAP"` +
    1-level VGICP `0.2` sampling): Mid-360 (`070448Z`) formed huge `368–567`-frame
    submaps with `< 0.1` inter-submap overlap, `0` long-range loops (`|a-b| >= 10`),
    and `+7.75 m` raw Z-drift (`ATE RMS = 1.8883 m`, `XY = 0.2990 m`, `Z = 1.8645 m`);
    Avia (`070502Z`) achieved `ATE RMS = 0.3670 m` (`RPE 50 m = 0.4114 m`) with
    `13` small-overlap warnings.
  - *Final uniform configuration* applied identically to both sensors:
    `sub_mapping.keyframe_update_strategy: "DISPLACEMENT"` (`0.5 m` / `0.5 rad`)
    and `global_mapping` (`randomsampling_rate: 0.5`, `submap_voxelmap_levels: 2`,
    `submap_voxel_resolution_max: 0.5`).
    - Mid-360 final (`mid360_20261207T073313Z_aa6d48c`): `4 085` poses (after
      `3.0 s` LOOSE init), `45` submaps, `224` VGICP factors, **`72` long-range
      loops** (`|a-b| >= 10`, connecting return to start `[0..4]` vs `[38..42]`),
      `0` warnings.
    - Avia final (`avia_20261207T073640Z_aa6d48c`): `4 083` poses, `45` submaps,
      `247` VGICP factors, **`48` long-range loops** (`|a-b| >= 10`, mid-loop
      re-visit `[11..12]` vs `[29..34]`), `0` warnings.
- **Evaluation (`D-019`):** `uv run m3dgr-evaluate` with
  `configs/evaluation/glim_mid360.yaml` (`glim_mid360_20261207T073608Z_aa6d48c`)
  and `configs/evaluation/glim_avia.yaml` (`glim_avia_20261207T073937Z_aa6d48c`),
  rigid `SE(3)` Umeyama alignment (`with_scale: false`), `lever_arm_body_m: [0, 0, 0]`.

## Results [measured]

### Complete 8-way LiDAR suite on `Outdoor01` (`SE(3)`, `lever_arm = 0`)

| Method | Loops / Notes | Path len (5 Hz) | End-to-start | ATE RMS (med / max) | RPE 10 m RMS | RPE 50 m RMS |
|---|---|---:|---:|---|---:|---:|
| **Reference (`Outdoor01.txt`)** | RTK GNSS triplets | 345.85 m | 1.32 m | — | — | — |
| **Wheel `/odom`** | Dead reckoning | 345.82 m | 199.39 m | 53.33 m (28.85 / 110.85 m) | 8.62 m | 34.31 m |
| **KISS-ICP Mid-360** | LiDAR ICP odometry | 386.7 m (370.2 m) | 1.35 m | **0.1681 m** (0.1555 / **0.3696 m**) | 0.1147 m | 0.2480 m |
| **KISS-SLAM Mid-360** | 1 MapClosure `(0, 5)` | 383.73 m (368.33 m) | 1.35 m | 0.1882 m (0.1805 / 0.3898 m) | 0.1108 m | **0.2305 m** |
| **FAST-LIO2 Mid-360** | IESKF (`mid360_imu`) | **347.34 m (345.83 m)** | **1.34 m** | 0.2176 m (0.2147 / 0.3966 m) | **0.1080 m** | 0.2502 m |
| **GLIM Mid-360** *(final)* | 72 factor loops (`DISPLACEMENT`) | 346.29 m (345.51 m) | 1.42 m | 0.4591 m (0.3797 / 0.9976 m) | 0.2068 m | 0.6635 m |
| **KISS-ICP Avia** | LiDAR ICP odometry | 401.4 m (378.2 m) | 1.70 m | 0.2382 m (0.2342 / 0.4571 m) | 0.1394 m | 0.3130 m |
| **KISS-SLAM Avia** | 0 MapClosures | 399.01 m (376.48 m) | 1.71 m | **0.2371 m** (0.2330 / 0.3957 m) | 0.1389 m | 0.3144 m |
| **FAST-LIO2 Avia** | IESKF (`avia_imu`) | **347.41 m (345.65 m)** | 1.69 m | 0.2484 m (0.2496 / **0.3182 m**) | **0.1151 m** | **0.2693 m** |
| **GLIM Avia** *(final)* | 48 factor loops (`DISPLACEMENT`) | 343.93 m (343.41 m) | **1.64 m** | 0.2544 m (0.2617 / 0.4002 m) | 0.1474 m | 0.3395 m |

*(Upstream-default `OVERLAP` CPU GLIM baseline prior to `DISPLACEMENT` update: Mid-360 `1.8883 m` ATE / `2.0255 m` RPE 50 m; Avia `0.3670 m` ATE / `0.4114 m` RPE 50 m.)*

### GLIM final segment, component (XY vs Z), and odometry-vs-global breakdown

| Metric | GLIM Mid-360 (`n = 2 042`) | GLIM Avia (`n = 2 041`) |
|---|---:|---:|
| **Global ATE (3D RMS / XY RMS / Z RMS)** | 0.4591 / 0.2561 / **0.3810 m** | 0.2544 / 0.2288 / **0.1112 m** |
| **Fixed-lag `odom_lidar` ATE (3D / XY / Z RMS)** | 0.4594 / 0.2587 / 0.3796 m | 0.4940 / 0.2281 / **0.4382 m** |
| **Stationary ATE** | 0.6264 m (med 0.6416, max 0.6742 m) | 0.2825 m (med 0.2817, max 0.3115 m) |
| **Straight ATE** | 0.4291 m (med 0.3492, max 0.9976 m) | 0.2534 m (med 0.2608, max 0.3947 m) |
| **Turning ATE** | 0.4729 m (med 0.3647, max 0.9916 m) | 0.2491 m (med 0.2535, max 0.4002 m) |
| **RPE 10 m** (mean / med / RMS / max) | 0.1820 / 0.1700 / 0.2068 / 0.5137 m | 0.1109 / 0.0827 / 0.1474 / 0.5252 m |
| **RPE 50 m** (mean / med / RMS / max) | 0.5806 / 0.5019 / 0.6635 / 1.3800 m | 0.3094 / 0.3197 / 0.3395 / 0.5887 m |
| **Vertical loop closure (`end - start Δz`)** | **+0.014 m** (raw `odom`: `-1.482 m`) | **-0.390 m** (raw `odom`: `+1.728 m`) |
| **Side check (`D-019` empirical lever arm)** | — | **0.1397 m** RMS (`med 0.1075 m`) |

## Observations

1. **Why upstream `OVERLAP` keyframing failed on Mid-360 (`1.888 -> 0.459 m` after `DISPLACEMENT`):**
   Mid-360's 360° sparse scan pattern saw high sequential overlap with upstream defaults, creating single submaps spanning `368–567` frames (`~40 m`) with `< 0.1` inter-submap overlap warnings and zero return-to-start loop edges. Switching uniformly to `DISPLACEMENT` (`0.5 m` / `0.5 rad`) + 2-level VGICP (`0.5` sampling) produced `45` compact submaps on both sensors, eliminated all overlap warnings, formed `72` long-range loop edges on Mid-360 (`Δz = +0.014 m`, `ATE 1.888 -> 0.459 m`), and halved Avia ATE (`0.494 m` fixed-lag `odom` and `0.367 m` initial global -> `0.254 m`).
2. **Global factor graph value is clearest on Avia (`0.494 -> 0.254 m`):**
   Avia's narrow 70.4° forward FOV + irregular IMU (`up to 108 ms` gaps) drifted to `0.494 m` ATE (`0.438 m` Z-RMS) in GLIM's fixed-lag `odom_lidar`, then global factor-graph optimization pulled Z-RMS down 4× (`0.438 -> 0.111 m`) to **`0.254 m` overall ATE** (and **`0.140 m` RMS / `0.108 m` median** under the `D-019` empirical lever-arm check, essentially tied with FAST-LIO2 Avia at `0.248 m` primary / `0.100 m` lever-adjusted).
3. **Why GLIM Mid-360 retains `0.381 m` Z-RMS while `FAST-LIO2` Mid-360 achieves `0.218 m`:**
   Even fixed-lag `odom_lidar` on Mid-360 shows `0.380 m` Z-RMS (`0.259 m` XY), peaking around `t = 210–225 s` at the western turnaround, while return-leg submap loop closure nails end-to-start vertical closure (`+0.014 m`). With `28°` pitch and ~6.5k effective points/scan after `1.0 m` body filtering and `10k`-target random grid downsampling, GLIM CPU VGICP has sparser vertical constraints in open outdoor terrain than FAST-LIO2's dense point-to-plane ikd-Tree IEKF.
4. **LiDAR suite complete takeaway:**
   Across all 8 LiDAR experiments (`KISS-ICP`, `KISS-SLAM`, `FAST-LIO2`, `GLIM`), **Mid-360 `FAST-LIO2`** gives the best local consistency (`RPE 10 m = 0.108 m`, `5 Hz` path within `2 cm` of reference), **Mid-360 `KISS-SLAM`** gives the best `50 m` trajectory consistency (`RPE 50 m = 0.2305 m`, `0.103 m` lever-adjusted ATE), and **Avia `FAST-LIO2` / `GLIM`** show tightly-coupled IMU + factor-graph optimization recovering `0.248–0.254 m` global ATE (`~0.10–0.14 m` after lever arm) despite an irregular 200 Hz IMU.

## Plots generated (local `outputs/evaluation/`)

- `comparison_glim_vs_fast_lio2.png` — 4-way LiDAR-inertial comparison (`FAST-LIO2` vs `GLIM`)
- `comparison_lidar_suite_8way.png` — complete 8-way LiDAR benchmark (`KISS-ICP`, `KISS-SLAM`, `FAST-LIO2`, `GLIM`)
- `glim_mid360_20261207T073608Z_aa6d48c/plots/{trajectory_xy,ate_over_time,error_breakdown}.png`
- `glim_avia_20261207T073937Z_aa6d48c/plots/{trajectory_xy,ate_over_time,error_breakdown}.png`
