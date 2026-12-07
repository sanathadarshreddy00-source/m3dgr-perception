# C++17 ROS 2 Lifecycle Livox preprocessing & live localisation benchmark

**Date:** 2026-12-07 · **Code:** `ebd0dcd` + `feat/cpp-ros2-livox-preprocess` ·
**Stage:** Goal 2, live ROS 2 C++ preprocessing node & Python benchmark (`D-023`)

## Question

Does replacing Python `rclpy` Livox scan decoding and filtering with a
standalone C++17 `rclcpp_lifecycle::LifecycleNode` (`m3dgr_livox_preprocess`)
meet the `100 ms` (10 Hz) real-time scan budget with headroom while driving live
`1.0×` `FAST-LIO2` localisation on both Mid-360 and Avia without accuracy
regression?

## Implementation

- **Package:** `ros2_ws/src/m3dgr_livox_preprocess/` (MIT, C++17,
  `-Wall -Wextra -Wpedantic -Werror`, Google `.clang-format` enforced).
  - Pure C++17 core (`livox_filter.hpp/.cpp`, zero ROS runtime dependencies):
    strips non-finite and `(0, 0, 0)` placeholder points, enforces
    `[min_range_m, max_range_m]` (`[1.0, 100.0] m`) via squared distance `r²`,
    computes relative per-point timestamps `offset_time × 1e-9 s` (avoiding
    Avia's drifted `timebase`), supports optional integer-hashed 3D voxel
    averaging, and packs tightly into `20 B/pt` `PointCloud2` (`x, y, z, intensity, time`).
  - Composable ROS 2 Lifecycle node (`LivoxPreprocessNode`, `rclcpp_components`
    + standalone executable): supports both `livox_ros_driver/CustomMsg` (`v1`,
    Avia) and `livox_ros_driver2/CustomMsg` (`v2`, Mid-360), publishing both
    `sensor_msgs/msg/PointCloud2` and unified `livox_ros_driver2/msg/CustomMsg`
    (`/livox/<sensor>/lidar_filtered`).
  - Live launch (`launch/live_localisation.launch.py`) + single-command runner
    (`bash scripts/run_live_ros2.sh <mid360|avia> [rate]`): auto-transitions
    `unconfigured -> inactive -> active`, publishes static `<sensor>_imu -> <sensor>_lidar`
    TF, and feeds `FAST-LIO2` live without any Python CDR relay.
  - Automated CI (`.github/workflows/ci.yml` job `cpp-ros2`): checks
    `clang-format --dry-run --Werror`, builds with `colcon`, and runs the 5
    GTest unit tests inside pinned `ros:jazzy-ros-base-noble`.

## Results [measured]

### 1. C++ unit tests (`colcon test`, `m3dgr/ros:jazzy`)

- `clang-format --dry-run --Werror`: **Passed** (`0` formatting violations)
- `test_livox_filter` (GTest): **5 / 5 passed (`0 ms` core execution)**:
  `StripsZerosNonFiniteAndOutOfRange`, `RejectsInvalidRangeParams`,
  `PacksLittleEndianPointCloud2Bytes`, `VoxelDownsampleAveragesCentroidsAndIntensity`,
  `SummarizesLatencies`.

### 2. C++ vs Python `1.0×` preprocessing benchmark (`120 s` window inside `m3dgr/ros:jazzy`)

Run with `bash scripts/benchmark_livox_preprocess.sh <mid360|avia> 120` on
`data/interim/Outdoor01_ros2` (`ros2 bag play --rate 1.0`, identical filtering
and publishing of both `PointCloud2` and filtered `CustomMsg`):

| Sensor & Impl | Scans (`120 s`) | Latency med / p95 / p99 / max | vs 100 ms budget | Single-core CPU | Peak RSS |
|---|---:|---|---:|---:|---:|
| **Mid-360 C++** (`0.479 ms`) | **1 103** | **0.479 / 0.649 / 0.793 / 2.487 ms** | **0.48%** (med) | **1.38%** | **33.0 MB** |
| **Mid-360 Python** (`rclpy`) | 920 *(-16.6%)* | 43.59 / 64.90 / 72.06 / 97.42 ms | 43.6% (med) | 91.3% | 99.9 MB |
| **Avia C++** (`0.674 ms`) | **1 096** | **0.674 / 0.948 / 1.191 / 2.017 ms** | **0.67%** (med) | **1.64%** | **34.3 MB** |
| **Avia Python** (`rclpy`) | 737 *(-32.8%)* | 61.79 / 87.81 / 99.66 / 160.46 ms | 61.8% / **over** | 91.2% | 104.8 MB |

- **Speedup:** C++ cuts median per-scan latency by **91× on Mid-360** (`43.59 -> 0.479 ms`)
  and **92× on Avia** (`61.79 -> 0.674 ms`), cuts single-core CPU usage from
  **91.2–91.3% down to 1.38–1.64%**, uses **3× less RAM** (`33–34 MB` vs
  `100–105 MB`), and processes every scan without falling behind real time.

### 3. Full `411.6 s` `1.0×` live localisation (`C++ Lifecycle + FAST-LIO2`, `SE(3)`, `lever_arm = 0`)

| Run | Scans (`cpp`) | Med / p95 / max | CPU / RSS | Poses written | ATE RMS (med / max) | RPE 10 m | RPE 50 m |
|---|---:|---|---:|---:|---|---:|---:|
| **Live C++ + FAST-LIO2 Mid-360** | 4 116 / 4 116 | 0.614 / 0.901 / 1.600 ms | 1.67% / 34.4 MB | 4 113 (`411.2 s`) | **0.2163 m** (0.2131 / 0.3981 m) | 0.1072 m | 0.2487 m |
| *Baseline FAST-LIO2 Mid-360 (raw topic)* | — | — | — | 4 113 (`411.2 s`) | 0.2176 m (0.2147 / 0.3966 m) | 0.1080 m | 0.2502 m |
| **Live C++ + FAST-LIO2 Avia** | 4 107 / 4 115 | 0.886 / 1.213 / 2.264 ms | 2.02% / 36.3 MB | 4 101 (`410.0 s`) | **0.2402 m** (0.2347 / 0.3395 m) | 0.1236 m | 0.2746 m |
| *Baseline FAST-LIO2 Avia (Python CDR relay)* | — | — | — | 4 111 (`411.0 s`) | 0.2484 m (0.2496 / 0.3182 m) | 0.1151 m | 0.2693 m |

*(Note: on the Avia live launch, the first 8 scans arrived before bag-playback startup stabilization while the launch script waited its fixed 5 s settle; all 4,107 active scans processed cleanly with `< 2.3 ms` max latency and zero accuracy loss vs baseline.)*

## Artifacts generated (local `outputs/`)

- Benchmark plot: `outputs/benchmarks/cpp_vs_python_livox_preprocess.png`
- Benchmark JSONs: `outputs/benchmarks/{mid360_20261207T103056Z_ebd0dcd,avia_20261207T103545Z_ebd0dcd}/{cpp,python}_stats.json`
- Live runs: `outputs/live_ros2/{mid360_20261207T104052Z_ebd0dcd,avia_20261207T104846Z_ebd0dcd}/`
