# M3DGR Outdoor01: Multi-Sensor Localisation & Trajectory Recovery

End-to-end localisation benchmark on the [M3DGR](https://github.com/sjtuyinjie/M3DGR) `Outdoor01` sequence (`411.6 s`, `~346 m` loop) comparing LiDAR-only, LiDAR-inertial, and visual SLAM methods against RTK-GNSS reference positions under a single reproducible evaluation pipeline.

> **Status:** Complete 8-way LiDAR & LiDAR-inertial suite (`KISS-ICP`, `KISS-SLAM`, `FAST-LIO2`, `GLIM`) + wheel `/odom` baseline evaluated and cross-checked against `evo`. Next up: visual / LIVO methods (`FAST-LIVO2`, `ORB-SLAM3`, `COLMAP 4.x`, zero-shot `MASt3R-SLAM`; [D-020](docs/decisions.md)) and live C++ ROS 2 deployment.

## LiDAR Benchmark Results (`Outdoor01`, `SE(3)`, `lever_arm = 0`)

| Method | Mode / Backend | 5 Hz path | ATE RMS | RPE 10 m | RPE 50 m | Report |
|---|---|---:|---:|---:|---:|---|
| **Reference** (`Outdoor01.txt`) | RTK GNSS triplets | 345.85 m | — | — | — | [docs/data.md](docs/data.md) |
| **Wheel `/odom`** | Encoders (dead reckoning) | 345.82 m | 53.33 m | 8.62 m | 34.31 m | [wheel-odom](experiments/2026-12-06_wheel-odom-baseline.md) |
| **KISS-ICP Mid-360** | LiDAR ICP odometry | 370.2 m | **0.168 m** | 0.115 m | 0.248 m | [kiss-icp](experiments/2026-12-06_kiss-icp-evaluation.md) |
| **KISS-SLAM Mid-360** | LiDAR ICP + 1 `MapClosure` | 368.3 m | 0.188 m | 0.111 m | **0.230 m** | [kiss-slam](experiments/2026-12-06_kiss-slam-evaluation.md) |
| **FAST-LIO2 Mid-360** | LiDAR + IMU (IESKF) | **345.8 m** | 0.218 m | **0.108 m** | 0.250 m | [fast-lio2](experiments/2026-12-06_fast-lio2-evaluation.md) |
| **GLIM Mid-360** | Factor graph + 72 loops | 345.5 m | 0.459 m | 0.207 m | 0.663 m | [glim](experiments/2026-12-07_glim-evaluation.md) |
| **KISS-ICP Avia** | LiDAR ICP odometry | 378.2 m | 0.238 m | 0.139 m | 0.313 m | [kiss-icp](experiments/2026-12-06_kiss-icp-evaluation.md) |
| **KISS-SLAM Avia** | LiDAR ICP (0 closures) | 376.5 m | **0.237 m** | 0.139 m | 0.314 m | [kiss-slam](experiments/2026-12-06_kiss-slam-evaluation.md) |
| **FAST-LIO2 Avia** | LiDAR + IMU (IESKF) | **345.7 m** | 0.248 m | **0.115 m** | **0.269 m** | [fast-lio2](experiments/2026-12-06_fast-lio2-evaluation.md) |
| **GLIM Avia** | Factor graph + 48 loops | 343.4 m | 0.254 m | 0.147 m | 0.339 m | [glim](experiments/2026-12-07_glim-evaluation.md) |

- **Measurement floor ([docs/data.md](docs/data.md), [D-019](docs/decisions.md)):** Short-term RTK horizontal noise is ~1–2 cm (`2,058` cleaned triplets). Primary scores keep `lever_arm_body_m = [0, 0, 0]` to avoid fitting extrinsics to the reference; the ~0.15–0.22 m LiDAR-to-antenna offset induces a ~0.10–0.13 m `SE(3)` ATE floor (`0.100–0.140 m` empirical lever-adjusted ATE across `KISS-ICP`, `KISS-SLAM`, `FAST-LIO2`, and `GLIM Avia`).
- **Key findings:** IMU tight coupling (`FAST-LIO2`, `GLIM`) eliminates the ~25–32 m scan-to-scan jitter seen in pure ICP (`345.8 m` vs `370.2 m` Mid-360 5 Hz path). Global loop closure shines on 360° Mid-360 `KISS-SLAM` (`RPE 50 m = 0.230 m`) and on Avia `GLIM` (`0.494 m` fixed-lag `odom` -> `0.254 m` global ATE).

![8-way LiDAR trajectories and RMS errors on M3DGR Outdoor01](docs/assets/lidar_suite_overview.png)

## 3D Point-Cloud Map Export (`FAST-LIO2 Mid-360`)

Accumulated from `4,112` Mid-360 scans (`1.0–50.0 m` range filter removing robot-body hits) along the `FAST-LIO2` ENU trajectory and voxel-downsampled at `0.15 m` (`1,585,703` vertices) via [scripts/export_lidar_map.py](scripts/export_lidar_map.py), producing a local binary `.ply` map (`outputs/maps/fast_lio2_mid360_outdoor01.ply`, `28.7 MB`, gitignored).

![FAST-LIO2 Mid-360 leveled ENU point-cloud map on M3DGR Outdoor01](docs/assets/outdoor01_map_3d.png)

## Setup & Reproduction

Python code runs on Windows via [uv](https://docs.astral.sh/uv/); external SLAM stacks run isolated in Docker (`compose.yaml`, MIT boundary per [D-003](docs/decisions.md) / [D-020](docs/decisions.md)). Raw data lives under `data/raw/` (read-only, pinned by `data/SHA256SUMS`, not stored in git).

```bash
uv venv --relocatable && uv sync && uv run pre-commit install
uv run pre-commit run --all-files          # ruff format/check, strict mypy, pytest fast tests

# LiDAR suite runners (outputs written to gitignored outputs/)
uv run m3dgr-kiss-icp configs/kiss_icp/mid360.yaml
bash scripts/run_kiss_slam.sh mid360       # PRBonn/kiss-slam container (mid360 | avia)
bash scripts/run_fast_lio2.sh mid360 1.0   # Ericsii/FAST_LIO_ROS2 container (mid360 | avia)
bash scripts/run_glim.sh avia              # koide3/glim CPU container (mid360 | avia)

# Evaluate any trajectory and export the FAST-LIO2 Mid-360 .ply map + README figures
uv run m3dgr-evaluate configs/evaluation/fast_lio2_mid360.yaml
uv run python scripts/export_lidar_map.py
```

## Repository Structure

- `src/m3dgr/` — Core math/types (no I/O), ROS bag & TUM I/O, evaluation pipelines, CLIs
- `docker/` — Isolated Dockerfiles (`ros:jazzy` + FAST-LIO2, `kiss-slam`, `glim`)
- `configs/` — Sensor, SLAM, and evaluation YAML/JSON configs with verified sources
- `experiments/` — Per-stage experiment reports (commit, config, measured metrics, plots)
- `scripts/` — Data inventory, diagnostics ([lever-arm/extrinsics](experiments/2026-12-06_lever-arm-and-extrinsics.md)), container wrappers, PLY exporter
- `tests/` — Fast synthetic-bag & config tests + `-m slow` real-data checks
- `docs/` — [Data inventory](docs/data.md), [decision log](docs/decisions.md), [conventions](docs/conventions.md), README assets

## Roadmap & Scope

1. **Completed:** Data integrity & `Outdoor01.txt` characterisation, extrinsics & lever-arm verification, wheel `/odom`, `KISS-ICP`, `KISS-SLAM`, `FAST-LIO2`, and `GLIM` across Mid-360 and Avia.
2. **Next:** Visual & LIVO benchmark (`FAST-LIVO2`, `ORB-SLAM3`, `COLMAP 4.x`, zero-shot `MASt3R-SLAM`) and live C++ ROS 2 Livox preprocessing vs Python latency/CPU benchmarks.
3. **Out of scope:** Neural rendering (`NeRF`/3DGS) and hardware-in-the-loop robot deployment.
