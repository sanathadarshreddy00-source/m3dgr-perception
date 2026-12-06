# M3DGR Outdoor01: Multi-Sensor Localisation and Trajectory Estimation

> **Status:** early implementation. Built so far: the data inventory, the
> ROS 2 conversion, the Livox scan reader, reference trajectory
> characterisation, KISS-ICP odometry on both LiDARs
> ([first results](experiments/2026-11-29_kiss-icp-baseline.md)), the
> `SE(3)`/`Sim(3)` ATE & RPE evaluation pipeline cross-checked against `evo`
> ([KISS-ICP evaluation](experiments/2026-12-06_kiss-icp-evaluation.md)), the
> onboard `/odom` wheel-odometry baseline
> ([wheel odom baseline](experiments/2026-12-06_wheel-odom-baseline.md)), the
> lever-arm / extrinsic / bag-SHA diagnostics
> ([extrinsics diagnostic](experiments/2026-12-06_lever-arm-and-extrinsics.md)),
> and FAST-LIO2 LiDAR-inertial odometry on both LiDARs
> ([FAST-LIO2 evaluation](experiments/2026-12-06_fast-lio2-evaluation.md)).
> Next up: KISS-SLAM & GLIM (LiDAR loop closure), then ORB-SLAM3, COLMAP 4.x,
> FAST-LIVO2, and MASt3R-SLAM (D-020).
> The goals below state what the project sets out to do and how results will be
> judged.

## Purpose

This project uses one recorded robot run, the `Outdoor01` sequence from the
[M3DGR dataset](https://github.com/sjtuyinjie/M3DGR), to work through the core
of a localisation stack end to end: estimating where the robot went with
several sensors and methods, measuring how well each one does, and running
localisation as a live system.

## Data

The data is a single ROS 1 bag, `Outdoor01.bag` (6.5 GB, 411.6 s), plus
`Outdoor01.txt`, a reference trajectory. The bag contains:

- RGB and aligned depth from an Intel RealSense D435i, at 30 Hz
- a 360° camera (Insta360 X4), at 15 Hz
- two Livox LiDARs, the Mid-360 and the Avia, each at 10 Hz
- three IMUs (Mid-360, Avia and the camera), each at about 200 Hz
- two GNSS receivers
- wheel odometry (`/odom`), at 20 Hz

`Outdoor01.txt` holds **positions only**; orientation is not provided. It is
derived from the RTK GNSS fix in the bag. The receiver is specified at 0.8 cm
horizontal and 1.5 cm vertical accuracy (M3DGR), presumably for an RTK *fixed*
solution. The bag does not record whether the solution was fixed, and the fix
messages themselves report about 0.7 m standard deviation. KISS-ICP's distance
from the start agrees with the reference's to 0.10 m RMS
([first results](experiments/2026-11-29_kiss-icp-baseline.md)). The
reference's accuracy on this run is therefore not yet established.

The bag contains no calibration. Calibration comes from the M3DGR
documentation.

Details, measurements and their sources are in [docs/data.md](docs/data.md).
Raw data is never modified and is not stored in this repository.

## Repository layout

```
src/m3dgr/          Python package
  core/             math and domain types; no I/O, no ROS
  io/               bags, trajectory files, calibration
  pipelines/        stages combining core and io
  cli/              one command per stage
ros2_ws/src/        ROS 2 packages
docker/             one Dockerfile per environment
configs/            all parameters, including calibration with its source
experiments/        one record per run: config, commit, metrics, verdict
tests/              pytest; test bags are generated, not stored
scripts/            one-off scripts (e.g. the data inventory)
docs/               data inventory, conventions, decision log
data/, outputs/     not in git; data/raw/ is read-only
```

Most folders are empty until the first stage that needs them. Conventions
for contributing are in [docs/conventions.md](docs/conventions.md).

## Development setup

Python tools run on Windows through [uv](https://docs.astral.sh/uv/); ROS 2
runs in Docker (`compose.yaml`).

```
uv venv --relocatable              # once per clone: a venv that survives moving the folder
uv sync                            # install the package and dev tools, as pinned in uv.lock
uv run pre-commit install          # once per clone, and again after moving the folder
uv run pre-commit run --all-files  # all checks, by hand
uv run ruff check .                # lint
uv run ruff format .               # format
uv run mypy                        # type check (strict)
uv run pytest                      # fast tests, seconds
uv run pytest -m slow              # tests on the real data in data/raw
```

Tool settings are in `pyproject.toml` and `.pre-commit-config.yaml`; the
reasons are in [docs/decisions.md](docs/decisions.md) (D-014).

**After moving or renaming the folder**, run `uv run pre-commit install`
again. The git hooks store the venv's absolute path; until they are
reinstalled, every commit fails. If the venv was created without
`--relocatable`, recreate it first with `uv venv --relocatable --clear` and
`uv sync` (D-010).

## Running the stages

Each stage is one command driven by a config file in `configs/`. Every run
writes a new folder under `outputs/` with its result, a copy of the config and
a `run.json` record (commit, input checksum, versions, timings; D-015).

```
uv run m3dgr-extract-odom configs/odom/outdoor01.yaml      # onboard wheel odometry (/odom)
uv run m3dgr-kiss-icp configs/kiss_icp/mid360.yaml   # LiDAR odometry, Mid-360 (about 6 min)
uv run m3dgr-kiss-icp configs/kiss_icp/avia.yaml     # the same for the Avia (about 8 min)
uv run m3dgr-evaluate configs/evaluation/wheel_odom.yaml
uv run m3dgr-evaluate configs/evaluation/kiss_icp_mid360.yaml  # SE(3) ATE, RPE, segments, plots
uv run m3dgr-evaluate configs/evaluation/kiss_icp_avia.yaml
bash scripts/run_fast_lio2.sh mid360 1.0                       # FAST-LIO2 in ROS 2 container (~7 min)
bash scripts/run_fast_lio2.sh avia 1.0                         # raw CDR v1->v2 relay + FAST-LIO2
uv run m3dgr-evaluate configs/evaluation/fast_lio2_mid360.yaml
uv run m3dgr-evaluate configs/evaluation/fast_lio2_avia.yaml
```

## Goals

### 1. Trajectory estimation and comparison

Estimate the robot's trajectory with several independent methods and compare
each against the reference trajectory. The methods are chosen to show what
each sensor contributes, and what adding an IMU changes (D-016):

| | Without IMU | With IMU |
|---|---|---|
| LiDAR: Mid-360 and Avia, each separately | KISS-ICP | FAST-LIO2 |
| Camera: D435i RGB-D | ORB-SLAM3, RGB-D | ORB-SLAM3, RGB-D-inertial |

Besides these ([D-020](docs/decisions.md)):

- onboard wheel odometry (`/odom`), as provided: dead-reckoning baseline
- `KISS-SLAM` (Mid-360 / Avia) and `GLIM` (Mid-360+IMU / Avia+IMU): LiDAR / LIO
  methods with loop closure
- `FAST-LIVO2`: direct LiDAR-visual-inertial IEKF
- `COLMAP` 4.x (`global_mapper`): offline global Structure-from-Motion on RGB
  (`Sim(3)`)
- `MASt3R-SLAM`: zero-shot learned foundation-model visual SLAM on Colab Pro
  (`Sim(3)`, non-commercial research/evaluation weights)

The IMUs are used inside these methods, not integrated on their own. Maps
that the methods produce are shown for inspection only; their geometric
accuracy is not evaluated.

**Success criteria**

- Every method either produces a trajectory over the sequence or has a
  documented, explained failure (for example, SfM failing to initialise on
  low-parallax straight driving).
- The reference's accuracy is established, as far as the data allows, before
  methods are ranked against it. Differences smaller than that are not
  reported as differences.
- Errors reported as absolute trajectory error (ATE) and relative pose error
  (RPE), using an alignment appropriate to each method: rigid alignment for
  metric methods, similarity alignment for scale-ambiguous monocular SfM.
- Results broken down by trajectory segment (for example, straights vs.
  turns), not only as whole-sequence averages.
- The project's own metric implementation agrees with an established tool
  (`evo`) within a stated tolerance.

### 2. Deployment as a live system

Run localisation the way it would run on a robot:

- a containerised ROS 2 system that replays the bag at real-time speed and
  runs one LiDAR(-inertial) odometry method on it
- a C++ ROS 2 node for Livox scan preprocessing: decoding, per-point times,
  range filtering and removal of the sensor's own returns. In Python,
  decoding alone takes most of each 100 ms scan period
  ([first results](experiments/2026-11-29_kiss-icp-baseline.md)).

**Success criteria**

- The system runs from a documented single command on a fresh machine with
  Docker installed.
- Latency, throughput (whether it keeps up with real time), CPU and memory
  are measured and reported.
- The C++ node is benchmarked against a Python implementation of the same
  step.

### 3. Engineering practice

- Every environment can be rebuilt from files in this repository.
- Each pipeline stage runs from one command, driven by a saved config.
- Each run records its config, seed and git commit alongside its outputs.
- Automated tests and linting run on every change, using a small fixture
  rather than the full bag.

## Out of scope

- Developing new SLAM methods.
- 3D reconstruction beyond the maps the methods produce: neural
  reconstruction (NeRF, 3D Gaussian splatting), meshing and evaluating
  geometric accuracy (D-016).
- Running on physical robot hardware (the containers are meant to make that
  possible later, but it is not a goal here).
- Other M3DGR sequences. They may be added later to test generalisation.
- Web serving or production APIs.

## Open questions

- How accurate the reference trajectory is, and which point on the robot it
  refers to. See [docs/data.md](docs/data.md).
