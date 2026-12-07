# Decision log

Each entry records a decision that would be costly to reverse, or that someone
would later ask about. Entries are not edited after the fact. A changed
decision gets a new entry that supersedes the old one.

Format: context, decision, alternatives considered, consequences.

---

## D-001: Use ROS 2, converting the ROS 1 bag

**Date:** 2026-11-27 · **Status:** accepted (the ROS 2 distribution is still open)

**Context.** `Outdoor01.bag` is a ROS 1 bag. The deployment goal needs a live
ROS system, and the C++ perception node needs a ROS framework to run in.

**Decision.** Use ROS 2. Convert the bag to ROS 2 format once, and run all
ROS tooling on the converted bag.

**Alternatives.**
- *ROS 1 Noetic:* reads the bag natively, and several SLAM packages were
  written for it. But Noetic reached end of life in May 2025, and ROS 2 is
  what current robotics teams use.

**Consequences.**
- The Livox custom message types (`livox_ros_driver/CustomMsg`) must survive
  conversion. This is checked in the data inventory.
- SLAM packages need a working ROS 2 port, or a containerised alternative.
- The distribution (Humble or Jazzy) is chosen with the rest of the tool
  stack.

---

## D-002: Git workflow

**Date:** 2026-11-27 · **Status:** accepted

**Context.** The project is developed solo with an AI agent, but is meant to
follow the same practice a team would.

**Decision.**
- One branch per task. Changes reach `main` only through a pull request.
- Pull requests are squash-merged, so each one becomes one commit on `main`.
- Commit messages follow Conventional Commits.

**Alternatives.**
- *Committing directly to `main`:* simpler, but CI would not gate changes.
- *Rebase-merge:* keeps every commit of a branch. Work-in-progress commits
  would then end up in `main`.
- *Merge commits:* history is no longer linear and is harder to read.

**Consequences.** Branch protection on `main` (pull request required, CI must
pass, no force-push) is configured once CI exists.

---

## D-003: Public repository under the MIT license

**Date:** 2026-11-27 · **Status:** accepted

**Context.** The repository is meant to be read by others, and CI runs on
GitHub.

**Decision.** Host the repository publicly on GitHub, under the MIT license.

**Alternatives.**
- *Apache-2.0:* the same freedoms plus an explicit patent grant. That grant
  matters little for a project like this, and the license is much longer.
- *No license:* the code would be visible, but legally nobody could reuse it.

**Consequences.**
- The dataset is not redistributed. `data/` is gitignored.
- Third-party code under copyleft licenses (for example GPL) is run as an
  external tool, not copied into this repository. Each tool's license is
  recorded when the tool is chosen.

---

## D-004: Rule placement and enforcement

**Date:** 2026-11-27 · **Status:** accepted

**Context.** Written rules drift, especially when an agent starts each session
with no memory of the last one.

**Decision.**
- Rules that a tool can check are enforced by that tool (linter, pre-commit
  hook or CI) rather than by a written rule alone.
- Agent-specific rules live in `CLAUDE.md`, kept short because it is loaded
  into every agent session.
- Conventions shared by every contributor live in `docs/conventions.md`.

**Consequences.** Until the tooling phase, the rules marked **[tool]** in
`docs/conventions.md` are followed by hand.

---

## D-005: Transform naming and time representation

**Date:** 2026-11-27 · **Status:** accepted

**Context.** This project combines many coordinate frames: world, body, two
LiDARs, several cameras and IMUs. Frame mix-ups and time-matching errors are
easy to make and often fail silently.

**Decision.**
- A transform is named `T_a_b` and maps points from frame `b` into frame `a`.
- Timestamps are stored as integer nanoseconds.

**Alternatives.**
- *`T_b_a` or `T_from_to` ordering:* equally valid. One convention is needed,
  and `T_a_b` makes chained products easy to check, because the inner frames
  match.
- *Timestamps as float seconds:* convenient, but a `float64` holding
  nanosecond-scale epoch times loses precision, and comparing floats for
  equality is unreliable.

**Consequences.** Every module that handles poses or time depends on this.
Changing it later would touch the whole codebase.

---

## D-006: ROS 2 Jazzy

**Date:** 2026-11-27 · **Status:** accepted. This settles the open part of D-001.

**Context.** The ROS 2 releases with long-term support are Humble (Ubuntu
22.04), Jazzy (Ubuntu 24.04, supported until May 2029) and Lyrical (Ubuntu
26.04, released May 2026, supported until May 2031). The Livox driver
(`livox_ros_driver2`) and the community ROS 2 ports of FAST-LIO2 document
Humble and Jazzy.

**Decision.** Use ROS 2 Jazzy, in Docker on an Ubuntu 24.04 base image.

**Alternatives.**
- *Humble:* the most tested with LiDAR packages, but its support ends during
  this project.
- *Lyrical:* the longest support, but too new; the packages this project
  needs do not document it yet.

**Consequences.** Every ROS package that is used must build on Jazzy. That is
checked for each one when it is added.

---

## D-007: LiDAR SLAM: KISS-ICP first, then FAST-LIO2

**Date:** 2026-11-27 · **Status:** accepted

**Context.** Goal 1 needs a LiDAR trajectory from each of the Mid-360 and the
Avia. The bag also contains each LiDAR's own IMU.

**Decision.**
- KISS-ICP first. It uses LiDAR only, is installed with pip, runs from Python
  without ROS, and has few parameters.
- Then FAST-LIO2, which fuses LiDAR and IMU, run in the ROS 2 container from a
  community ROS 2 port.
- Both run on both LiDARs, so the results compare LiDAR-only with
  LiDAR-inertial methods.

**Alternatives.**
- *FAST-LIO2 only:* there would be nothing simpler to compare it against, and
  no trajectory until the ROS 2 environment works.
- *LIO-SAM:* needs an IMU that reports its own orientation (9-axis). None of
  the IMUs in the bag does: their orientation fields are all zero (see
  docs/data.md).

**Consequences.**
- FAST-LIO2 is GPL-2.0. It is run as an external tool; its code is not copied
  into this repository (D-003).
- One port documents per-point timestamps only for the `livox_ros_driver2`
  message. The Avia uses `livox_ros_driver`, whose fields are identical (see
  docs/data.md). Relabelling its message type during conversion must be
  tested.
- Point times come from `header.stamp + offset_time`, never `timebase`,
  because the Avia's `timebase` is on its own clock.

---

## D-008: Structure-from-Motion with COLMAP 4

**Date:** 2026-11-27 · **Status:** accepted

**Context.** Goal 1 needs an image-based trajectory. COLMAP 4.0 now includes
GLOMAP as its global mapper, so a single tool offers both incremental and
global reconstruction.

**Decision.** Use COLMAP 4 and compare its incremental and global mappers.

**Consequences.**
- The 12 338 RGB frames (30 Hz) must be subsampled. How is decided when this
  stage is designed.
- The camera is rolling shutter. This is a known source of error for fast
  motion.
- The intrinsics come from M3DGR's `calibration.md`. Whether to fix them or
  refine them is decided at this stage.
- Monocular SfM has no scale, so it is aligned with a similarity transform.
  The charter already requires this.

---

## D-009: Reconstruction with nerfstudio and Open3D

**Date:** 2026-11-27 · **Status:** accepted for the frameworks. The specific
models are still open.

**Context.** Goal 2 covers reconstruction from both images and LiDAR.

**Decision.**
- From images: nerfstudio, with gsplat for Gaussian splatting.
- From LiDAR: Open3D, for building the point-cloud map and meshing it.

**Open.** Which neural models to train (for example nerfacto, depth-nerfacto
or splatfacto, or alternatives) is explored and decided when this stage is
reached.

**Consequences.**
- The GPU is an RTX 3060 Laptop with 6 GB of memory. This limits scene size
  and batch size, especially for Gaussian splatting.
- torch, CUDA, gsplat and any compiled extensions are pinned together as one
  set (see D-010).

**Update, 2026-11-28: GPU image postponed.** On PyPI and GitHub that day:
- nerfstudio's latest release was 1.1.5, from November 2024. The last commit
  on its main branch was in July 2025. The repository is not archived.
- nerfstudio pins `gsplat==1.4.0`, while gsplat's latest release is 1.5.3.
  Its development setup pins `torch==2.7.1`; the current torch is 2.15.

An image built for nerfstudio would therefore freeze an older torch, CUDA and
gsplat combination. The model choice is still open, and nerfstudio's
inactivity is a reason to look at alternatives, so the GPU image is built at
the start of the reconstruction stage, once the models are chosen. GPU access
from containers is already verified (D-010).

---

## D-010: Environments: Docker for Linux and GPU, uv on Windows

**Date:** 2026-11-27 · **Status:** accepted, pending the GPU check below

**Context.** The development machine runs Windows 11. ROS 2 Jazzy supports
only Ubuntu as a main platform. CUDA extensions are each compiled for one
torch and CUDA version, and building them on Windows was unreliable in the
past.

**Decision.**
- A ROS 2 Jazzy Docker image, for SLAM and the live system.
- A GPU Docker image built on an NVIDIA CUDA base image, for reconstruction.
- The existing uv environment on Windows, for analysis: bag reading, evo and
  plots.

**Alternatives.**
- *pixi (conda packages with a lockfile) natively on Windows:* no Docker
  needed, but ROS 2 on Windows is poorly supported, and the CUDA build
  problems would remain.
- *Everything in one image:* torch/CUDA and ROS have conflicting needs, and
  the image would be very large.

**Consequences.**
- Docker Desktop with the WSL2 backend must be installed.
- The first task of the environment phase is a smoke test showing the GPU is
  visible inside a container. If it fails, the GPU environment falls back to
  pixi.

**Update, 2026-11-27: GPU check passed.** `docker/check_gpu.sh` ran
`nvidia-smi` and the CUDA n-body sample in containers, on Docker Desktop
29.9.3 with the WSL2 backend.
- The container sees the RTX 3060 Laptop GPU: 6 GB, compute capability 8.6.
- The n-body benchmark computed on the GPU, at about 3.5 TFLOP/s single
  precision.
- The host driver (621.24) supports CUDA up to 13.5. Container images must not
  need a newer CUDA than that.
- CUDA extensions compiled in the GPU image should target compute capability
  8.6.

The pixi fallback is not needed.

**Update, 2026-11-30: relocatable uv environment.** Renaming the project
folder broke the uv environment and the git hooks:
- The launchers in `.venv/Scripts` (pytest, ruff, mypy, pre-commit) store the
  absolute path of the venv's Python. After the rename, `uv run pytest` failed
  with "uv trampoline failed to canonicalize script path". `uv run python`
  still worked, because `python.exe` refers to uv's Python install, which did
  not move.
- `pre-commit install` writes the absolute path of the Python that ran it
  into `.git/hooks/`. With that path gone, the hooks look for `pre-commit` on
  PATH, which is not installed there, so commits fail.

Decision:
- The venv is created with `uv venv --relocatable`. Its launchers then find
  Python relative to their own location. Tested on a clone: after
  `uv venv --relocatable` and `uv sync`, the folder was renamed, and
  `uv run pytest`, ruff and mypy still worked. `uv sync` keeps the setting
  (`relocatable = true` in `.venv/pyvenv.cfg`).
- The hooks cannot be made relocatable, because pre-commit has no option for
  it. The README tells you to rerun `uv run pre-commit install` after a move.

Alternatives:
- *Calling tools as `python -m <tool>` in the hooks:* also survives a move,
  but it changes every hook entry and still leaves the shell commands broken.
- *Installing pre-commit globally* (`uv tool install`), so the hooks find it
  on PATH: its version would then not be pinned in `uv.lock`.

Not tested: whether uv keeps the setting if it ever recreates the venv on its
own, for example after a Python version change.

---

## D-011: Bag conversion with rosbags, to MCAP

**Date:** 2026-11-27 · **Status:** accepted

**Context.** D-001 requires a ROS 2 copy of the bag. The two Livox message
types are not standard ROS messages.

**Decision.**
- Convert with `rosbags-convert`, part of the rosbags package already in the
  uv environment.
- Write MCAP, the default bag storage format in Jazzy.
- Register both Livox message types from the definitions stored in the bag.
- The converted bag goes in `data/interim/`. `data/raw/` stays untouched.

**Alternatives.** Converting with the `rosbag2` tools inside a ROS 1 + ROS 2
bridge setup needs a ROS 1 installation, which this project does not use.

**Consequences.** The conversion is a pipeline stage with its own check:
message counts and stamps of the converted bag must match docs/data.md.

---

## D-012: Development container simplifications

**Date:** 2026-11-27 · **Status:** accepted

**Context.** The ROS 2 image (`docker/ros.Dockerfile`) is for development:
SLAM, bag playback and building ROS packages.

**Decision.**
- **apt packages are not version-pinned.** The base image is pinned by
  digest, but `apt-get install` fetches the current version. The ROS apt
  repository keeps only the latest version of each package, so exact pins
  would break as soon as a package is updated.
- **The container runs as root.** That is the usual default for development
  containers, and Docker Desktop bind mounts on Windows are not affected by
  file ownership.

**Alternatives.**
- *ROS snapshot repositories* (dated, frozen copies of the ROS apt
  repository) make apt installs exactly repeatable. This is the fix to adopt
  if package drift ever breaks a build.
- *A non-root user:* the right choice for a deployment image. It is
  reconsidered for the Goal 3 image.

**Consequences.** Rebuilding the image on a later date can produce slightly
different package versions. The smoke test `docker/check_ros.sh` is rerun
after every rebuild.

---

## D-013: Livox message types as definition-only packages

**Date:** 2026-11-27 · **Status:** accepted. It is implemented at the first
step that plays the bag back in ROS 2.

**Context.** ROS 2 can only publish or subscribe to a message type whose
package is built and installed. `ros2 bag play` skips topics with unknown
types, and FAST-LIO2 is compiled against `livox_ros_driver2/msg/CustomMsg`.
The Avia publishes `livox_ros_driver/CustomMsg` and the Mid-360 publishes
`livox_ros_driver2/CustomMsg`. The fields are identical, but the package names
differ, so ROS treats them as two types (docs/data.md). Converting the bag does
not need these packages, because `rosbags-convert` uses the definitions stored
in the bag.

**Decision.** Add two minimal ROS 2 packages to `ros2_ws/src`,
`livox_ros_driver` and `livox_ros_driver2`. Each contains only its message
definitions, taken from the definitions stored in the bag.

**Alternatives.**
- *The official `livox_ros_driver2`:* requires building the Livox-SDK2
  hardware library, which is not needed for recorded data, and covers only the
  Mid-360's type.
- *One package, with the Avia relabelled during conversion:* the converted bag
  would no longer match the raw bag, so its message types could not be checked
  directly against docs/data.md.

**Consequences.**
- The converted bag keeps both original types.
- Whether FAST-LIO2 needs the Avia's messages relabelled is decided at the
  FAST-LIO2 stage (D-007).
- The license of the Livox driver sources is checked before their
  definitions are copied.

---

## D-014: Python quality tooling

**Date:** 2026-11-28 · **Status:** accepted. Tests, pre-commit hooks and CI
are added in later steps and recorded here as updates.

**Context.** The rules marked **[tool]** in docs/conventions.md are meant to
be enforced automatically. Until now they were followed by hand.

**Decision.**
- **Ruff** for linting and formatting, line length 100. Besides the common
  rule sets, two enforce project conventions: `BLE` flags a blind
  `except Exception` (rule 11) and `T20` flags `print` (rule 16). A deliberate
  exception is marked on its line with `# noqa: <code>` and a reason, never
  for a whole file, so new cases are still caught. Markdown files are not
  formatted, because code blocks in the docs are aligned by hand.
- **mypy in strict mode** on `src/` and `scripts/` (rule 13).
  `scripts/ros2_dump_messages.py` is excluded because it imports ROS 2, which
  is installed only in the container. Messages deserialised by rosbags are
  annotated `Any`: their classes are built at run time from the definitions
  stored in the bag, so there is no static type to name.
- Both are dev dependencies, pinned in `uv.lock` (rule 23).

**Alternatives.**
- *flake8, isort and black:* the same checks as three tools, each with its
  own config. Ruff covers all three.
- *pyright:* faster, and the engine behind VS Code's Python type checking.
  mypy was chosen because it is more widely used in Python projects.
- *A lighter mypy mode for `scripts/`:* planned, but not needed. The scripts
  passed strict mode after the `Any` annotations above.

**Consequences.** Existing scripts were reformatted and given small fixes,
such as `itertools.pairwise` and `zip(..., strict=True)`. The three
inventory scripts were rerun afterwards and produced identical JSON.

**Update, 2026-11-28: tests.**
- **pytest**, configured in `pyproject.toml`. Tests that use the real data in
  `data/raw` are marked `slow` and skipped by default (rule 19); run them with
  `uv run pytest -m slow`. They fail, rather than skip, when the data is
  missing.
- **Test bags are synthetic and generated during the test session**
  (`tests/conftest.py`), not cut from Outdoor01 and committed. Nothing large
  enters git, and no part of the dataset is redistributed; whether M3DGR's
  license allows that was not checked. The synthetic bag covers the cases
  that matter for conversion: a header `seq`, type constants, a NaN value and
  the Livox custom type.
- Tests import `scripts/*.py` directly (pytest `pythonpath`, mypy
  `mypy_path`). The scripts are one-off data preparation, so they stay out of
  the package until a second use appears (rule 12).
- numpy is now a declared dependency. Two scripts import it directly; before,
  it was installed only because rosbags needs it.
- Not covered: check 3 of `verify_conversion.py`, which needs the ROS
  container.

**Update, 2026-11-28: pre-commit hooks.** `.pre-commit-config.yaml` runs on
every commit:
- From `pre-commit/pre-commit-hooks`: trailing whitespace, end of file,
  YAML syntax, merge-conflict markers, files over 500 KB (backs up rule 2)
  and private keys (rule 31).
- From `compilerla/conventional-pre-commit`, on the commit message:
  Conventional Commits format (rule 26).
- ruff, mypy and the fast tests (rule 27). These run through `uv run`, so
  they use the versions pinned in `uv.lock`, not separate copies pinned in
  the hook config. The versions cannot drift between the shell, the hooks
  and CI.
- The two external hook repositories are frozen to commit SHAs, because a
  tag can be moved to different code.

Local hooks can still be skipped (`git commit --no-verify`), and a squash
merge on GitHub writes its commit message without running them. CI is the
enforcement that cannot be skipped.

**Update, 2026-11-28: CI and branch protection.**
- **CI** (`.github/workflows/ci.yml`) runs on every pull request and every
  push to `main`, on Ubuntu 24.04. It runs `uv run pre-commit run
  --all-files`, so it checks exactly what the local hooks check, using the
  versions in `uv.lock` (`UV_LOCKED=1` fails the run if the lockfile is out
  of date). uv itself is pinned to the version used locally.
- **PR title** (`.github/workflows/pr-title.yml`): a squash merge uses the PR
  title as the commit message on `main`, so the title is checked with the
  same Conventional Commits hook as local commit messages. The title is
  passed to the script through an environment variable, because pasting
  untrusted text into a script lets it run commands.
- GitHub Actions are pinned to commit SHAs, like the hook repositories.
- **A ruleset on `main`**: changes only through a pull request, squash merge
  only (rule 29), the `checks` and `pr-title` jobs must pass on a branch that
  is up to date with `main`, no force-push (rule 29) and no deletion. No
  approvals are required, because GitHub does not let an author approve
  their own pull request. Nobody can bypass it, administrators included.

**Alternatives.**
- *Separate CI steps for ruff, mypy and pytest:* clearer logs, but a second
  list of checks that can drift from the hooks.
- *`amannn/action-semantic-pull-request` for the title:* a third-party action
  given a token, for a check the existing hook already does.

**Update, 2026-11-29: naming rules and scipy types.**
- Ruff's `N803` and `N806` are turned off for the whole project. They require
  lowercase argument and variable names, which conflicts with naming
  transforms `T_a_b` (rule 6).
- `scipy-stubs` is a dev dependency: scipy ships without type information, so
  strict mypy cannot check code that calls it.

---

## D-015: KISS-ICP runs: YAML configs, pose stamps, run records

**Date:** 2026-11-29 · **Status:** accepted

**Context.** The first pipeline stage needs a config format (conventions
rule 15), a rule for which time a pose belongs to, and a record of each run
(rule 3). The choices apply to the stages that follow.

**Decision.**
- **Configs are YAML files** in `configs/`, read into pydantic models that
  reject unknown keys and have no defaults. Every value is written in the
  file, so a typo fails at once and a run is fully described by its config.
  The KISS-ICP section mirrors `kiss_icp.config.KISSConfig` v1.3.0, and every
  section of it is passed explicitly: `KISSConfig` is a pydantic-settings
  model, so a section left out could be filled from `KISS_ICP_*` environment
  variables (a test shows the override is real).
- **Each pose is stamped at its scan's last point**, `header.stamp` plus the
  largest `offset_time`, about 100 ms after `header.stamp`. KISS-ICP deskews
  each scan to its end (checked in its v1.3.0 source), so the pose it
  estimates is the sensor's pose at that moment. On a simulated scene over
  five seeds, the RMS position error was 1.3–2.4 cm with this stamp and
  7.5–10.5 cm with `header.stamp`. Deskewing is therefore required by the
  config model.
- **One run, one new folder**, `outputs/kiss_icp/<config>_<UTC>_<commit>/`,
  never overwritten. It holds the trajectory (TUM, `T_odom_<lidar>`), a copy
  of the config and `run.json`: commit, whether the tree was dirty, the
  input's recorded SHA-256, versions, point counts and timings. The command
  refuses a bag that is not listed in `data/SHA256SUMS`. Results that go into
  `experiments/` come from a clean commit.
- **The ROS 1 bag is read directly**, not the MCAP copy: it is the original,
  and the Livox reader already handles both message types (D-013).

**Alternatives.**
- *KISS-ICP's own configs and `kiss_icp_pipeline`:* its models ignore unknown
  keys and it fills missing values with defaults. Its bag loader reads only
  `sensor_msgs/PointCloud2` topics, so it cannot read the Livox messages at
  all (checked in the v1.3.0 source).
- *Hydra or OmegaConf:* config composition and command-line overrides are not
  needed yet (rule 12), and overrides would make a run harder to reproduce
  from its saved config alone.
- *TOML:* also readable, but YAML is what ROS 2 parameter files use, so one
  format covers both.

**Consequences.**
- New dependencies: kiss-icp 1.3.0 (MIT), PyYAML, and types-PyYAML for mypy.
  KISS-ICP ships no type information, so mypy skips that package alone
  (`pyproject.toml`).
- **Known KISS-ICP behaviours, not changed:**
  - The first scan cannot be deskewed, because there is no motion estimate
    yet. If the robot moves during it, every later pose carries a constant
    offset of about half a sweep (5 cm and 0.6° in the simulated test).
    Outdoor01 starts with the robot standing still.
  - Point times are rescaled to [0, 1] within each scan, and each scan is
    deskewed as if it lasted a whole frame. Mid-360 sweeps range from 77.8 to
    101.9 ms (median 99.9 ms); a short sweep is then over-corrected. How
    often this happens, and how much it matters, was not measured.
- Repeat runs with all cores agree to about 10⁻¹³ m but are not
  bit-identical (experiments/2026-11-29_kiss-icp-baseline.md).

---

## D-016: Scope: localisation and trajectory estimation

**Date:** 2026-11-30 · **Status:** accepted. Supersedes D-009. Amends D-008
and goal 3 of the original charter.

**Context.** The charter had three goals: trajectory estimation, 3D
reconstruction from images and LiDAR, and a live ROS 2 system. No independent
ground-truth geometry is known to exist for Outdoor01, so reconstruction
accuracy could not have been measured against a reference. The project
focuses on localisation instead.

**Decision.**
- **3D reconstruction is dropped.** This supersedes D-009 (nerfstudio,
  Open3D). The only maps kept are those the localisation methods produce
  anyway. They are shown for inspection, and their geometric accuracy is not
  evaluated.
- **The methods are arranged to compare sensors, and the effect of adding an
  IMU:**

  | | Without IMU | With IMU |
  |---|---|---|
  | LiDAR, Mid-360 and Avia separately | KISS-ICP | FAST-LIO2 |
  | Camera, D435i RGB-D | ORB-SLAM3, RGB-D | ORB-SLAM3, RGB-D-inertial |

  plus wheel odometry (`/odom`) as the baseline and COLMAP global
  Structure-from-Motion as the offline, scale-free case. KISS-ICP and
  FAST-LIO2 stay as decided in D-007.
- **ORB-SLAM3 is added.** It uses the D435i's RGB, its aligned depth and the
  camera's IMU. It is GPL-3.0, so it is run as an external tool (D-003). How
  it is built, and the calibration it needs, are decided at its stage.
- **COLMAP: global mapper only.** This amends D-008, which planned to compare
  the incremental and global mappers. The incremental mapper is too slow for
  a sequence of this length (12 338 RGB frames before subsampling).
- **Loop closure.** KISS-ICP and FAST-LIO2 are odometry and do not close
  loops; ORB-SLAM3 does. The robot ends 1.32 m from where it started
  (docs/data.md), so loop closure has something to correct. A LiDAR method
  with loop closure is open and is chosen later.
- **IMUs are used only inside fusion methods.** Integrating a 6-axis IMU on
  its own to get position drifts much faster than any of the methods above.
  This is not measured on this data.
- **Goal 3 is narrowed to localisation:** a containerised ROS 2 system that
  replays the bag at real-time speed and runs one LiDAR(-inertial) odometry
  method, plus one C++ node for Livox scan preprocessing (decoding, per-point
  times, range filtering, removal of the sensor's own returns), benchmarked
  against the Python version. Decoding in Python takes most of each 100 ms
  scan period (experiments/2026-11-29_kiss-icp-baseline.md), so the node
  addresses a measured bottleneck.

**Alternatives.**
- *Keep reconstruction as a goal:* broader, but without a geometric reference
  its accuracy could only be judged by eye.
- *Drop goal 3 as well:* faster, but C++ and ROS 2 are skills this project is
  meant to build.
- *Compare the incremental and global COLMAP mappers:* the incremental mapper
  is too slow at this size.

**Consequences.**
- The README goals are rewritten. The old goal 2 is removed; deployment and
  engineering practice become goals 2 and 3.
- The GPU image (D-010) is no longer needed for neural reconstruction. Whether
  COLMAP needs it, for feature extraction and matching on the GPU, is decided
  at the COLMAP stage.
- The repository keeps the name `m3dgr-perception`.
- ORB-SLAM3 needs inputs that are not settled yet:
  - `calibration.md` gives IMU noise parameters only for the Avia and
    Mid-360 IMUs, not for the camera IMU (docs/data.md).
  - The time offset between the camera and its IMU is unknown.
  - The RGB camera is rolling shutter (D-008).

---

## D-017: Move agent rules from CLAUDE.md to AGENTS.md

**Date:** 2026-12-02 · **Status:** accepted. Amends D-004.

**Context.** Development moved from Claude Code to Antigravity, which loads
project rules from `AGENTS.md` or `GEMINI.md` rather than `CLAUDE.md`.
D-004 placed agent-specific rules in `CLAUDE.md`.

**Decision.**
- Rename `CLAUDE.md` to `AGENTS.md` with the exact same rules.
- Remove `CLAUDE.md` rather than keeping a pointer file.
- Keep user profile and cross-project working style in the global user rule
  outside this repository (`~/.gemini/config/AGENTS.md`).

**Alternatives.**
- *Keep `CLAUDE.md` as a one-line pointer:* avoids breaking Claude Code
  sessions, but the project is no longer using Claude Code.
- *Use `GEMINI.md`:* Antigravity-specific, whereas `AGENTS.md` is a
  tool-neutral filename supported by multiple agents.

**Consequences.**
- Every Antigravity session in this repository loads `AGENTS.md`
  automatically.
- The rule text itself is unchanged; only the filename changed.

---

## D-018: Trajectory evaluation pipeline, `evo` cross-check and plots

**Date:** 2026-12-06 · **Status:** accepted

**Context.** Goal 1 requires computing ATE and RPE in our own code, breaking
errors down by trajectory segment, agreeing with `evo` within a stated
tolerance, and saving reproducible evaluation outputs and plots.

**Decision.**
- **Own implementation in `m3dgr.core.evaluation`, cross-checked against
  `evo` 1.38.3:** `evo` is added as a `dev` dependency only (GPL-3.0+, run
  only in tests — no `evo` code is copied into `src/`, D-003).
  `tests/test_evo_agreement.py` verifies `1e-12` agreement on Umeyama
  (`SE(3)` and `Sim(3)`), ATE, and distance RPE (noting `evo`'s default 10%
  `rel_delta_tol` includes tail pairs shorter than `delta_m` unless tightened).
- **Motion-segment breakdown from `/odom`:** timestamps are labelled
  `stationary` (`linear_speed < 0.05 m/s`), `turning` (`linear_speed >= 0.05 m/s`
  and `|angular_z| >= 0.10 rad/s`), or `straight` (remaining moving samples).
  Thresholds live explicitly in `configs/evaluation/*.yaml` (no code defaults).
- **Lever arm is explicit in config and left at `[0, 0, 0]` for baselines:**
  an exploratory check showed the `calibration.md` `GNSS → avia` offset
  improves Avia slightly at 0 ms (`0.238 -> 0.198 m`) but doubles Mid-360 ATE
  (`0.168 -> 0.340 m`) and interacts with an apparent ~100–250 ms along-track
  time shift. No unconfirmed offset is baked in silently.
- **Visualisations with `matplotlib`:** `matplotlib` is added as a runtime
  dependency; `m3dgr-evaluate` saves three headless PNG plots (`trajectory_xy.png`,
  `ate_over_time.png`, `error_breakdown.png`) inside each gitignored
  `outputs/evaluation/<run>/` folder alongside `metrics.json`, `config.yaml`,
  and `run.json`.

**Consequences.**
- `uv.lock` pins `matplotlib` (runtime) and `evo` (dev-only).
- Every future method (`/odom`, FAST-LIO2, ORB-SLAM3, COLMAP) runs through the
  same `m3dgr-evaluate` command and produces comparable metrics and plots.

---

## D-019: Evaluation lever-arm protocol and verified extrinsic discrepancies

**Date:** 2026-12-06 · **Status:** accepted. Amends D-018 on lever-arm policy.

**Context.** `calibration.md` §1.7 lists `GNSS antenna → avia = [-0.358, 0.086, 0.429]` m
and `avia → mid360 = [0.2596, -0.0426, -0.4311]` m, but diagnostics on `Outdoor01`
(`scripts/diagnose_lever_arm.py`, `experiments/2026-12-06_lever-arm-and-extrinsics.md`)
show both extrinsics disagree with the recorded data (matching upstream M3DGR
issues `#24` and `#27`): static point-cloud ICP puts Mid-360 ~16 cm behind Avia
and tilted `~2.9°` vs `calibration.md`, while drift-free turn windows put the RTK
antenna at `[-0.224, -0.034]` m relative to Avia and `[-0.068, -0.139]` m relative
to Mid-360 in level Avia axes. Applying `calibration.md`'s lever arm worsens
Mid-360 ATE from `0.168 m` to `0.340 m`, and angular-rate cross-correlation rules
out a large clock offset (`-10 ms` peak lag, `r = 0.853–0.991`).

**Decision.**
- **Keep `lever_arm_body_m = [0, 0, 0]` for all primary reported ATE/RPE metrics.**
  Fitting lever arms directly against `Outdoor01.txt` and reporting those adjusted
  numbers as headline scores would leak reference information into evaluation;
  `calibration.md`'s offset is demonstrably invalid on `Outdoor01`.
- **Report the physical lever-arm floor alongside ATE and pair with RPE.** State
  clearly (~0.22 m antenna offset for Avia, ~0.15 m for Mid-360, inducing
  ~0.10–0.13 m SE(3) ATE on this 180° loop; empirical turn-compensated ATE is
  ~0.130 m for both KISS-ICP baselines) and include distance RPE when comparing
  algorithms across sensors with different mounting offsets.
- **Verify any cross-sensor `calibration.md` extrinsic against bag data first.**
  Single-LiDAR FAST-LIO2 uses each LiDAR's internal built-in IMU transform
  (`avia → avia_imu` / `mid360 → mid360_imu`) and is unaffected by the
  `avia → mid360` bracket discrepancy; any future multi-sensor fusion (e.g.
  LiDAR-to-camera) must verify its extrinsic on `Outdoor01` before use.

**Consequences.**
- Baseline and SLAM evaluation configs stay at `lever_arm_body_m: [0.0, 0.0, 0.0]`.
- Comparing Avia vs Mid-360 methods on `Outdoor01` accounts explicitly for the
  ~0.10–0.13 m lever-arm floor rather than misattributing it to SLAM drift.

---

## D-020: Locked-in trajectory-recovery lineup and license boundary

**Date:** 2026-12-06 · **Status:** accepted. Updates D-008, D-016.

**Context.** After completing wheel `/odom`, KISS-ICP baselines, and lever-arm
diagnostics, we finalised the full set of trajectory-recovery algorithms on
`Outdoor01` and audited every upstream project's actual `LICENSE` file so the
repository's MIT license (D-003) stays clean.

**Decision.**
- **Locked-in 9-method benchmark lineup:**

  | # | Method | Sensors & Mode | Upstream License | Execution Boundary |
  |---|---|---|---|---|
  | 1 | Wheel `/odom` | Encoders (dead reckoning) | MIT (repo code) | `uv` on Windows |
  | 2 | `KISS-ICP` | Mid-360 / Avia (LiDAR-only ICP odometry) | MIT | `uv` on Windows |
  | 3 | `FAST-LIO2` (`Ericsii/FAST_LIO_ROS2`) | Mid-360+IMU / Avia+IMU (IEKF) | GPL-2.0 | External ROS 2 Jazzy container |
  | 4 | `KISS-SLAM` (`PRBonn/kiss-slam`) | Mid-360 / Avia (LiDAR + `MapClosures`) | MIT | External tool / container |
  | 5 | `GLIM` (`koide3/glim` core) | Mid-360+IMU / Avia+IMU (factor graph) | MIT *(check any extensions)* | External ROS 2 Jazzy container |
  | 6 | `FAST-LIVO2` (`hku-mars/FAST-LIVO2`) | LiDAR + IMU + D435i RGB (direct LIVO) | GPL-2.0 | External ROS 2 container |
  | 7 | `ORB-SLAM3` (`UZ-SLAMLab/ORB_SLAM3`) | D435i RGB-D (+ IMU) | GPL-3.0 | External Linux Docker container |
  | 8 | `COLMAP` 4.x (`global_mapper`) | D435i RGB (offline global SfM, `Sim(3)`) | BSD-3-Clause | External Linux/GPU container |
  | 9 | `MASt3R-SLAM` | D435i RGB (zero-shot on Colab Pro, `Sim(3)`) | CC-BY-NC-SA 4.0 *(weights)* | External Colab Pro (non-commercial eval) |

- **Strict Option A external-tool boundary (D-003):** Zero copyleft (GPL-2.0 /
  GPL-3.0) or non-commercial (`CC-BY-NC-SA 4.0`) source code, weights, or linked
  binaries are ever copied into this MIT repository. Dockerfiles/scripts fetch
  and build external tools cleanly inside containers or Colab, and the repo
  communicates only over ROS topics or plain-text `.tum` trajectories.
- **Standalone GLOMAP superseded by COLMAP 4.x:** Standalone `colmap/glomap`
  was archived upstream in March 2026 and integrated natively into COLMAP 4.x
  (`global_mapper`), matching D-008/D-016 with no functional change.
- **Wheel + IMU + LiDAR state-estimation fusion:** Deferred for now until core
  single- and multi-sensor SLAM baselines are complete.
- **No fine-tuning on `Outdoor01`:** Learned methods (`MASt3R-SLAM`) run strictly
  zero-shot using pretrained weights so comparison against geometry-based
  methods stays free of data leakage.

**Alternatives.**
- *Permissive-only stack (MIT/BSD):* Replacing `FAST-LIO2`, `FAST-LIVO2`,
  `ORB-SLAM3`, and `MASt3R-SLAM` with `DLIO` (MIT), `RTAB-Map`/`stella_vslam`
  (BSD), and `DROID-SLAM` (BSD-3)/`DPVO` (MIT) avoids copyleft/NC tools
  altogether, at the cost of dropping the industry-standard LiDAR-inertial and
  visual benchmarks. Rejected for this benchmark since external container
  isolation preserves the repo's MIT license cleanly.

**Consequences.**
- `MASt3R-SLAM` outputs are evaluated strictly for non-commercial research and
  portfolio benchmarking, never trained on `Outdoor01`.
- Every method writes standard TUM poses (`int64` ns stamps) evaluated through the
  same `m3dgr-evaluate` pipeline (`lever_arm_body_m = [0, 0, 0]`, D-019).

---

## D-021: KISS-SLAM isolated Linux container and submap splitting

**Date:** 2026-12-06 · **Status:** accepted

**Context.** `PRBonn/kiss-slam` (`v0.0.2`, MIT) provides `KISS-ICP` +
`MapClosures` (`v2.2.0`, MIT) pose-graph loop closure, giving a direct ablation
against `KISS-ICP`. Attempting `uv add kiss-slam>=0.0.2` on Windows Python 3.12
failed for two reasons: (1) `map-closures>=2.1.0` constrains `scipy<1.18.0`,
conflicting with the host environment's `scipy>=1.18.1`; and (2) `kiss-slam`
`v0.0.2` publishes only `manylinux` x86_64 and `macosx` arm64 wheels (its source
distribution fails against `scikit-build-core>=0.8`), and pulls `open3d` (~200 MB
including `plotly`/`dash`/Jupyter extras). In addition, `kiss-slam`'s default
`splitting_distance: 100.0 m` would split `Outdoor01`'s 346 m loop into only
~3 submaps.

**Decision.**
- **Run `kiss-slam==0.0.2` in a dedicated `python:3.12-slim-bookworm` container
  (`docker/kiss_slam.Dockerfile`, `compose.yaml` service `kiss-slam`):** keeps
  `pyproject.toml`, `uv.lock`, host tests, and CI unchanged while reusing
  `m3dgr.io.livox` and `m3dgr.io.tum` via `PYTHONPATH=/ws/src`.
- **Keep identical frontend parameters to `KISS-ICP` and set
  `splitting_distance: 40.0 m`:** matches `configs/kiss_icp/{mid360,avia}.yaml`
  for a controlled loop-closure ablation while creating 7 local maps across
  `Outdoor01` so `MapClosures` can test return-leg overlap.

**Alternatives.**
- *Downgrading `scipy<1.18` in `pyproject.toml` and building `kiss-slam` from
  source on Windows:* still fails on `scikit-build-core` and adds ~200 MB of
  `open3d` GUI/Jupyter transitive packages into the main environment.
- *Keeping `splitting_distance: 100.0 m`:* too coarse for a 346 m trajectory to
  form separate start and return-leg local maps.

**Consequences.**
- Host dependencies (`pyproject.toml`, `uv.lock`) remain untouched and MIT-clean.
- Reproducing KISS-SLAM runs uses `bash scripts/run_kiss_slam.sh <mid360|avia>`,
  and `scripts/container_kiss_slam.py` lazily imports `kiss_slam` so YAML config
  validation still runs natively under `pytest` on Windows.

---

## D-022: GLIM isolated ROS 2 Jazzy CPU container, PointCloud2 adapter, and DISPLACEMENT submapping

**Date:** 2026-12-07 · **Status:** accepted

**Context.** `koide3/glim` (`v1.2.2`, MIT) provides tightly-coupled LiDAR-inertial
factor-graph SLAM (`libodometry_estimation_cpu.so`, `libsub_mapping.so`,
`libglobal_mapping.so`), completing the 4-method LiDAR benchmark (`D-020`).
Integrating it on `Outdoor01` required solving three practical constraints:
(1) installing ROS 2 binaries without polluting host `uv.lock` or
`docker/ros.Dockerfile`; (2) `glim_rosbag` requires `sensor_msgs/msg/PointCloud2`
plus `sensor_msgs/msg/Imu`, whereas `data/interim/Outdoor01_ros2` stores Livox
`CustomMsg` scans (with Mid-360 IMU in `g` and Avia IMU in `m/s²`); and
(3) upstream CPU `config_sub_mapping_cpu.json` defaults (`OVERLAP` keyframing +
1-level VGICP `0.2` sampling) formed oversized `368–567`-frame submaps on
Mid-360 with `< 0.1` inter-submap overlap and `0` long-range loops (`1.888 m`
ATE, `Z = 1.865 m`).

**Decision.**
- **Isolated `docker/glim.Dockerfile` (`m3dgr/glim:jazzy`, `compose.yaml` service `glim`):**
  Installs `ros-jazzy-glim` (`1.2.2`, MIT), `ros-jazzy-glim-ros` (`1.2.2`, MIT),
  `libgtsam-points-dev` (`1.2.2`), and `libgtsam-notbb-dev` (`4.3.0`) in CPU
  mode on pinned `ros:jazzy-ros-base-noble` from the Koide3 Ubuntu 24.04 PPA.
  `extension_modules` excludes GUI viewers (`libstandard_viewer.so`,
  `librviz_viewer.so`) so headless container runs succeed cleanly.
- **Offline vectorized `PointCloud2` MCAP cache (`scripts/prepare_glim_bag.py`):**
  Unpacks Livox `CustomMsg` CDR arrays in NumPy, strips `(0, 0, 0)` placeholder
  points, writes `x, y, z, intensity, time` (`float32`, relative seconds) plus
  verbatim IMU messages to gitignored `outputs/glim/_cache/{mid360,avia}` so
  `glim_rosbag` replays deterministically offline (`auto_quit:=true`).
- **Sensor-verified extrinsics & uniform `DISPLACEMENT` submapping (`configs/glim/{mid360,avia}/`):**
  Keep `distance_near_thresh: 1.0` and `distance_far_thresh: 100.0`, set
  `acc_scale: 9.80665` (Mid-360) and `1.0` (Avia), set `T_lidar_imu` as the
  inverse of `FAST-LIO2`'s `T_imu_lidar` (`p_lidar = T_lidar_imu * p_imu`), and
  use `DISPLACEMENT` keyframing (`0.5 m` / `0.5 rad`) + 2-level global VGICP
  (`0.5` sampling) identically across both sensors.

**Alternatives.**
- *Live `PointCloud2` relay over ROS 2 `1.0x` playback:* reintroduces real-time
  CPU scheduling variance and queue drops (cf. `D-013` / Avia CDR experience);
  offline MCAP caching makes `glim_rosbag` deterministic and reusable.
- *Tuning Mid-360 and Avia separately or adding `glim_ext` flat-earth factors:*
  rejected so both sensors run under the same principled geometric+IMU graph.

**Consequences.**
- Host `pyproject.toml`, `uv.lock`, and `docker/ros.Dockerfile` stay unchanged.
- `DISPLACEMENT` submapping cuts Mid-360 ATE 4.1× (`1.888 -> 0.459 m`,
  `72` long-range loops, `Δz = +0.014 m`) and Avia ATE from `0.367 -> 0.254 m`
  (`48` long-range loops, `0.140 m` under the `D-019` empirical lever-arm check).

---

## D-023: C++17 ROS 2 Lifecycle Livox preprocessing node and C++ CI

**Date:** 2026-12-07 · **Status:** accepted

**Context.** Pure-Python `rclpy` deserialisation and per-point reconstruction
overwhelmed the `100 ms` 10 Hz scan budget on `Outdoor01` (dropping 16.6% of
Mid-360 scans and 32.8% of Avia scans at `1.0×` playback with 91% single-core
CPU and `~44–62 ms` median latency), and GLIM required an offline Python
`PointCloud2` conversion cache (`D-022`). Goal 2 requires a single-command live
ROS 2 localisation system with a C++ preprocessing node benchmarked against
Python.

**Decision.**
- **Author `m3dgr_livox_preprocess` in C++17 (`ros2_ws/src/m3dgr_livox_preprocess/`, MIT):**
  Separates pure C++17 filtering/packing (`livox_filter`, zero ROS dependencies,
  5 GTests) from a composable `rclcpp_lifecycle::LifecycleNode` handling both
  `livox_ros_driver/CustomMsg` (`v1`, Avia) and `livox_ros_driver2/CustomMsg`
  (`v2`, Mid-360), stripping `(0, 0, 0)` placeholders, non-finite values, and
  `< 1.0 m` robot-body returns, and publishing both `PointCloud2`
  (`x, y, z, intensity, time`) and unified `livox_ros_driver2/CustomMsg`.
- **Single-command live stack (`launch/live_localisation.launch.py`, `scripts/run_live_ros2.sh`):**
  Auto-transitions the Lifecycle node (`configure -> activate`), publishes static
  `<sensor>_imu -> <sensor>_lidar` TF, and drives `FAST-LIO2` at `1.0×`
  without the Python CDR relay.
- **Keep C++ at the same CI bar as Python (`.github/workflows/ci.yml`):**
  Add job `cpp-ros2` inside pinned `ros:jazzy-ros-base-noble` checking Google
  `clang-format --dry-run --Werror`, `-Wall -Wextra -Wpedantic -Werror` build,
  and `colcon test` GTests on every PR.

**Alternatives.**
- *Plain `rclcpp::Node`:* simpler, but `LifecycleNode` gives deterministic
  startup/teardown hooks (`on_configure`, `on_activate`, `on_deactivate`) and
  clean benchmark metrics flushing without altering filter logic.

**Consequences.**
- Live preprocessing latency drops ~91–92× (`43.6 -> 0.479 ms` Mid-360;
  `61.8 -> 0.674 ms` Avia median), CPU drops from ~91% to `1.4–1.6%`, peak RSS
  drops 3× (`~100–105 MB` -> `33–34 MB`), and live `1.0×` `FAST-LIO2` ATE
  matches our baseline (`0.2163 m` Mid-360, `0.2402 m` Avia).
