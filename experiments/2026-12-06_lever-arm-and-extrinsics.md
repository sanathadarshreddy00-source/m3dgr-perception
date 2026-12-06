# Lever-arm, extrinsic, and time-lag investigation on `Outdoor01`

**Date:** 2026-12-06 · **Code:** `48f325c` + `feat/lever-arm-diagnostics` ·
**Stage:** Goal 1 / evaluation diagnostics before SLAM

## Question

Why does applying `calibration.md`'s `GNSS antenna → avia` offset
(`[-0.358, 0.086, 0.429]` m) slightly reduce KISS-ICP Avia ATE
(`0.238 -> 0.198` m) while doubling KISS-ICP Mid-360 ATE (`0.168 -> 0.340` m),
and why does a naive global time-shift sweep show apparent minima at `+80 ms`
(Mid-360) and `+260 ms` (Avia)?

Also: does the local `data/raw/Outdoor01.bag` (`62f0d0b3...c311de77`) differ from
M3DGR's live OneDrive distribution, given its mismatch against GitHub
`checksums.txt` (`00a27080...`)?

## Setup

- **Diagnostic script:** `uv run python scripts/diagnose_lever_arm.py` with:
  - `--bag data/raw/Outdoor01.bag` (SHA-256 `62f0d0b3f5098b5920d3c4125313daa031b176813b472b1e685b2f98c311de77`)
  - `--reference data/raw/Outdoor01.txt` (SHA-256 `e66e7cbb2054a6c120e10299a3cf110e2a4c69bc434e865bc8bc4ba9daac42aa`)
  - `--mid360 outputs/kiss_icp/mid360_20261129T103930Z_aace908/trajectory.tum`
  - `--avia outputs/kiss_icp/avia_20261129T105210Z_aace908/trajectory.tum`
  - `--odom outputs/odom/outdoor01_20261206T095633Z_1269aac/trajectory.tum`
  - `--out-dir outputs/diagnostics`
- **Outputs (gitignored, under `outputs/diagnostics/`):**
  - `lever_arm_diagnostics.json`
  - `static_icp_alignment.png`
  - `sensor_layout_and_turns.png`
  - `time_lag_degeneracy.png`

## Results [measured]

### 1. Static point-cloud ICP: `avia → mid360` (zero motion, zero GNSS)

Voxelized Avia and Mid-360 scans (`0.05 m` voxel, `2–25 m` range) during the
three stopped intervals were aligned with 40 iterations of point-to-point ICP
(`0.25 m` inlier threshold) seeded from `calibration.md` §1.7
(`p_avia(mid360) = [+0.008, +0.048, +0.503]` m):

| Interval | Mid-360 origin in Avia frame `p_avia(mid360)` (m) | Rotation diff vs `cal.md` | Median NN error (cal.md → ICP) | Inliers / source pts |
|---|---:|---:|---:|---:|
| `start (2-5 s)` | `[-0.153, +0.080, +0.533]` | `2.93°` (`xyz=[-2.28, +1.30, +1.27]°`) | `17.4 → 4.6 cm` | `29 465 / 33 363` |
| `mid-still (225-228 s)` | `[-0.245, -0.020, +0.518]` | `2.01°` (`xyz=[-1.49, +1.34, +0.18]°`) | `18.6 → 9.5 cm` | `117 926 / 167 615` |
| `end-still (398-401 s)` | `[-0.185, +0.057, +0.535]` | `2.87°` (`xyz=[-2.23, +1.26, +1.28]°`) | `22.3 → 7.0 cm` | `70 853 / 84 426` |

On `Outdoor01`, Mid-360 sits roughly **15–18 cm behind** Avia (not 0.8 cm ahead)
and tilted **~2.9°** differently from `calibration.md`. Upstream M3DGR issue
`#24` reports the same stationary `avia → mid360` misalignment on `GNSS-denial01`.

### 2. Drift-free 2D turn-window lever arms and triangle closure

Over short turning windows (`3–8 s` with `> 25°` rotation, in horizontal level
Avia coordinates), slow global odometry drift cancels while a rigid lever arm
contributes `ΔR · p_lever`:

| Sensor pair | Windows | Level XY offset (m) | Turn 2D RMS (before → after) | Global SE(3) ATE RMS (raw → fitted vs `cal.md`) |
|---|---:|---:|---:|---:|
| `gnss − avia` | `135` | `[-0.224, -0.034]` (`cal.md`: `[-0.358, +0.086]`) | `0.221 → 0.068 m` | `0.238 → 0.130 m` (`cal.md`: `0.198 m`) |
| `gnss − mid360` | `137` | `[-0.068, -0.139]` | `0.152 → 0.050 m` | `0.168 → 0.129 m` (`cal.md`: `0.340 m`) |
| `avia − mid360` (direct, no GNSS) | `135` | `[+0.156, -0.096]` | `0.192 → 0.090 m` | — |
| Triangle closure `p(gnss−avia) − p(gnss−mid)` | — | `[-0.156, +0.105]` (vs direct `p_avia−p_mid`: `[-0.156, +0.096]`) | — | — |

Key observations:
- Static ICP (`start`: `[-0.153, +0.080]` m), direct turns (`[-0.156, +0.096]` m),
  and the GNSS triangle closure (`[-0.156, +0.105]` m) all agree to ~1–2 cm on
  Mid-360's horizontal offset relative to Avia.
- Once compensated by its empirical RTK lever arm, KISS-ICP Avia (`0.130 m` ATE)
  and Mid-360 (`0.129 m` ATE) have virtually identical global accuracy; ~11 cm of
  Avia's raw `0.238 m` ATE was lever-arm geometry rather than worse odometry.
- `[inferred]` The difference between `calibration.md`'s `[-0.358, +0.086]` m
  and the measured `[-0.224, -0.034]` m reflects a changed mount and/or which
  GNSS receiver (`C-RTK9Ps` vs `C-RTK2HP`, also asked in M3DGR issue `#27`) was
  calibrated.

### 3. Time sync vs the global lag illusion

- **ENU angular-rate cross-correlation** (unaffected by lever arms):
  - `odom` vs `mid360`: peak lag **`-10.0 ms`** (`r = 0.853`)
  - `mid360` vs `avia`: peak lag **`-10.0 ms`** (`r = 0.991`)
  - `odom` vs `avia`: peak lag **`-10.0 ms`** (`r = 0.858`)
- **Drift-free 5 s joint `(p_lever, ref_lag)` LS** (`1 016` windows):
  - `mid360`: `ref_lag = +8.6 ms` (`5 s RMS: 0.083 -> 0.066 m`)
  - `avia`: `ref_lag = +16.6 ms` (`5 s RMS: 0.100 -> 0.069 m`)
- **Naive global `dt` ATE sweep (`lever = 0`):** gives spurious minima at
  `+80 ms` (`0.155 m`) for Mid-360 and `+260 ms` (`0.121 m`) for Avia because
  on a nearly constant-speed (`~0.9 m/s`) out-and-back loop, an unmodelled
  along-track offset `L_x` mimics a time shift `dt ≈ -L_x / v`.

### 4. Dataset SHA-256 verification against official OneDrive link

A fresh download on 2026-12-06 from M3DGR's official OneDrive `Outdoor01.bag`
link produced SHA-256 `62f0d0b3f5098b5920d3c4125313daa031b176813b472b1e685b2f98c311de77` —
bit-for-bit identical to `data/raw/Outdoor01.bag`. The local file matches
M3DGR's live release; GitHub `checksums.txt` (`00a27080...`) is upstream-mismatched.

## Limitations and decision

- Vertical lever arm `z` is weakly observable on flat ground (hence `joint_5s`
  `z` estimates scatter to `+0.189 m` and `+0.730 m` and are not used).
- Per **D-019**, primary evaluation across all algorithms keeps
  `lever_arm_body_m = [0, 0, 0]` to avoid fitting evaluation parameters to
  `Outdoor01.txt`, while explicitly noting the ~10–13 cm sensor lever-arm floor
  and using straight-segment RPE for cross-sensor comparisons.
