# KISS-ICP baseline evaluation (Mid-360 and Avia)

**Date:** 2026-12-06 · **Code:** `99c7a84` + `feat/evaluation-pipeline`
(working tree uncommitted when run; rerun after merge for a tagged clean
record) · **Stage:** goal 1, trajectory evaluation (D-018)

## Question

What are the position ATE, distance-windowed RPE (10 m and 50 m), and
straight / turning / stationary ATE breakdowns of the baseline KISS-ICP runs
against the cleaned `Outdoor01.txt` reference? Do our evaluation metrics agree
with `evo`, and how does the unconfirmed `calibration.md` GNSS lever arm
behave on both LiDARs?

## Setup

- **Estimates (from [2026-11-29 baseline](2026-11-29_kiss-icp-baseline.md)):**
  - Mid-360: `outputs/kiss_icp/mid360_20261129T103930Z_aace908/trajectory.tum`
    (4 116 poses, 10 Hz)
  - Avia: `outputs/kiss_icp/avia_20261129T105210Z_aace908/trajectory.tum`
    (4 115 poses, 10 Hz)
- **Reference:** `data/raw/Outdoor01.txt` (SHA-256 `e66e7cbb...daac42aa`),
  cleaned by taking row 0 of each exact triplet (`6 174` raw rows → `2 058`
  strictly increasing 5 Hz fixes; short-term horizontal precision ~1–2 cm,
  [docs/data.md](../docs/data.md)).
- **Segments:** from `/odom` in `data/raw/Outdoor01.bag` (`62f0d0b3...c311de77`):
  `stationary` (`v < 0.05 m/s`), `turning` (`v >= 0.05 m/s` and
  `|ω_z| >= 0.10 rad/s`), `straight` (remaining moving samples).
- **Alignment:** rigid `SE(3)` Umeyama alignment (`with_scale: false`),
  `lever_arm_body_m: [0, 0, 0]` (see lever-arm note below).
- **Configs & runs (outputs are under `outputs/evaluation/`, not in git):**
  - `configs/evaluation/kiss_icp_mid360.yaml` →
    `kiss_icp_mid360_20261206T093442Z_99c7a84`
  - `configs/evaluation/kiss_icp_avia.yaml` →
    `kiss_icp_avia_20261206T093455Z_99c7a84`
  - Comparison figure: `outputs/evaluation/kiss_icp_comparison.png`

## Verification against `evo` [measured]

`tests/test_evo_agreement.py` checks our core implementation against `evo` 1.38.3
on synthetic trajectories:
- `umeyama_align` (`SE(3)` and `Sim(3)`): agrees on `R`, `t`, `scale` to `1e-12`.
- `compute_ate`: agrees on per-sample errors and `mean`, `median`, `rms`, `max`
  to `1e-12`.
- `compute_rpe_distance` (10 m and 50 m): agrees to `1e-12` on uniform 1 m steps
  when `evo`'s `rel_delta_tol` is tightened (`1e-2`); by default `evo` uses a
  10% window tolerance (`rel_delta_tol=0.1`) and closest-index matching.

## Results [measured]

Both runs matched **2 057** of 2 058 reference fixes (`1` dropped outside the
estimate span).

### Whole-sequence ATE and RPE (`SE(3)`)

| Metric | Mid-360 (mean / median / RMS / max) | Avia (mean / median / RMS / max) |
|---|---|---|
| **ATE** (n = 2 057) | 0.159 / 0.155 / **0.168** / 0.370 m | 0.231 / 0.234 / **0.238** / 0.457 m |
| **RPE 10 m** (n = 1 893) | 0.098 / 0.084 / **0.115** / 0.372 m | 0.111 / 0.085 / **0.139** / 0.461 m |
| **RPE 50 m** (n = 1 674) | 0.221 / 0.212 / **0.248** / 0.489 m | 0.280 / 0.283 / **0.313** / 0.642 m |

### ATE by motion segment

| Segment | Count (share) | Mid-360 (median / RMS / max) | Avia (median / RMS / max) |
|---|---:|---|---|
| **Stationary** | 164 (8.0%) | 0.155 / **0.157** / 0.218 m | 0.163 / **0.219** / 0.370 m |
| **Straight** | 1 302 (63.3%) | 0.153 / **0.163** / 0.363 m | 0.237 / **0.241** / 0.457 m |
| **Turning** | 591 (28.7%) | 0.165 / **0.181** / 0.370 m | 0.232 / **0.236** / 0.424 m |

## Observations

- **Mid-360 beats Avia by 7 cm on ATE RMS (0.168 m vs 0.238 m)** and on both
  RPE windows (0.115 vs 0.139 m at 10 m; 0.248 vs 0.313 m at 50 m). Both exceed
  the ~0.02 m horizontal reference noise floor, so the difference is real.
- **Stationary ATE is ~0.16 m (Mid-360) and ~0.22 m (Avia) even while the
  robot is still.** Global `SE(3)` alignment spreads drift from the middle of
  the 346 m loop (peak 0.370 m around `t = 220 s` at the far west turn for
  Mid-360) across the whole run, shifting the start and end positions slightly.
- **RPE at 10 m vs 50 m grows sub-linearly (~2.2× over 5× distance):**
  Mid-360 goes from 0.115 m (10 m) to 0.248 m (50 m); Avia goes from 0.139 m to
  0.313 m. Random errors cancel partly while heading/scale drift builds up over
  50 m stretches.
- **Mid-360 vs Avia in turns:** Mid-360 ATE rises slightly in turns (0.163 m
  straight → 0.181 m turning), whereas Avia is nearly flat across straights and
  turns (0.241 m vs 0.236 m). Note that without a lever-arm correction, turns
  still mix sensor error with the physical antenna-to-LiDAR offset.

## Open finding: lever arm and along-track time lag [measured, unexplained]

Before fixing `lever_arm_body_m: [0, 0, 0]` in the baseline configs, an
exploratory sweep tested the `calibration.md` `GNSS → avia` translation
(`[-0.358, 0.086, 0.429] m`, chained to `[-0.2735, 0.0241, -0.2552] m` in
`mid360`) and a timestamp shift sweep (`±500 ms`):

| Test | Mid-360 ATE RMS | Avia ATE RMS |
|---|---:|---:|
| Zero lever arm, 0 ms shift | **0.168 m** | 0.238 m |
| With `calibration.md` lever arm, 0 ms shift | 0.340 m | **0.198 m** |
| Zero lever arm, best time shift | 0.156 m (`+100 ms`) | 0.121 m (`+250 ms`) |
| With `calibration.md` lever arm, best time shift | 0.211 m (`-300 ms`) | 0.141 m (`-200 ms`) |

Why the `calibration.md` offset helps Avia slightly at 0 ms but doubles
Mid-360's error (and worsens both once time shift is removed) is **not yet
explained**. Candidates are which of the two GNSS antennas `calibration.md`
measures, an unmeasured time offset between the LiDAR and MAVROS fix stamps, or
KISS-ICP's 7–9% path-length excess. Left at zero in the baseline evaluation
rather than tuning an unconfirmed offset.

## Plots generated (local `outputs/evaluation/`)

- `kiss_icp_comparison.png` — Mid-360 vs Avia ATE over time and summary bars
- `<run>/plots/trajectory_xy.png` — aligned top-down path and spatial ATE map
- `<run>/plots/ate_over_time.png` — ATE over time coloured by motion segment
- `<run>/plots/error_breakdown.png` — segment bar chart and 10 m / 50 m RPE CDFs
