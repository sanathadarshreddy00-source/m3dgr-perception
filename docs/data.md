# Data inventory: M3DGR Outdoor01

Every fact here is tagged with where it comes from:

- **[measured]**: read from the data by the scripts below.
- **[M3DGR]**: stated in the dataset's own documentation, not checked against
  the data.
- **[inferred]**: a conclusion drawn from measurements, with the reasoning
  given.
- **[unknown]**: not established yet.

## Files

| File | Size | SHA-256 |
|---|---|---|
| `data/raw/Outdoor01.bag` | 6 553 326 739 B | `62f0d0b3f5098b5920d3c4125313daa031b176813b472b1e685b2f98c311de77` |
| `data/raw/Outdoor01.txt` | 518 307 B | `e66e7cbb2054a6c120e10299a3cf110e2a4c69bc434e865bc8bc4ba9daac42aa` |

To check that the raw files are unchanged, run `cd data && sha256sum -c SHA256SUMS`.

### Official checksums [measured]

M3DGR publishes SHA-256 checksums in
[`checksums.txt`](https://github.com/sjtuyinjie/M3DGR/blob/main/checksums.txt),
added to its repository on 2025-11-29 (read on 2026-11-30). **The local bag
matches neither of its two Outdoor01 entries:**

| File | SHA-256 |
|---|---|
| `Standard\Outdoor01.bag` in `checksums.txt` | `00a270807bca336bc5191320b9d453cefef76507850286e91063bc726c3775c8` |
| `Standard\Outdoor01.orig.bag` in `checksums.txt` | `9d9f17bd40d3a2721a9780d0861147a19ed21fdeb3ce1686a8a059ea70cb7c0e` |
| local `data/raw/Outdoor01.bag` | `62f0d0b3f5098b5920d3c4125313daa031b176813b472b1e685b2f98c311de77` |

What does agree:
- The size. 6 553 326 739 B is 6.10 GiB, the size M3DGR lists for Outdoor01
  ("6.10g").
- The content reads completely: all 16 topics and 314 576 messages, with the
  rates and spans listed below. The reference trajectory matches the GNSS fix
  in the bag one to one.
- **[measured, 2026-12-06]** A fresh download from M3DGR's official OneDrive
  `Outdoor01.bag` link hashed to
  `62f0d0b3f5098b5920d3c4125313daa031b176813b472b1e685b2f98c311de77` — bit-for-bit
  identical to `data/raw/Outdoor01.bag`. The local bag therefore matches M3DGR's
  live OneDrive distribution; the mismatch is between the live file and GitHub
  `checksums.txt`. Until an independent `00a27080...` copy is seen, results are
  pinned to `data/SHA256SUMS`.

Source: the M3DGR dataset, <https://github.com/sjtuyinjie/M3DGR>. The
repository is MIT-licensed. Whether that license also covers the bags and
ground-truth files, which are hosted separately, is not stated. The data is
not redistributed here.

## How this was produced

```
uv run python scripts/inventory_bag.py data/raw/Outdoor01.bag outputs/inventory/bag.json
uv run python scripts/inventory_trajectory.py data/raw/Outdoor01.txt outputs/inventory/trajectory.json
MSYS_NO_PATHCONV=1 uv run python scripts/check_gt_source.py data/raw/Outdoor01.bag \
    data/raw/Outdoor01.txt /mavros/global_position/raw/fix outputs/inventory/gt_source.json
uv run python scripts/characterise_reference.py data/raw/Outdoor01.txt \
    data/raw/Outdoor01.bag outputs/inventory/reference_characterisation.json
```

`MSYS_NO_PATHCONV=1` is needed in Git Bash only. Without it, Git Bash rewrites
the topic name as if it were a file path.

The record time of every message was read. `header.stamp` statistics come from
a uniform sample of about 400 messages per topic, because deserialising every
LiDAR scan in pure Python is slow. The Livox scan details come from a sample of
11 scans per LiDAR.

## Bag overview [measured]

- Format: ROS 1 bag, 16 topics.
- Record time span: 1735888008.064 to 1735888419.631 (Unix seconds), so
  411.57 s. That is 2025-01-03, 07:06 to 07:13 UTC.
- The bag contains **no `/tf`, no `/tf_static` and no `CameraInfo` topic**. All
  calibration has to come from the M3DGR documentation.

## Topics [measured]

"Record − header" is the median of the time the recorder received a message
minus the message's own `header.stamp`. A positive value means the message
arrived after the time it claims.

| Topic | Type | Count | Rate (Hz) | Max gap (s) | `frame_id` | Record − header (median) |
|---|---|---:|---:|---:|---|---:|
| `/camera/color/image_raw/compressed` | `sensor_msgs/CompressedImage` | 12 338 | 29.98 | 0.050 | `camera_color_optical_frame` | 45 ms |
| `/camera/aligned_depth_to_color/image_raw/compressedDepth` | `sensor_msgs/CompressedImage` | 12 338 | 29.98 | 0.048 | `camera_color_optical_frame` | 43 ms |
| `/camera/imu` | `sensor_msgs/Imu` | 82 321 | 200.02 | 0.015 | `camera_imu_optical_frame` | 0.4 ms |
| `/cv_camera/image_raw/compressed` (Insta360 X4) | `sensor_msgs/CompressedImage` | 6 173 | 15.00 | 0.079 | `camera` | 23 ms |
| `/livox/avia/lidar` | `livox_ros_driver/CustomMsg` | 4 115 | 10.00 | 0.109 | `livox_frame` | 108 ms |
| `/livox/avia/imu` | `sensor_msgs/Imu` | 83 695 | 203.43 | 0.108 | `livox_frame` | 60 ms |
| `/livox/mid360/lidar` | `livox_ros_driver2/CustomMsg` | 4 116 | 10.00 | 0.111 | `livox_frame` | 100 ms |
| `/livox/mid360/imu` | `sensor_msgs/Imu` | 82 312 | 199.99 | 0.019 | `livox_frame` | 0.07 ms |
| `/odom` | `nav_msgs/Odometry` | 8 231 | 20.00 | 0.061 | `odom_combined` | 0.09 ms |
| `/mavros/global_position/raw/fix` | `sensor_msgs/NavSatFix` | 6 174 | 15.00 | 0.180 | `base_link` | 4 ms |
| `/ublox_driver/receiver_lla` | `sensor_msgs/NavSatFix` | 4 116 | 10.00 | 0.112 | (empty) | −17.9 s |
| `/ublox_driver/receiver_pvt` | `gnss_comm/GnssPVTSolnMsg` | 4 116 | 10.00 | 0.112 | no header | n/a |
| `/ublox_driver/range_meas` | `gnss_comm/GnssMeasMsg` | 4 115 | 10.00 | 0.104 | no header | n/a |
| `/ublox_driver/ephem` | `gnss_comm/GnssEphemMsg` | 215 | 0.54 | 15.7 | no header | n/a |
| `/ublox_driver/glo_ephem` | `gnss_comm/GnssGloEphemMsg` | 62 | 0.16 | 30.0 | no header | n/a |
| `/ublox_driver/iono_params` | `gnss_comm/StampedFloat64Array` | 139 | 0.38 | 30.0 | (empty) | 366 s |

### Timing observations

- **Image topics arrive 25–75 ms after their `header.stamp`.** [measured] Any
  synchronisation must use `header.stamp`, not record time.
- **LiDAR scans arrive about 100 ms after `header.stamp`.** [measured] Each scan
  covers about 100 ms (see below). [inferred] The stamp marks the *start* of the
  scan, and the message is published once the scan is complete.
- **No IMU reports orientation.** [measured] On all three IMU topics the
  orientation quaternion is `0 0 0 0`, in messages 0 and 5000 of each. Only
  angular velocity and linear acceleration are usable.
- **The Avia IMU is irregular.** [measured] Its mean rate is 203 Hz against a
  nominal 200 Hz, it has gaps of up to 108 ms, and messages arrive 4–110 ms after
  their stamp. The Mid-360 IMU and the camera IMU are regular.
- **The u-blox stamps are about 18 s ahead of record time.** [measured]
  [inferred] This matches GPS time, which has been 18 s ahead of UTC since 2017.
  These topics would need that offset removed before being compared with
  anything else.
- **Four topics share `frame_id = livox_frame`:** both LiDARs and both of their
  IMUs. [measured] Frames must therefore be assigned by topic, not by
  `frame_id`.

## Discrepancies with the M3DGR documentation

| Item | M3DGR says | Bag shows |
|---|---|---|
| D435i RGB rate | 15 Hz [M3DGR] | 29.98 Hz [measured] |
| RGB topic | `/camera/color/image_raw/compressed` [M3DGR] | same, but `calibration.md` labels the intrinsics `/camera/color/image_raw` |
| RTK receiver rate | 15 Hz [M3DGR] | topic at 15 Hz, but only about 5 Hz of unique positions (see below) [measured] |
| Livox message package | `livox_ros_driver` and/or `livox_ros_driver2` [M3DGR] | Avia uses `livox_ros_driver`, Mid-360 uses `livox_ros_driver2` [measured] |

## Reference trajectory: `Outdoor01.txt`

### Format [measured]

- 6 174 rows, each with 8 whitespace-separated columns:
  `t x y z qx qy qz qw`. This is TUM layout.
- Timestamps are in Unix seconds, written to microsecond precision.
- **Every row has the identity quaternion `0 0 0 1`.** The file holds **position
  only**; orientation is not provided.
  - Consequence: ATE on position is possible.
  - Consequence: rotational RPE against this file is not.
- Only 2 861 of the rows are unique. 1 646 positions appear three times, 21
  appear twice and 1 194 appear once. Repeated rows are exact duplicates,
  timestamp included.
- The unique positions are spaced 0.199 s apart (median), so about 5 Hz.
- Timestamps are not strictly increasing: a few rows are out of order by up to
  19 µs.
- Span: 411.41 s. Horizontal extent: x from −140.0 to 1.3 m, y from −29.9 to
  25.5 m. z stays within −0.05 to 0.68 m.
- Path length over the unique positions: 345.8 m.
- Largest step between consecutive unique positions: 0.23 m.

### Source [measured, then inferred]

The file is derived from `/mavros/global_position/raw/fix`:

- The fix topic has exactly 6 174 messages, and its `header.stamp` values match
  the file's timestamps one to one, within 0.6 µs (the file's rounding).
- The vertical coordinate equals the fix altitude minus the first altitude, to
  within 0.5 µm.
- Each horizontal distance from the first fix matches the file's distance from
  its first position to within 0.15 m (RMS 0.075 m). Distances from a common
  origin are unaffected by how the axes are oriented. The fix positions were
  converted to a local east/north grid for this comparison, using a flat-earth
  approximation.
- The axes line up directly: x ≈ east and y ≈ north. The fix and file extents
  agree to within 0.16 m.

**[inferred]** `Outdoor01.txt` is the RTK GNSS fix converted to a local
east-north-up frame with its origin at the first fix. Orientation was filled
with identity, and the fix stream's duplicate messages were kept.

**[unknown]**
- The projection that was used. The 0.15 m residual is larger than the error
  of the approximation used here, so their conversion differs slightly.
- Whether the positions are RTK *fixed* or *float* from a protocol flag alone:
  every message reports `status = 0` (`STATUS_FIX`), which does not distinguish
  the two. (Short-term scatter measured below matches the 0.8 cm RTK-fixed
  specification.)
- Slow global multipath bias, which cannot be separated from the data without an
  independent survey.
- Which of the two GNSS receivers the `calibration.md` GNSS → Avia offset
  (`[-0.358, 0.086, 0.429]` m) refers to.

### Characterisation: triplet structure and noise floor [measured]

Run with `scripts/characterise_reference.py`
(`outputs/inventory/reference_characterisation.json`):

- **Triplet structure and cleaning rule.** All 6 174 rows form **2 058 exact
  position triplets** (all 3 consecutive rows have identical `(x, y, z)`).
  Taking row 0 of each triplet yields 2 058 strictly increasing 5.00 Hz fixes
  (dt min 191.9 ms, median 200.0 ms, max 207.3 ms).
- **Origin of the 412 shifted timestamps and 135 backward steps.** Once per
  second (`412 / 2 058`), copies 2 and 3 of a triplet carry a `header.stamp`
  shifted forward by 2.1–6.0 ms (median 3.0 ms), and copy 3 can fall 1–19 µs
  before copy 2. Taking row 0 of each triplet removes both artifacts.
- **No stale-while-moving repeats.** Across the 2 058 triplets, only 1
  consecutive pair has identical `(x, y, z)` (at t = 6.80 s), when `/odom`
  speed is `0.0000` m/s.
- **Stationary noise floor.** Over the three `/odom`-verified stationary
  intervals (`linear < 0.005` m/s and `|angular.z| < 0.005` rad/s for ≥ 2 s):

  | Interval (s from start) | Fixes | Horiz RMS (max radius) | Vert std (peak-to-peak) |
  |---|---:|---:|---:|
  | 0.05 – 8.75 | 43 | 0.53 cm (1.22 cm) | 1.24 cm (5.50 cm) |
  | 388.55 – 400.10 | 58 | 0.61 cm (1.23 cm) | 1.05 cm (4.20 cm) |
  | 400.60 – 411.55 | 55 | 0.72 cm (1.39 cm) | 1.16 cm (5.00 cm) |

  This matches M3DGR's 0.8 cm horizontal and 1.5 cm vertical specification.
- **Whole-sequence smoothness.** Comparing each interior fix to the linear
  interpolation of its two neighbours gives horizontal midpoint residuals of
  0.73 cm (median), 1.73 cm (95th percentile) and 3.28 cm (max), and vertical
  residuals of 0.74 cm (median) and 4.40 cm (max). There are no sudden jumps or
  RTK-float excursions.
- **Quantization floor.** Smallest non-zero consecutive steps are 9.24 mm in x,
  11.09 mm in y (matching `1e-7` deg MAVLink lat/lon quantization) and 1 µm in z.
- **Why `/mavros/global_position/raw/fix` reports `cov = 0.25–1.69 m²`.** All
  values on the diagonal are exact squares of 0.1 increments (`0.5²` to `1.3²`)
  with `position_covariance_type = 1` (`COVARIANCE_TYPE_APPROXIMATED`).
  **[inferred]** This matches MAVROS's fallback of storing dimensionless
  HDOP² in `position_covariance` rather than variance in m², explaining the
  100× disagreement with the measured 0.5–0.7 cm scatter.
- **Practical resolution floor.** Short-term reference precision is ~1–2 cm
  horizontally. Differences between methods smaller than ~2 cm horizontally are
  within the reference's noise and quantization floor and are not reported as
  differences. Slow global multipath bias remains unmeasured.

## Livox LiDAR messages [measured]

Both message types have the same fields. Only the package name differs.

```
Header header
uint64 timebase      # time of the first point
uint32 point_num
uint8  lidar_id
uint8[3] rsvd
CustomPoint[] points # offset_time (uint32, ns from timebase), x, y, z (float32, m),
                     # reflectivity (uint8), tag (uint8), line (uint8)
```

| | Avia | Mid-360 |
|---|---|---|
| Points per scan (sample) | 24 000 | 19 968 – 20 160 |
| Laser lines | 6 (0–5) | 4 (0–3) |
| `offset_time` range | 0 – 99.84 ms | 0 – 101.3 ms |
| `timebase` | **LiDAR's own clock**, a constant ≈ 1 735 887 530.0225 s behind `header.stamp` (±200 ns over the sample) | equal to `header.stamp` (±200 ns) |

**Consequence:** each point's time should be computed as
`header.stamp + offset_time` for both LiDARs, never from `timebase`. That is
what scan deskewing needs. `m3dgr.io.livox` reads scans this way.

### Whole sequence

Every scan of both LiDARs, read from the raw bag with `m3dgr.io.livox`
(`scripts/measure_lidar_scans.py`, outputs in `outputs/lidar_stats/`).
[measured]

| | Avia | Mid-360 |
|---|---|---|
| Scans | 4 115 | 4 116 |
| Points per scan, placeholders included | 24 000 always | 19 776 – 20 256 |
| `(0, 0, 0)` placeholders, whole sequence | 58.7% | 63.7% |
| `(0, 0, 0)` placeholders, per scan | 27 – 77% | 37 – 75% |
| Scans with no real point | 0 | 0 |
| Interval between `header.stamp`s | 99.8 – 100.7 ms | 98.2 – 101.7 ms |
| `header.stamp` always increasing | yes | yes |
| Sweep length (largest `offset_time`) | 94.3 – 99.9 ms | 77.8 – 101.9 ms |
| Range of real points: min / median / max | 1.00 / 18.8 / 444 m | 0.098 / 3.8 / 100.0 m |
| Real points beyond 100 m | 5.7% | 0 (largest 99.998 m) |
| Real points within 0.3 m | 0 | **10.3%** |
| Real points within 1 m | 3 of 40.7 million | 10.5% |

**Points fixed relative to the sensor.** Points within 2 m were binned into
5 cm cells in the sensor frame, and cells filled in at least half of the scans
were kept. While the robot moves, only the robot itself and flat ground near it
stay fixed relative to the sensor. [measured] on every 10th scan; the
interpretation is [inferred]:

- **Mid-360, within 0.25 m:** 27 cells filled in every scan, 0.08–0.22 m from
  the sensor horizontally. This is the 10.3% of points within 0.3 m above:
  probably the sensor's own housing or mount.
- **Mid-360, 0.3–0.55 m:** 7 cells, up to 0.33 m above the sensor. Probably
  part of the robot.
- **Mid-360, 1.5–2 m:** 459 cells on one plane, `z = 0.530 x + 0.013 y − 0.935`
  in the sensor frame (RMS residual 0.015 m): the ground. The plane's slope
  means the **Mid-360 is tilted by about 28°** about its y axis, with its
  origin about 0.83 m above the ground. Its z axis is therefore not vertical.
- **Avia, 1.6–2 m ahead:** 67 cells, all at z = −0.375 m (5 cm cells): level
  ground about 0.35–0.40 m below the sensor. Nothing closer than 1 m.

**Sensor tilt, from the KISS-ICP trajectories** (experiments/2026-11-29_kiss-icp-baseline.md).
Each LiDAR's estimated path lies in a plane, as the reference does. The
plane's tilt from the sensor's z axis is 27.5° for the Mid-360, agreeing with
the ground plane above, and 4.0° for the Avia. [inferred] The Avia is mounted
about 4° off level: the tilt is 3.8°, 3.9° and 3.2° on each third of the
sequence, so it is not growing drift. The ground cells above cannot show it,
because 4° changes z by under 3 cm across the 1.6–2 m band, less than one
cell.

**Consequences for LiDAR odometry:**
- Points within about 1 m must be removed from the Mid-360. They move with the
  sensor, so ICP would read them as evidence of no motion. The ground beyond
  1.5 m is fixed in the world and is kept.
- Real-time decoding is tight. Decoding one scan with rosbags took 100 ms
  (Mid-360) and 114 ms (Avia) on average, bag reading included, and 240 ms at
  the 95th percentile. That is about the length of one sweep.

**ROS 2 conversion:** both `livox_ros_driver/CustomMsg` and
`livox_ros_driver2/CustomMsg` must be defined in the ROS 2 environment. The bag
stores their full definitions, so a converter can register both.

## ROS 2 copy [measured]

`data/interim/Outdoor01_ros2/` holds a ROS 2 bag in MCAP format (6.7 GB),
converted from the raw bag (D-011). To produce and verify it, run
`bash scripts/convert_bag.sh`. The script also writes `PROVENANCE.json` next to
the bag.

**Conversion mode.** rosbags-convert has two modes:
- the default, which copies the message definitions stored in the bag;
- `--dst-typestore ros2_jazzy`, which upgrades types to Jazzy and is marked
  experimental.

A trial on four topics (`/odom`, `/camera/imu`, the GNSS fix and the Avia
LiDAR) produced identical results in both modes. Both stored ROS 2-style headers
without `seq`. The default mode is used.

**Verification** (`scripts/verify_conversion.py`), passed on all 16 topics:
1. Message type, count and the full sequence of record timestamps are identical
   to the raw bag, for every message.
2. Field values are identical on 52–70 sampled messages per topic, first and
   last included. Floats are compared exactly.
3. The first 2 messages of every topic whose type ROS 2 has installed (11
   topics, both Livox LiDARs included), decoded by ROS 2 inside the container,
   are identical to the raw bag. A negative test confirmed that a 1e-6 change in
   one point coordinate is detected.

Two differences are intended and excluded from the comparison:
- `header.seq` is dropped, because ROS 2 headers have no sequence counter.
  Order and timing are covered by check 1.
- Constants listed next to fields by rosbags are ignored. They belong to the
  type definition and are not message data.

**Not playable in ROS 2:** the five raw u-blox topics that use `gnss_comm` types
(`receiver_pvt`, `range_meas`, `ephem`, `glo_ephem`, `iono_params`). They are
converted and pass checks 1 and 2, but the `gnss_comm` messages are not built
in the ROS 2 workspace. No goal uses raw GNSS measurements, and `gnss_comm` is
GPL-3.0. `/ublox_driver/receiver_lla` uses a standard type and does play.

**Observation, from 2 scans only:** in the first two scans of each LiDAR, about
68% of the points are exactly `(0, 0, 0)`: 69.5% and 68.1% for the Avia, 67.4%
and 68.0% for the Mid-360. [inferred] These are probably placeholder points for
missing returns. Over the whole sequence the share is 58.7% (Avia) and 63.7%
(Mid-360); see "Livox LiDAR messages, Whole sequence".

## Calibration [M3DGR]

Source: <https://github.com/sjtuyinjie/M3DGR/blob/main/calibration.md>. Its
convention is `p_target = R · p_source + T`, with T in metres. In this
project's notation (conventions rule 6) that is `T_target_source`.

Available:
- `camera` → `camera_imu`
- `camera` → `avia`
- `camera` → `mid360`
- `camera_imu` → `avia`
- `camera_imu` → `mid360`
- `avia` → `mid360`
- `avia` → `avia_imu` and `mid360` → `mid360_imu` (both translation only)
- GNSS antenna → `avia` (translation only)
- wheel odometry → `camera_imu`
- D435i RGB intrinsics: pinhole, 640 × 480, zero distortion
- Allan-variance noise parameters for the Avia and Mid-360 IMUs

Not available:
- Intrinsics for the Insta360 X4.
- How the D435i depth is aligned. It is published already aligned to the
  colour frame.

The values have not been copied here. They will go into `configs/`, read
directly from `calibration.md` and checked, when the first stage that needs
them is built.

[unknown] Frame names in `calibration.md` (`camera`, `avia`, …) do not match
the bag's `frame_id` values (`camera_color_optical_frame`, `livox_frame`, …).
Whether `camera` means the colour optical frame still needs to be confirmed.

### Verified extrinsic discrepancies [measured]

Run with `scripts/diagnose_lever_arm.py`
(`outputs/diagnostics/lever_arm_diagnostics.json`, full write-up in
`experiments/2026-12-06_lever-arm-and-extrinsics.md`):

- **`avia → mid360` (`calibration.md` §1.7):** Static point-cloud ICP across
  the three stopped intervals (`2–5 s`, `225–228 s`, `398–401 s`, 5 cm voxels)
  measures `p_avia(mid360) = [-0.153, +0.080, +0.533]` m (start) and
  `[-0.185, +0.057, +0.535]` m (end) with a **2.9°** rotation difference vs
  `calibration.md` (`[+0.008, +0.048, +0.503]` m), reducing median cloud-to-cloud
  error from `17.4–22.3 cm` to `4.6–7.0 cm`. Upstream M3DGR issue `#24` reports
  the same stationary `avia → mid360` misalignment on `GNSS-denial01`.
- **GNSS lever arm in level Avia coordinates:** Drift-free 2D turn-window
  least squares (`> 25°` heading change over 3–8 s) recovers
  `gnss − avia = [-0.224, -0.034]` m (vs `[-0.358, +0.086]` m in
  `calibration.md`; M3DGR issue `#27` notes the ambiguity between `C-RTK9Ps` and
  `C-RTK2HP`) and `gnss − mid360 = [-0.068, -0.139]` m. Their difference
  (`avia − mid360 = [+0.156, -0.105]` m) closes the triangle with direct
  `avia − mid360` turns (`[+0.156, -0.096]` m) and static ICP.
- **Time sync:** ENU angular-rate cross-correlation shows `/odom`, Mid-360, and
  Avia are aligned within `±10 ms` (`r = 0.853–0.991`), and 5 s joint
  `(lever, dt)` LS estimates `ref_lag = +8.6 ms` (Mid-360) and `+16.6 ms`
  (Avia).

## Open questions

1. Slow global GNSS bias and unrecorded RTK fix flag for Outdoor01: short-term
   precision is measured at ~1–2 cm horizontally (see "Characterisation"), while
   any slow multipath offset remains unknown without an independent survey.
2. Horizontal RTK lever arm is now measured (`gnss − avia ≈ [-0.224, -0.034]` m,
   `gnss − mid360 ≈ [-0.068, -0.139]` m in level Avia axes), whereas the vertical
   component and which physical receiver `calibration.md` §1.7 measured remain
   unconfirmed without rig CAD/photos. Per **D-019**, baseline evaluations keep
   `lever_arm_body_m = [0, 0, 0]` to avoid fitting to `Outdoor01.txt`.
3. The timestamp of each row is the fix time. Joint 5 s motion-window fits
   bound `Outdoor01.txt` lag relative to the LiDARs at ~9–17 ms (no 100+ ms lag).
4. How the D435i colour frame relates to the `camera` frame in `calibration.md`.
5. Content of the omnidirectional (Insta360 X4) images: format, and whether
   they are equirectangular or dual-fisheye.
6. Resolved for local integrity: `data/raw/Outdoor01.bag` matches M3DGR's live
   official OneDrive release bit-for-bit (`62f0d0b3...c311de77`). Why upstream
   GitHub `checksums.txt` still lists `00a27080...` remains unknown upstream.
