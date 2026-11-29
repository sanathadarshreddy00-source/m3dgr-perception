"""Tests for m3dgr.pipelines.lidar_odometry.

The end-to-end tests simulate a LiDAR in a closed box. It stands still, then
accelerates smoothly to a constant velocity while turning. Every point is a ray
cast at its own capture time, so each scan is skewed by the motion exactly as a
real sweep is.

The scene is designed around two properties of KISS-ICP:
- A robot moving in the first scan gives a smeared first map (there is no
  motion estimate to deskew it with) and a constant offset of about half a
  sweep afterwards. The simulated robot therefore starts at rest.
- Under constant velocity, shifting every stamp by one sweep leaves relative
  motion unchanged, so the stamp convention is only measurable while the speed
  changes. Hence the acceleration.

Tolerances were measured, not assumed: over seeds 0-4 the RMS position error
was 1.3-2.4 cm, the largest 2.5-4.8 cm and the largest rotation error
0.22-0.59 deg, against 7.5-10.5 cm RMS when poses are stamped at scan start.
Seed 0 is the worst of the five.
"""

from __future__ import annotations

from typing import Any

import numpy as np
import pytest
from conftest import REPO
from kiss_icp.config import KISSConfig
from numpy.typing import NDArray
from pydantic import ValidationError
from scipy.spatial.transform import Rotation

from m3dgr.core.types import LidarScan, Trajectory
from m3dgr.io.config import load_yaml
from m3dgr.pipelines.lidar_odometry import KissIcpParams, OdometryConfig, run_kiss_icp

BOX_MIN = np.array([-10.0, -6.0, -1.5])  # m, walls of the simulated room
BOX_MAX = np.array([10.0, 6.0, 3.0])
VELOCITY = np.array([1.0, 0.3, 0.0])  # m/s, in the world frame, once at speed
YAW_RATE = 0.2  # rad/s, once at speed
START_S = 0.5  # at rest until then
RAMP_S = 1.0  # then constant acceleration for this long
SCAN_PERIOD_S = 0.1
POINTS_PER_SCAN = 20_000  # about a Mid-360 scan, placeholders included
N_SCANS = 40


def progress(t: NDArray[np.float64]) -> NDArray[np.float64]:
    """How far along the motion is at time ``t``, in seconds of full speed."""
    u = np.clip(t - START_S, 0.0, None)
    return np.where(u < RAMP_S, u**2 / (2 * RAMP_S), u - RAMP_S / 2)


def sensor_pose(t: float) -> NDArray[np.float64]:
    """True ``T_world_sensor`` at time ``t`` in seconds."""
    s = float(progress(np.array(t)))
    T = np.eye(4)
    T[:3, :3] = Rotation.from_euler("z", YAW_RATE * s).as_matrix()
    T[:3, 3] = VELOCITY * s
    return T


def simulate_scan(k: int, rng: np.random.Generator) -> LidarScan:
    """Scan ``k``: rays in random directions, each cast at its own time."""
    t = k * SCAN_PERIOD_S + np.sort(rng.uniform(0.0, SCAN_PERIOD_S, POINTS_PER_SCAN))
    directions = rng.normal(size=(POINTS_PER_SCAN, 3))
    directions /= np.linalg.norm(directions, axis=1, keepdims=True)
    # Sensor pose at each point's own time (the same motion as sensor_pose).
    s = progress(t)[:, None]
    R = Rotation.from_euler("z", YAW_RATE * s).as_matrix()
    origin = VELOCITY * s
    d = np.einsum("nij,nj->ni", R, directions)
    # Distance along each ray to the first wall, from inside the box.
    with np.errstate(divide="ignore"):
        hit = np.where(d > 0, (BOX_MAX - origin) / d, (BOX_MIN - origin) / d)
    r = np.where(np.isfinite(hit) & (hit > 0), hit, np.inf).min(axis=1)
    points = directions * r[:, None]  # in the sensor frame at each point's time
    t_ns = np.round(t * 1e9).astype(np.int64)
    return LidarScan(stamp_ns=k * 100_000_000, frame="sim", points=points, point_time_ns=t_ns)


def params(**data: Any) -> KissIcpParams:
    raw: dict[str, Any] = {
        "data": {"max_range": 100.0, "min_range": 0.5, "deskew": True, **data},
        "mapping": {"voxel_size": 0.5, "max_points_per_voxel": 20},
        "registration": {
            "max_num_iterations": 500,
            "convergence_criterion": 0.0001,
            "max_num_threads": 1,
        },
        "adaptive_threshold": {
            "fixed_threshold": None,
            "initial_threshold": 2.0,
            "min_motion_th": 0.1,
        },
    }
    return KissIcpParams.model_validate(raw)


@pytest.fixture(scope="module")
def simulated() -> tuple[list[LidarScan], Trajectory, Any]:
    rng = np.random.default_rng(0)
    scans = [simulate_scan(k, rng) for k in range(N_SCANS)]
    trajectory, stats = run_kiss_icp(scans, params(), world_frame="odom")
    return scans, trajectory, stats


def expected_poses(stamps_ns: NDArray[np.int64]) -> NDArray[np.float64]:
    """True sensor poses at the given times, relative to the first one."""
    T0_inv = np.linalg.inv(sensor_pose(stamps_ns[0] / 1e9))
    return np.stack([T0_inv @ sensor_pose(s / 1e9) for s in stamps_ns])


def errors(
    estimated: NDArray[np.float64], truth: NDArray[np.float64]
) -> tuple[float, float, float]:
    """RMS and largest position error (m), and largest rotation error (rad)."""
    dp = np.linalg.norm(estimated[:, :3, 3] - truth[:, :3, 3], axis=1)
    dR = np.einsum("nji,njk->nik", estimated[:, :3, :3], truth[:, :3, :3])
    angle = np.linalg.norm(Rotation.from_matrix(dR).as_rotvec(), axis=1)
    return float(np.sqrt((dp**2).mean())), float(dp.max()), float(angle.max())


def test_poses_are_stamped_at_the_last_point(simulated: Any) -> None:
    scans, trajectory, _ = simulated
    assert trajectory.world_frame == "odom" and trajectory.body_frame == "sim"
    np.testing.assert_array_equal(
        trajectory.stamps_ns, [scan.point_time_ns.max() for scan in scans]
    )
    np.testing.assert_array_equal(trajectory.T_world_body[0], np.eye(4))


def test_recovers_known_motion(simulated: Any) -> None:
    _, trajectory, _ = simulated
    truth = expected_poses(trajectory.stamps_ns)
    assert np.linalg.norm(truth[-1, :3, 3]) > 3.0  # the robot really moved
    rms, worst, angle = errors(trajectory.T_world_body, truth)
    assert rms < 0.035, f"RMS position error {rms:.4f} m"
    assert worst < 0.07, f"largest position error {worst:.4f} m"
    assert angle < np.deg2rad(1.0), f"largest rotation error {np.rad2deg(angle):.3f} deg"


def test_stamping_at_scan_start_would_be_worse(simulated: Any) -> None:
    # The same poses, read as if they belonged to header.stamp.
    scans, trajectory, _ = simulated
    starts = np.array([scan.stamp_ns for scan in scans], dtype=np.int64)
    rms_start, _, _ = errors(trajectory.T_world_body, expected_poses(starts))
    rms_end, _, _ = errors(trajectory.T_world_body, expected_poses(trajectory.stamps_ns))
    assert rms_start > 2 * rms_end, f"start {rms_start:.4f} m vs end {rms_end:.4f} m"


def test_stats_count_points(simulated: Any) -> None:
    _, _, stats = simulated
    assert len(stats) == N_SCANS
    for s in stats:
        assert s.n_input == POINTS_PER_SCAN
        assert 0 < s.n_registration <= s.n_after_range_filter <= s.n_input


def test_empty_scan_fails() -> None:
    empty = LidarScan(0, "sim", np.zeros((0, 3)), np.zeros(0, dtype=np.int64))
    with pytest.raises(ValueError, match="no points"):
        run_kiss_icp([empty], params(), world_frame="odom")


def test_mixed_frames_fail() -> None:
    rng = np.random.default_rng(1)
    a, b = simulate_scan(0, rng), simulate_scan(1, rng)
    b = LidarScan(b.stamp_ns, "other", b.points, b.point_time_ns)
    with pytest.raises(ValueError, match="differs"):
        run_kiss_icp([a, b], params(), world_frame="odom")


# --- config ------------------------------------------------------------------


@pytest.mark.parametrize("name", ["mid360", "avia"])
def test_shipped_configs_are_valid(name: str) -> None:
    config = OdometryConfig.model_validate(
        load_yaml(REPO / "configs" / "kiss_icp" / f"{name}.yaml")
    )
    assert config.frame == name
    assert config.kiss_icp.data.min_range == 1.0 and config.kiss_icp.data.max_range == 100.0


def test_unknown_key_fails() -> None:
    with pytest.raises(ValidationError, match="min_rnage"):
        params(min_rnage=1.0)


def test_missing_key_fails() -> None:
    raw = params().model_dump()
    del raw["mapping"]["voxel_size"]
    with pytest.raises(ValidationError, match="voxel_size"):
        KissIcpParams.model_validate(raw)


def test_deskew_off_fails() -> None:
    with pytest.raises(ValidationError, match="deskew"):
        params(deskew=False)


def test_min_range_not_below_max_range_fails() -> None:
    with pytest.raises(ValidationError, match="min_range must be smaller"):
        params(min_range=100.0)


def test_environment_cannot_override(monkeypatch: pytest.MonkeyPatch) -> None:
    monkeypatch.setenv("KISS_ICP_DATA", '{"max_range": 5.0, "min_range": 0.0, "deskew": false}')
    assert KISSConfig().data.max_range == 5.0  # the variable works when a section is left out
    kiss = params().to_kiss_config()
    assert kiss.data.max_range == 100.0 and kiss.data.deskew is True
    assert kiss.mapping.voxel_size == 0.5
