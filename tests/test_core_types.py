"""Tests for the validation in m3dgr.core.types."""

from __future__ import annotations

from typing import Any

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from m3dgr.core.types import LidarScan, Trajectory


def make_trajectory(**overrides: Any) -> Trajectory:
    n = 3
    T = np.tile(np.eye(4), (n, 1, 1))
    T[:, :3, :3] = Rotation.from_euler("z", np.array([[0.0], [0.5], [1.0]])).as_matrix()
    T[:, :3, 3] = np.arange(3 * n, dtype=np.float64).reshape(n, 3)
    fields: dict[str, Any] = {
        "stamps_ns": np.array([10, 20, 30], dtype=np.int64),
        "T_world_body": T,
        "world_frame": "odom",
        "body_frame": "mid360",
    }
    fields.update(overrides)
    return Trajectory(**fields)


def test_valid_trajectory() -> None:
    assert len(make_trajectory()) == 3


@pytest.mark.parametrize(
    ("overrides", "message"),
    [
        ({"stamps_ns": np.array([10, 20, 30], dtype=np.float64)}, "stamps_ns must be int64"),
        ({"stamps_ns": np.array([10, 20, 20], dtype=np.int64)}, "strictly increasing"),
        ({"stamps_ns": np.array([10, 30, 20], dtype=np.int64)}, "strictly increasing"),
        ({"world_frame": ""}, "frame names"),
    ],
)
def test_trajectory_rejects_bad_stamps_and_frames(overrides: Any, message: str) -> None:
    with pytest.raises(ValueError, match=message):
        make_trajectory(**overrides)


def test_trajectory_rejects_scaled_rotation() -> None:
    T = make_trajectory().T_world_body.copy()
    T[1, :3, :3] *= 1.001  # a unit mistake, not a rotation
    with pytest.raises(ValueError, match="orthonormal"):
        make_trajectory(T_world_body=T)


def test_trajectory_rejects_reflection() -> None:
    T = make_trajectory().T_world_body.copy()
    T[0, :3, 2] *= -1.0  # orthonormal, but determinant -1
    with pytest.raises(ValueError, match="determinant"):
        make_trajectory(T_world_body=T)


def test_trajectory_rejects_bad_last_row() -> None:
    T = make_trajectory().T_world_body.copy()
    T[2, 3, 0] = 1.0
    with pytest.raises(ValueError, match="last row"):
        make_trajectory(T_world_body=T)


def test_trajectory_rejects_wrong_count() -> None:
    T = make_trajectory().T_world_body[:2].copy()
    with pytest.raises(ValueError, match=r"\(3, 4, 4\)"):
        make_trajectory(T_world_body=T)


def scan(**overrides: Any) -> LidarScan:
    fields: dict[str, Any] = {
        "stamp_ns": 5,
        "frame": "mid360",
        "points": np.zeros((2, 3)),
        "point_time_ns": np.array([5, 6], dtype=np.int64),
    }
    fields.update(overrides)
    return LidarScan(**fields)


def test_valid_scan() -> None:
    assert scan().points.shape == (2, 3)


@pytest.mark.parametrize(
    ("overrides", "message"),
    [
        ({"points": np.zeros((2, 3), dtype=np.float32)}, "points must be float64"),
        ({"points": np.zeros((2, 2))}, "points must be float64"),
        ({"point_time_ns": np.array([5], dtype=np.int64)}, "point_time_ns must be int64"),
        ({"point_time_ns": np.array([5.0, 6.0])}, "point_time_ns must be int64"),
        ({"points": np.array([[0.0, 0.0, np.nan], [0.0, 0.0, 0.0]])}, "finite"),
        ({"frame": ""}, "frame"),
    ],
)
def test_scan_rejects_bad_input(overrides: Any, message: str) -> None:
    with pytest.raises(ValueError, match=message):
        scan(**overrides)
