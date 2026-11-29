"""Tests for m3dgr.io.tum."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from m3dgr.core.types import Trajectory
from m3dgr.io.tum import format_stamp_ns, write_tum


@pytest.mark.parametrize(
    ("stamp_ns", "text"),
    [
        (0, "0.000000000"),
        (5, "0.000000005"),
        (1_000_000_000, "1.000000000"),
        # Exact; float64 seconds would round this to ...123456717.
        (1_735_900_000_123_456_789, "1735900000.123456789"),
    ],
)
def test_format_stamp_ns_is_exact(stamp_ns: int, text: str) -> None:
    assert format_stamp_ns(stamp_ns) == text


def test_format_stamp_ns_rejects_negative() -> None:
    with pytest.raises(ValueError, match="negative"):
        format_stamp_ns(-1)


def test_write_tum(tmp_path: Path) -> None:
    yaw = 0.3
    T = np.tile(np.eye(4), (2, 1, 1))
    T[1, :3, :3] = Rotation.from_euler("z", yaw).as_matrix()
    T[1, :3, 3] = [1.5, -2.0, 0.1]
    traj = Trajectory(
        stamps_ns=np.array([1_735_900_000_000_000_001, 1_735_900_000_100_000_000], dtype=np.int64),
        T_world_body=T,
        world_frame="odom",
        body_frame="mid360",
    )
    path = tmp_path / "traj.tum"
    write_tum(traj, path)

    raw = path.read_bytes()
    assert b"\r\n" not in raw  # same bytes on every OS
    lines = raw.decode().splitlines()
    assert lines[0] == "# T_odom_mid360: t[s] x y z qx qy qz qw [m]"
    first, second = (line.split() for line in lines[1:])
    assert first == ["1735900000.000000001", "0.0", "0.0", "0.0", "0.0", "0.0", "0.0", "1.0"]
    assert second[0] == "1735900000.100000000"
    # Values read back exactly, and the quaternion is (x, y, z, w) for a yaw.
    values = [float(v) for v in second[1:]]
    assert values[:3] == [1.5, -2.0, 0.1]
    np.testing.assert_allclose(values[3:], [0.0, 0.0, np.sin(yaw / 2), np.cos(yaw / 2)], atol=1e-15)
