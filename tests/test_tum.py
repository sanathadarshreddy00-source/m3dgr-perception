"""Tests for m3dgr.io.tum."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from m3dgr.core.types import Trajectory
from m3dgr.io.tum import (
    format_stamp_ns,
    parse_stamp_ns,
    read_reference_triplets,
    read_tum,
    write_tum,
)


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


@pytest.mark.parametrize(
    ("text", "stamp_ns"),
    [("0", 0), ("1.5", 1_500_000_000), ("1735900000.123456789", 1_735_900_000_123_456_789)],
)
def test_parse_stamp_ns_is_exact(text: str, stamp_ns: int) -> None:
    assert parse_stamp_ns(text) == stamp_ns


@pytest.mark.parametrize("text", ["-1.0", "1e9", "1.0000000001", "abc", ""])
def test_parse_stamp_ns_rejects(text: str) -> None:
    with pytest.raises(ValueError, match="decimal seconds"):
        parse_stamp_ns(text)


def random_trajectory(n: int = 50) -> Trajectory:
    rng = np.random.default_rng(3)
    T = np.tile(np.eye(4), (n, 1, 1))
    T[:, :3, :3] = Rotation.random(n, rng=rng).as_matrix()
    T[:, :3, 3] = rng.normal(scale=100.0, size=(n, 3))
    stamps = 1_735_900_000_000_000_000 + np.cumsum(rng.integers(1, 10**8, n))
    return Trajectory(stamps.astype(np.int64), T, "odom", "mid360")


def test_read_tum_round_trip(tmp_path: Path) -> None:
    traj = random_trajectory()
    write_tum(traj, tmp_path / "t.tum")
    back = read_tum(tmp_path / "t.tum", "odom", "mid360")
    np.testing.assert_array_equal(back.stamps_ns, traj.stamps_ns)  # exact
    np.testing.assert_array_equal(back.T_world_body[:, :3, 3], traj.T_world_body[:, :3, 3])
    # Rotations pass through a quaternion: equal to float precision.
    np.testing.assert_allclose(back.T_world_body, traj.T_world_body, atol=1e-14)


def test_read_tum_rejects_other_frames(tmp_path: Path) -> None:
    write_tum(random_trajectory(), tmp_path / "t.tum")
    with pytest.raises(ValueError, match="does not name T_world_avia"):
        read_tum(tmp_path / "t.tum", "world", "avia")


def test_read_tum_rejects_short_line(tmp_path: Path) -> None:
    (tmp_path / "t.tum").write_text("1.0 0 0 0 0 0 0\n")
    with pytest.raises(ValueError, match="expected 8 values"):
        read_tum(tmp_path / "t.tum", "odom", "mid360")


def test_read_tum_rejects_unsorted(tmp_path: Path) -> None:
    (tmp_path / "t.tum").write_text("2.0 0 0 0 0 0 0 1\n1.0 0 0 0 0 0 0 1\n")
    with pytest.raises(ValueError, match="strictly increasing"):
        read_tum(tmp_path / "t.tum", "odom", "mid360")


def test_read_reference_triplets_collapses_shifted_triplets(tmp_path: Path) -> None:
    path = tmp_path / "ref.txt"
    path.write_text(
        "\n".join(
            [
                "10.000000 0.0 0.0 0.0 0 0 0 1",
                "10.000000 0.0 0.0 0.0 0 0 0 1",
                "10.000000 0.0 0.0 0.0 0 0 0 1",
                "10.200000 0.2 0.1 -0.05 0 0 0 1",
                "10.203005 0.2 0.1 -0.05 0 0 0 1",
                "10.203000 0.2 0.1 -0.05 0 0 0 1",
            ]
        )
        + "\n"
    )
    traj, raw_rows = read_reference_triplets(path)
    assert raw_rows == 6
    assert len(traj) == 2
    assert traj.world_frame == "enu"
    assert traj.body_frame == "gnss"
    np.testing.assert_array_equal(traj.stamps_ns, [10_000_000_000, 10_200_000_000])
    np.testing.assert_allclose(traj.T_world_body[:, :3, 3], [[0.0, 0.0, 0.0], [0.2, 0.1, -0.05]])


def test_read_reference_triplets_rejects_invalid_triplets(tmp_path: Path) -> None:
    bad_len = tmp_path / "bad_len.txt"
    bad_len.write_text("1.0 0 0 0 0 0 0 1\n1.0 0 0 0 0 0 0 1\n")
    with pytest.raises(ValueError, match="triplet size"):
        read_reference_triplets(bad_len)

    bad_xyz = tmp_path / "bad_xyz.txt"
    bad_xyz.write_text("1.0 0 0 0 0 0 0 1\n1.0 1 0 0 0 0 0 1\n1.0 0 0 0 0 0 0 1\n")
    with pytest.raises(ValueError, match="identical"):
        read_reference_triplets(bad_xyz)
