"""Tests for m3dgr.io.livox on the synthetic bag (conftest.py)."""

from __future__ import annotations

from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from conftest import (
    LIVOX_TOPICS,
    N_MESSAGES,
    N_REAL_POINTS,
    N_ZERO_POINTS,
    POINT_SPACING_NS,
    SCAN_PERIOD_NS,
    T0_NS,
    livox_point,
)

from m3dgr.io.livox import read_livox_scans, scan_from_livox_msg


@pytest.mark.parametrize("topic", sorted(LIVOX_TOPICS))
def test_reads_every_scan_with_point_times_from_header_stamp(raw_bag: Path, topic: str) -> None:
    decoded = list(read_livox_scans(raw_bag, topic, frame="lidar"))
    assert len(decoded) == N_MESSAGES
    topic_index = 2 + list(LIVOX_TOPICS).index(topic)  # after /imu and /fix in the bag
    for i, (scan, n_zero) in enumerate(decoded):
        stamp = T0_NS + i * SCAN_PERIOD_NS + topic_index * 1_000
        assert scan.stamp_ns == stamp
        assert scan.frame == "lidar"
        # header.stamp + offset_time; the Avia's timebase is on another clock.
        expected_times = stamp + POINT_SPACING_NS * np.arange(N_REAL_POINTS)
        np.testing.assert_array_equal(scan.point_time_ns, expected_times)
        np.testing.assert_array_equal(
            scan.points, np.array([livox_point(k) for k in range(N_REAL_POINTS)])
        )
        assert n_zero == N_ZERO_POINTS


def test_reads_converted_ros2_bag_identically(raw_bag: Path, converted_bag: Path) -> None:
    for topic in LIVOX_TOPICS:
        a = list(read_livox_scans(raw_bag, topic, "lidar"))
        b = list(read_livox_scans(converted_bag, topic, "lidar"))
        assert len(a) == len(b)
        for (sa, za), (sb, zb) in zip(a, b, strict=True):
            assert sa.stamp_ns == sb.stamp_ns and za == zb
            np.testing.assert_array_equal(sa.points, sb.points)
            np.testing.assert_array_equal(sa.point_time_ns, sb.point_time_ns)


def test_missing_topic_fails(raw_bag: Path) -> None:
    with pytest.raises(ValueError, match="not in"):
        list(read_livox_scans(raw_bag, "/no/such/topic", "lidar"))


def test_non_livox_topic_fails(raw_bag: Path) -> None:
    with pytest.raises(ValueError, match="not a Livox CustomMsg"):
        list(read_livox_scans(raw_bag, "/imu", "lidar"))


def test_point_num_mismatch_fails() -> None:
    point = SimpleNamespace(offset_time=0, x=1.0, y=2.0, z=3.0)
    stamp = SimpleNamespace(sec=1, nanosec=0)
    msg = SimpleNamespace(header=SimpleNamespace(stamp=stamp), point_num=2, points=[point])
    with pytest.raises(ValueError, match="point_num 2 != 1"):
        scan_from_livox_msg(msg, "lidar")


def test_scan_of_only_placeholders_is_empty() -> None:
    point = SimpleNamespace(offset_time=0, x=0.0, y=0.0, z=0.0)
    stamp = SimpleNamespace(sec=1, nanosec=0)
    msg = SimpleNamespace(header=SimpleNamespace(stamp=stamp), point_num=3, points=[point] * 3)
    scan, n_zero = scan_from_livox_msg(msg, "lidar")
    assert scan.points.shape == (0, 3) and scan.point_time_ns.shape == (0,)
    assert n_zero == 3
