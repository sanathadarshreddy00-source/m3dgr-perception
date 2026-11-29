"""Slow tests on the real data in data/raw. Run with ``uv run pytest -m slow``.

They fail, rather than skip, when the data is missing: asking for the slow
tests means asking for the real data to be checked.
"""

from __future__ import annotations

import hashlib
from itertools import islice

import numpy as np
import pytest
from conftest import REPO

from m3dgr.io.livox import read_livox_scans

DATA = REPO / "data"


@pytest.mark.slow
def test_raw_files_match_checksums() -> None:
    """data/raw is read-only (conventions rule 1): its files must match SHA256SUMS."""
    lines = (DATA / "SHA256SUMS").read_text().splitlines()
    assert lines, "SHA256SUMS is empty"
    for line in lines:
        expected, name = line.split(" *", 1)
        path = DATA / name
        assert path.is_file(), f"{path} missing"
        digest = hashlib.sha256()
        with path.open("rb") as f:
            while chunk := f.read(1 << 24):
                digest.update(chunk)
        assert digest.hexdigest() == expected, f"{name} changed"


# Measured in docs/data.md ("Livox LiDAR messages").
LIVOX_FACTS = {
    # topic: (points per scan incl. placeholders, largest offset_time in ns)
    "/livox/avia/lidar": ((24_000, 24_000), 99_840_000),
    "/livox/mid360/lidar": ((19_968, 20_160), 101_300_000),
}


@pytest.mark.slow
@pytest.mark.parametrize("topic", sorted(LIVOX_FACTS))
def test_real_livox_scans_match_inventory(topic: str) -> None:
    (n_min, n_max), max_offset_ns = LIVOX_FACTS[topic]
    scans = list(islice(read_livox_scans(DATA / "raw" / "Outdoor01.bag", topic, "lidar"), 20))
    assert len(scans) == 20
    for scan, n_zero in scans:
        assert n_min <= len(scan.points) + n_zero <= n_max
        assert not (scan.points == 0.0).all(axis=1).any()  # placeholders removed
        offsets = scan.point_time_ns - scan.stamp_ns
        # docs/data.md rounds the largest offset to 10 µs.
        assert offsets.min() >= 0 and offsets.max() <= max_offset_ns + 10_000
    stamps = np.array([scan.stamp_ns for scan, _ in scans])
    assert (np.diff(stamps) > 0).all()
