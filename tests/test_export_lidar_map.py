"""Unit tests for scripts/export_lidar_map.py."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
from export_lidar_map import (
    height_colors_rgb,
    read_binary_ply_xyz,
    voxel_downsample,
    write_binary_ply,
)


def test_voxel_downsample_averages_centroids_and_intensity() -> None:
    pts = np.array(
        [
            [0.02, 0.02, 0.02],
            [0.08, 0.08, 0.08],
            [1.05, 0.05, 0.05],
        ],
        dtype=np.float64,
    )
    intensity = np.array([10.0, 20.0, 50.0], dtype=np.float32)

    out_xyz, out_int, counts = voxel_downsample(pts, intensity, voxel_size_m=0.15)
    assert len(out_xyz) == 2
    order = np.argsort(out_xyz[:, 0])
    out_xyz = out_xyz[order]
    out_int = out_int[order]
    counts = counts[order]

    assert np.allclose(out_xyz[0], [0.05, 0.05, 0.05])
    assert out_int[0] == pytest.approx(15.0)
    assert counts[0] == pytest.approx(2.0)

    assert np.allclose(out_xyz[1], [1.05, 0.05, 0.05])
    assert out_int[1] == pytest.approx(50.0)
    assert counts[1] == pytest.approx(1.0)


def test_voxel_downsample_weighted_merge_matches_single_pass() -> None:
    rng = np.random.default_rng(7)
    pts = rng.uniform(-2.0, 2.0, size=(60, 3))
    intensity = rng.uniform(0.0, 255.0, size=60).astype(np.float32)

    single_xyz, single_int, single_cnt = voxel_downsample(pts, intensity, voxel_size_m=0.5)

    x1, i1, c1 = voxel_downsample(pts[:30], intensity[:30], voxel_size_m=0.5)
    x2, i2, c2 = voxel_downsample(pts[30:], intensity[30:], voxel_size_m=0.5)
    merged_xyz, merged_int, merged_cnt = voxel_downsample(
        np.vstack([x1, x2]),
        np.concatenate([i1, i2]),
        voxel_size_m=0.5,
        counts=np.concatenate([c1, c2]),
    )

    assert np.allclose(merged_xyz, single_xyz)
    assert np.allclose(merged_int, single_int, rtol=1e-5)
    assert np.allclose(merged_cnt, single_cnt)


def test_write_and_read_binary_ply_roundtrip(tmp_path: Path) -> None:
    xyz = np.array([[1.25, -2.5, 0.5], [10.0, 20.0, -0.25]], dtype=np.float64)
    intensity = np.array([12.0, 200.0], dtype=np.float32)
    rgb = height_colors_rgb(xyz[:, 2])
    out_ply = tmp_path / "test.ply"

    write_binary_ply(out_ply, xyz, intensity, rgb)

    raw = out_ply.read_bytes()
    assert b"element vertex 2\n" in raw
    assert b"format binary_little_endian 1.0\n" in raw
    read_back = read_binary_ply_xyz(out_ply)
    assert np.allclose(read_back, xyz, atol=1e-6)
