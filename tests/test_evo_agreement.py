"""Cross-check m3dgr.core.evaluation against the external evo package."""

from __future__ import annotations

import numpy as np
import pytest
from evo.core import geometry as evo_geometry
from evo.core import metrics as evo_metrics
from evo.core import trajectory as evo_trajectory
from numpy.typing import NDArray
from scipy.spatial.transform import Rotation

from m3dgr.core.evaluation import compute_ate, compute_rpe_distance, umeyama_align


def _sample_path(n: int = 80) -> NDArray[np.float64]:
    s = np.linspace(0.0, 3.0 * np.pi, n)
    return np.column_stack([10.0 * np.cos(s), 10.0 * np.sin(s), 0.4 * s]).astype(np.float64)


def _evo_path(xyz: NDArray[np.float64]) -> evo_trajectory.PosePath3D:
    quats_wxyz = np.tile(np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64), (len(xyz), 1))
    return evo_trajectory.PosePath3D(positions_xyz=xyz, orientations_quat_wxyz=quats_wxyz)


@pytest.mark.parametrize("with_scale", [False, True])
def test_umeyama_matches_evo(with_scale: bool) -> None:
    rng = np.random.default_rng(42)
    est_xyz = _sample_path()
    R_true = Rotation.from_euler("zyx", [42.0, -18.0, 7.0], degrees=True).as_matrix()
    t_true = np.array([-15.0, 23.0, 4.5], dtype=np.float64)
    scale_true = 1.85 if with_scale else 1.0
    ref_xyz = scale_true * (est_xyz @ R_true.T) + t_true + rng.normal(0.0, 0.02, est_xyz.shape)

    ours = umeyama_align(est_xyz, ref_xyz, with_scale=with_scale, ref_frame="enu", est_frame="odom")
    evo_R, evo_t, evo_scale = evo_geometry.umeyama_alignment(
        est_xyz.T, ref_xyz.T, with_scale=with_scale
    )
    assert ours.scale == pytest.approx(float(evo_scale), abs=1e-12)
    np.testing.assert_allclose(ours.R_ref_est, evo_R, atol=1e-12)
    np.testing.assert_allclose(ours.t_ref_est, evo_t, atol=1e-12)


def test_ate_matches_evo() -> None:
    rng = np.random.default_rng(7)
    ref_xyz = _sample_path()
    R_true = Rotation.from_euler("zyx", [-25.0, 12.0, -3.0], degrees=True).as_matrix()
    est_xyz = (ref_xyz - np.array([4.0, -2.0, 1.0])) @ R_true + rng.normal(0.0, 0.05, ref_xyz.shape)

    aln = umeyama_align(est_xyz, ref_xyz, with_scale=False, ref_frame="enu", est_frame="odom")
    aligned = aln.apply(est_xyz)
    ours = compute_ate(aligned, ref_xyz)

    evo_ape = evo_metrics.APE(evo_metrics.PoseRelation.translation_part)
    evo_ape.process_data((_evo_path(ref_xyz), _evo_path(aligned)))
    evo_stats = evo_ape.get_all_statistics()

    np.testing.assert_allclose(ours.errors_m, evo_ape.error, atol=1e-12)
    assert ours.mean_m == pytest.approx(float(evo_stats["mean"]), abs=1e-12)
    assert ours.median_m == pytest.approx(float(evo_stats["median"]), abs=1e-12)
    assert ours.rms_m == pytest.approx(float(evo_stats["rmse"]), abs=1e-12)
    assert ours.max_m == pytest.approx(float(evo_stats["max"]), abs=1e-12)


@pytest.mark.parametrize("delta_m", [10.0, 50.0])
def test_rpe_distance_matches_evo_on_uniform_steps(delta_m: float) -> None:
    # 1 m steps along a 120 m 3D ramp with 1% scale error + small transverse drift.
    s = np.arange(0.0, 121.0, dtype=np.float64)
    ref_xyz = np.column_stack([s, 0.05 * np.sin(0.1 * s), 0.02 * s])
    est_xyz = 1.01 * ref_xyz + np.column_stack([np.zeros_like(s), 0.002 * s, np.zeros_like(s)])

    ours = compute_rpe_distance(est_xyz, ref_xyz, delta_m=delta_m)

    # evo selects the closest index within rel_delta_tol (default 0.1 allows e.g. 9.0 m
    # near the trajectory tail). With tight tolerance matching exact delta_m, pairs match 1:1.
    evo_rpe = evo_metrics.RPE(
        evo_metrics.PoseRelation.translation_part,
        delta=delta_m,
        delta_unit=evo_metrics.Unit.meters,
        rel_delta_tol=1e-2,
        all_pairs=True,
        pairs_from_reference=True,
    )
    evo_rpe.process_data((_evo_path(ref_xyz), _evo_path(est_xyz)))
    evo_stats = evo_rpe.get_all_statistics()

    assert ours.count == len(evo_rpe.error)
    np.testing.assert_allclose(ours.errors_m, evo_rpe.error, atol=1e-12)
    assert ours.rms_m == pytest.approx(float(evo_stats["rmse"]), abs=1e-12)
    assert ours.median_m == pytest.approx(float(evo_stats["median"]), abs=1e-12)
    assert ours.max_m == pytest.approx(float(evo_stats["max"]), abs=1e-12)
