"""Trajectory evaluation pipeline combining alignment, ATE, RPE, and segment breakdown."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any, Self

import numpy as np
from numpy.typing import NDArray
from pydantic import BaseModel, ConfigDict, PositiveFloat, model_validator

from m3dgr.core.evaluation import (
    AlignmentResult,
    ErrorStats,
    MatchedPositions,
    apply_lever_arm,
    breakdown_by_segment,
    classify_segments,
    compute_ate,
    compute_rpe_distance,
    match_positions,
    umeyama_align,
)
from m3dgr.core.types import Trajectory


class _Strict(BaseModel):
    # Unknown keys are errors (rule 15); no field has a default so every run is explicit.
    model_config = ConfigDict(extra="forbid", frozen=True)


class SegmentThresholds(_Strict):
    """Thresholds on wheel-odometry speed for segment labelling."""

    min_moving_speed_mps: PositiveFloat
    min_turn_rate_radps: PositiveFloat


class EvaluationConfig(_Strict):
    """Configuration for one trajectory evaluation run."""

    estimate_tum: Path
    estimate_world_frame: str
    estimate_body_frame: str
    reference_txt: Path
    bag: Path
    odom_topic: str
    output_dir: Path
    with_scale: bool
    lever_arm_body_m: tuple[float, float, float]
    rpe_deltas_m: list[PositiveFloat]
    segment_thresholds: SegmentThresholds

    @model_validator(mode="after")
    def _check_fields(self) -> Self:
        for name, val in (
            ("estimate_world_frame", self.estimate_world_frame),
            ("estimate_body_frame", self.estimate_body_frame),
            ("odom_topic", self.odom_topic),
        ):
            if not val.strip():
                raise ValueError(f"{name} must not be empty")
        if not self.rpe_deltas_m:
            raise ValueError("rpe_deltas_m must not be empty")
        if not np.isfinite(np.asarray(self.lever_arm_body_m, dtype=np.float64)).all():
            raise ValueError("lever_arm_body_m must be finite")
        return self


@dataclass(frozen=True)
class EvaluationOutputs:
    """Full outputs of evaluating one estimated trajectory against a reference."""

    matched: MatchedPositions
    alignment: AlignmentResult
    aligned_est_xyz_m: NDArray[np.float64]
    segment_labels: NDArray[np.str_]
    ate: ErrorStats
    ate_by_segment: dict[str, ErrorStats]
    rpe_by_delta_m: dict[float, ErrorStats]


def evaluate_trajectory(
    reference: Trajectory,
    estimate: Trajectory,
    odom_stamps_ns: NDArray[np.int64],
    odom_linear_mps: NDArray[np.float64],
    odom_angular_radps: NDArray[np.float64],
    *,
    with_scale: bool,
    lever_arm_body_m: tuple[float, float, float],
    rpe_deltas_m: list[float],
    segment_thresholds: SegmentThresholds,
) -> EvaluationOutputs:
    """Align ``estimate`` onto ``reference`` and compute ATE, RPE, and segment breakdowns."""
    lever = np.asarray(lever_arm_body_m, dtype=np.float64)
    shifted = (
        apply_lever_arm(estimate, lever, f"{estimate.body_frame}_at_{reference.body_frame}")
        if bool(np.any(lever != 0.0))
        else estimate
    )
    matched = match_positions(reference, shifted)
    alignment = umeyama_align(
        matched.est_xyz_m,
        matched.ref_xyz_m,
        with_scale=with_scale,
        ref_frame=matched.ref_frame,
        est_frame=matched.est_frame,
    )
    aligned_est = alignment.apply(matched.est_xyz_m)
    ate = compute_ate(aligned_est, matched.ref_xyz_m)
    labels = classify_segments(
        matched.stamps_ns,
        odom_stamps_ns,
        odom_linear_mps,
        odom_angular_radps,
        min_moving_speed_mps=segment_thresholds.min_moving_speed_mps,
        min_turn_rate_radps=segment_thresholds.min_turn_rate_radps,
    )
    ate_by_seg = breakdown_by_segment(ate.errors_m, labels)
    rpe_by_delta = {
        float(delta): compute_rpe_distance(aligned_est, matched.ref_xyz_m, delta_m=float(delta))
        for delta in rpe_deltas_m
    }
    return EvaluationOutputs(
        matched=matched,
        alignment=alignment,
        aligned_est_xyz_m=aligned_est,
        segment_labels=labels,
        ate=ate,
        ate_by_segment=ate_by_seg,
        rpe_by_delta_m=rpe_by_delta,
    )


def _stats_dict(stats: ErrorStats) -> dict[str, int | float]:
    return {
        "count": stats.count,
        "mean_m": stats.mean_m,
        "median_m": stats.median_m,
        "rms_m": stats.rms_m,
        "max_m": stats.max_m,
    }


def metrics_to_dict(outputs: EvaluationOutputs) -> dict[str, Any]:
    """Serialise :class:`EvaluationOutputs` into plain JSON-compatible dictionaries."""
    return {
        "matched_poses": len(outputs.matched),
        "dropped_outside_span": outputs.matched.n_dropped_outside_span,
        "alignment": {
            "ref_frame": outputs.alignment.ref_frame,
            "est_frame": outputs.alignment.est_frame,
            "scale": outputs.alignment.scale,
            "R_ref_est": outputs.alignment.R_ref_est.tolist(),
            "t_ref_est": outputs.alignment.t_ref_est.tolist(),
        },
        "ate": _stats_dict(outputs.ate),
        "ate_by_segment": {
            seg: _stats_dict(stats) for seg, stats in outputs.ate_by_segment.items()
        },
        "rpe_m": {
            f"{delta:g}": _stats_dict(stats) for delta, stats in outputs.rpe_by_delta_m.items()
        },
    }
