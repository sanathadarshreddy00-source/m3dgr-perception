"""Pure trajectory-evaluation types, alignment, and error metrics.

Units are SI (metres, seconds) and times are integer nanoseconds
(conventions rules 4 and 5). Transforms follow ``T_a_b`` (rule 6):
``R_ref_est`` and ``t_ref_est`` map points from ``est_frame`` into
``ref_frame`` via ``p_ref = scale * (R_ref_est @ p_est) + t_ref_est``.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

from m3dgr.core.types import ROTATION_TOLERANCE, Trajectory

SEGMENT_STATIONARY = "stationary"
SEGMENT_STRAIGHT = "straight"
SEGMENT_TURNING = "turning"
SEGMENT_ORDER = (SEGMENT_STATIONARY, SEGMENT_STRAIGHT, SEGMENT_TURNING)


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise ValueError(message)


@dataclass(frozen=True)
class MatchedPositions:
    """Time-matched reference and estimate 3D positions in their respective world frames.

    Attributes:
        stamps_ns: ``(M,)`` int64 timestamps in ns, strictly increasing, ``M >= 1``.
        ref_xyz_m: ``(M, 3)`` float64 reference positions in metres, in ``ref_frame``.
        est_xyz_m: ``(M, 3)`` float64 estimate positions in metres, in ``est_frame``,
            evaluated at ``stamps_ns``.
        ref_frame: Name of the reference fixed frame.
        est_frame: Name of the estimate fixed frame.
        n_dropped_outside_span: Count of reference poses dropped because their
            timestamps fell outside the estimate's ``[start, end]`` span.
    """

    stamps_ns: NDArray[np.int64]
    ref_xyz_m: NDArray[np.float64]
    est_xyz_m: NDArray[np.float64]
    ref_frame: str
    est_frame: str
    n_dropped_outside_span: int

    def __post_init__(self) -> None:
        _require(bool(self.ref_frame) and bool(self.est_frame), "frame names must not be empty")
        _require(self.n_dropped_outside_span >= 0, "n_dropped_outside_span must be non-negative")
        m = len(self.stamps_ns)
        _require(m >= 1, "at least one matched pair is required")
        _require(
            self.stamps_ns.dtype == np.int64 and self.stamps_ns.shape == (m,),
            f"stamps_ns must be int64 ({m},), got {self.stamps_ns.dtype} {self.stamps_ns.shape}",
        )
        _require(bool((np.diff(self.stamps_ns) > 0).all()), "stamps_ns must be strictly increasing")
        for name, arr in (("ref_xyz_m", self.ref_xyz_m), ("est_xyz_m", self.est_xyz_m)):
            _require(
                arr.dtype == np.float64 and arr.shape == (m, 3),
                f"{name} must be float64 ({m}, 3), got {arr.dtype} {arr.shape}",
            )
            _require(bool(np.isfinite(arr).all()), f"{name} must be finite")

    def __len__(self) -> int:
        return len(self.stamps_ns)


@dataclass(frozen=True)
class AlignmentResult:
    """Rigid (``SE(3)``) or similarity (``Sim(3)``) transform from ``est_frame`` to ``ref_frame``.

    Applies as ``p_ref = scale * (R_ref_est @ p_est) + t_ref_est`` (all translations in metres).
    """

    R_ref_est: NDArray[np.float64]
    t_ref_est: NDArray[np.float64]
    scale: float
    ref_frame: str
    est_frame: str

    def __post_init__(self) -> None:
        _require(bool(self.ref_frame) and bool(self.est_frame), "frame names must not be empty")
        R = self.R_ref_est
        _require(
            R.dtype == np.float64 and R.shape == (3, 3),
            f"R_ref_est must be float64 (3, 3), got {R.dtype} {R.shape}",
        )
        _require(bool(np.isfinite(R).all()), "R_ref_est must be finite")
        _require(
            bool(np.abs(R.T @ R - np.eye(3)).max() <= ROTATION_TOLERANCE),
            f"R_ref_est must be orthonormal (tolerance {ROTATION_TOLERANCE})",
        )
        _require(float(np.linalg.det(R)) > 0.0, "R_ref_est must have determinant +1")
        _require(
            self.t_ref_est.dtype == np.float64 and self.t_ref_est.shape == (3,),
            f"t_ref_est must be float64 (3,), got {self.t_ref_est.dtype} {self.t_ref_est.shape}",
        )
        _require(bool(np.isfinite(self.t_ref_est).all()), "t_ref_est must be finite")
        _require(bool(np.isfinite(self.scale)) and self.scale > 0.0, "scale must be finite and > 0")

    def apply(self, xyz_est_m: NDArray[np.float64]) -> NDArray[np.float64]:
        """Map ``(N, 3)`` positions from ``est_frame`` into ``ref_frame``, in metres."""
        _require(
            xyz_est_m.dtype == np.float64 and xyz_est_m.ndim == 2 and xyz_est_m.shape[1] == 3,
            f"xyz_est_m must be float64 (N, 3), got {xyz_est_m.dtype} {xyz_est_m.shape}",
        )
        _require(bool(np.isfinite(xyz_est_m).all()), "xyz_est_m must be finite")
        # Row vectors (N, 3) multiply on the right by R^T to match R @ p_est for column vectors.
        return self.scale * (xyz_est_m @ self.R_ref_est.T) + self.t_ref_est


@dataclass(frozen=True)
class ErrorStats:
    """Summary statistics and per-sample Euclidean errors, in metres."""

    count: int
    mean_m: float
    median_m: float
    rms_m: float
    max_m: float
    errors_m: NDArray[np.float64]

    def __post_init__(self) -> None:
        _require(self.count >= 1, "count must be >= 1")
        _require(
            self.errors_m.dtype == np.float64 and self.errors_m.shape == (self.count,),
            f"errors_m must be float64 ({self.count},), "
            f"got {self.errors_m.dtype} {self.errors_m.shape}",
        )
        _require(bool(np.isfinite(self.errors_m).all()), "errors_m must be finite")
        _require(bool((self.errors_m >= 0.0).all()), "errors_m must be non-negative")
        for name, value in (
            ("mean_m", self.mean_m),
            ("median_m", self.median_m),
            ("rms_m", self.rms_m),
            ("max_m", self.max_m),
        ):
            _require(bool(np.isfinite(value)) and value >= 0.0, f"{name} must be finite and >= 0")


def _validate_xyz_pair(
    a: NDArray[np.float64],
    b: NDArray[np.float64],
    name_a: str,
    name_b: str,
    *,
    min_points: int,
) -> int:
    for name, arr in ((name_a, a), (name_b, b)):
        _require(
            arr.dtype == np.float64 and arr.ndim == 2 and arr.shape[1] == 3,
            f"{name} must be float64 (N, 3), got {arr.dtype} {arr.shape}",
        )
        _require(bool(np.isfinite(arr).all()), f"{name} must be finite")
    _require(a.shape == b.shape, f"shape mismatch: {name_a} {a.shape} != {name_b} {b.shape}")
    _require(len(a) >= min_points, f"need at least {min_points} points, got {len(a)}")
    return len(a)


def _summarise_errors(errors_m: NDArray[np.float64]) -> ErrorStats:
    errors = np.asarray(errors_m, dtype=np.float64)
    return ErrorStats(
        count=len(errors),
        mean_m=float(np.mean(errors)),
        median_m=float(np.median(errors)),
        rms_m=float(np.sqrt(np.mean(errors**2))),
        max_m=float(np.max(errors)),
        errors_m=errors,
    )


def match_positions(reference: Trajectory, estimate: Trajectory) -> MatchedPositions:
    """Match ``reference`` timestamps to linearly interpolated ``estimate`` positions.

    Drops any reference timestamps strictly before ``estimate.stamps_ns[0]`` or
    strictly after ``estimate.stamps_ns[-1]``, counting them in
    ``n_dropped_outside_span``. For each remaining reference timestamp ``t``,
    finds bracketing estimate indices ``(i, i + 1)`` and linearly interpolates
    ``estimate`` position in metres using ``int64`` nanosecond offsets from a
    common origin before casting to ``float64``.

    Raises:
        ValueError: If ``len(estimate) < 2`` or no reference timestamps fall
            within ``[estimate.stamps_ns[0], estimate.stamps_ns[-1]]``.
    """
    _require(len(estimate) >= 2, f"estimate must have at least 2 poses, got {len(estimate)}")
    est_t = estimate.stamps_ns
    ref_t = reference.stamps_ns
    inside = (ref_t >= est_t[0]) & (ref_t <= est_t[-1])
    n_dropped = int((~inside).sum())
    kept_t = ref_t[inside]
    _require(len(kept_t) >= 1, "no reference timestamps fall within estimate time span")

    # Clamp left-bracket index so exact endpoint matches at est_t[-1] stay in bounds.
    idx = np.clip(np.searchsorted(est_t, kept_t, side="right") - 1, 0, len(est_t) - 2)
    t0 = est_t[0]
    t_a = (est_t[idx] - t0).astype(np.float64)
    t_b = (est_t[idx + 1] - t0).astype(np.float64)
    t_q = (kept_t - t0).astype(np.float64)
    s = (t_q - t_a) / (t_b - t_a)

    est_xyz = estimate.T_world_body[:, :3, 3]
    interp_est = est_xyz[idx] + s[:, None] * (est_xyz[idx + 1] - est_xyz[idx])
    ref_xyz = reference.T_world_body[inside, :3, 3]
    return MatchedPositions(
        stamps_ns=kept_t,
        ref_xyz_m=ref_xyz,
        est_xyz_m=interp_est,
        ref_frame=reference.world_frame,
        est_frame=estimate.world_frame,
        n_dropped_outside_span=n_dropped,
    )


def umeyama_align(
    est_xyz_m: NDArray[np.float64],
    ref_xyz_m: NDArray[np.float64],
    *,
    with_scale: bool = False,
    ref_frame: str,
    est_frame: str,
) -> AlignmentResult:
    """Fit ``p_ref ≈ scale * (R_ref_est @ p_est) + t_ref_est`` via Umeyama's method.

    Computes the closed-form least-squares ``SE(3)`` (``with_scale=False``,
    ``scale = 1.0``) or ``Sim(3)`` (``with_scale=True``) alignment mapping
    ``est_xyz_m`` onto ``ref_xyz_m`` (both ``(N, 3)`` in metres).

    Raises:
        ValueError: If shapes do not match ``(N, 3)``, ``N < 3``, inputs are not
            finite, or ``est_xyz_m`` has zero variance.
    """
    n = _validate_xyz_pair(est_xyz_m, ref_xyz_m, "est_xyz_m", "ref_xyz_m", min_points=3)
    mu_est = est_xyz_m.mean(axis=0)
    mu_ref = ref_xyz_m.mean(axis=0)
    est_c = est_xyz_m - mu_est
    ref_c = ref_xyz_m - mu_ref

    var_est = float(np.sum(est_c**2) / n)
    _require(var_est > 0.0, "est_xyz_m must have non-zero variance")

    sigma = (ref_c.T @ est_c) / n
    U, singular_values, Vt = np.linalg.svd(sigma)
    sign = -1.0 if float(np.linalg.det(U) * np.linalg.det(Vt)) < 0.0 else 1.0
    S = np.eye(3, dtype=np.float64)
    S[2, 2] = sign

    R = U @ S @ Vt
    scale = float(np.sum(singular_values * np.diagonal(S)) / var_est) if with_scale else 1.0
    t = mu_ref - scale * (R @ mu_est)
    return AlignmentResult(
        R_ref_est=R,
        t_ref_est=t,
        scale=scale,
        ref_frame=ref_frame,
        est_frame=est_frame,
    )


def compute_ate(
    aligned_est_xyz_m: NDArray[np.float64],
    ref_xyz_m: NDArray[np.float64],
) -> ErrorStats:
    """Compute position-only Absolute Trajectory Error (ATE) statistics in metres.

    Each sample error is ``||aligned_est_xyz_m[i] - ref_xyz_m[i]||_2``.

    Raises:
        ValueError: If arrays are empty, not finite ``float64 (N, 3)``, or shapes
            differ.
    """
    _validate_xyz_pair(aligned_est_xyz_m, ref_xyz_m, "aligned_est_xyz_m", "ref_xyz_m", min_points=1)
    errors_m = np.linalg.norm(aligned_est_xyz_m - ref_xyz_m, axis=1)
    return _summarise_errors(errors_m)


def compute_rpe_distance(
    aligned_est_xyz_m: NDArray[np.float64],
    ref_xyz_m: NDArray[np.float64],
    delta_m: float,
) -> ErrorStats:
    """Compute distance-windowed Relative Pose Error (RPE) on aligned positions, in metres.

    For each start index ``i``, finds the first later index ``j > i`` whose
    cumulative path arc length along ``ref_xyz_m`` reaches at least ``delta_m``
    from ``i``, and measures ``||(est[j] - est[i]) - (ref[j] - ref[i])||_2``.

    Raises:
        ValueError: If ``delta_m <= 0``, shapes are invalid/mismatched, ``N < 2``,
            or total reference arc length is less than ``delta_m`` (no valid pairs).
    """
    _require(bool(np.isfinite(delta_m)) and delta_m > 0.0, "delta_m must be finite and > 0")
    n = _validate_xyz_pair(
        aligned_est_xyz_m, ref_xyz_m, "aligned_est_xyz_m", "ref_xyz_m", min_points=2
    )
    step_dists = np.linalg.norm(np.diff(ref_xyz_m, axis=0), axis=1)
    arc_len = np.concatenate((np.array([0.0], dtype=np.float64), np.cumsum(step_dists)))
    end_idx = np.searchsorted(arc_len, arc_len + delta_m, side="left")
    valid = end_idx < n
    _require(bool(valid.any()), f"total path length {arc_len[-1]:.3f} m is less than {delta_m} m")

    i_idx = np.flatnonzero(valid)
    j_idx = end_idx[valid]
    est_disp = aligned_est_xyz_m[j_idx] - aligned_est_xyz_m[i_idx]
    ref_disp = ref_xyz_m[j_idx] - ref_xyz_m[i_idx]
    errors_m = np.linalg.norm(est_disp - ref_disp, axis=1)
    return _summarise_errors(errors_m)


def apply_lever_arm(
    trajectory: Trajectory,
    p_body_target_m: NDArray[np.float64],
    target_frame: str,
) -> Trajectory:
    """Shift pose origins from ``trajectory.body_frame`` to a rigidly attached ``target_frame``.

    Computes ``p_world_target = R_world_body @ p_body_target_m + t_world_body``
    while keeping pose orientations and timestamps unchanged.

    Args:
        trajectory: Input trajectory ``T_world_body``.
        p_body_target_m: ``(3,)`` float64 coordinates of ``target_frame``'s
            origin expressed in ``trajectory.body_frame``, in metres.
        target_frame: Name of the target rigid body frame.
    """
    _require(bool(target_frame), "target_frame must not be empty")
    _require(
        p_body_target_m.dtype == np.float64 and p_body_target_m.shape == (3,),
        f"p_body_target_m must be float64 (3,), "
        f"got {p_body_target_m.dtype} {p_body_target_m.shape}",
    )
    _require(bool(np.isfinite(p_body_target_m).all()), "p_body_target_m must be finite")
    T = trajectory.T_world_body.copy()
    T[:, :3, 3] = T[:, :3, 3] + np.einsum("nij,j->ni", T[:, :3, :3], p_body_target_m)
    return Trajectory(
        stamps_ns=trajectory.stamps_ns,
        T_world_body=T,
        world_frame=trajectory.world_frame,
        body_frame=target_frame,
    )


def classify_segments(
    stamps_ns: NDArray[np.int64],
    odom_stamps_ns: NDArray[np.int64],
    linear_speed_mps: NDArray[np.float64],
    angular_speed_radps: NDArray[np.float64],
    *,
    min_moving_speed_mps: float,
    min_turn_rate_radps: float,
) -> NDArray[np.str_]:
    """Label each timestamp ``stationary``, ``straight``, or ``turning`` from wheel odometry.

    Linearly interpolates ``linear_speed_mps`` (m/s) and ``angular_speed_radps``
    (rad/s) at ``stamps_ns`` using ``int64`` offsets from ``odom_stamps_ns[0]``.
    """
    _require(
        bool(np.isfinite(min_moving_speed_mps)) and min_moving_speed_mps > 0.0,
        "min_moving_speed_mps must be finite and > 0",
    )
    _require(
        bool(np.isfinite(min_turn_rate_radps)) and min_turn_rate_radps > 0.0,
        "min_turn_rate_radps must be finite and > 0",
    )
    n_odom = len(odom_stamps_ns)
    _require(n_odom >= 2, f"need at least 2 odometry samples, got {n_odom}")
    _require(
        odom_stamps_ns.dtype == np.int64 and odom_stamps_ns.shape == (n_odom,),
        f"odom_stamps_ns must be int64 ({n_odom},)",
    )
    _require(
        bool((np.diff(odom_stamps_ns) > 0).all()),
        "odom_stamps_ns must be strictly increasing",
    )
    _require(
        stamps_ns.dtype == np.int64 and stamps_ns.ndim == 1 and len(stamps_ns) >= 1,
        "stamps_ns must be non-empty 1D int64",
    )
    for name, arr in (
        ("linear_speed_mps", linear_speed_mps),
        ("angular_speed_radps", angular_speed_radps),
    ):
        _require(
            arr.dtype == np.float64 and arr.shape == (n_odom,),
            f"{name} must be float64 ({n_odom},), got {arr.dtype} {arr.shape}",
        )
        _require(bool(np.isfinite(arr).all()), f"{name} must be finite")

    t0 = odom_stamps_ns[0]
    t_odom_rel = (odom_stamps_ns - t0).astype(np.float64)
    t_query_rel = (stamps_ns - t0).astype(np.float64)
    v = np.interp(t_query_rel, t_odom_rel, linear_speed_mps)
    w = np.interp(t_query_rel, t_odom_rel, angular_speed_radps)
    labels: NDArray[np.str_] = np.where(
        v < min_moving_speed_mps,
        SEGMENT_STATIONARY,
        np.where(w >= min_turn_rate_radps, SEGMENT_TURNING, SEGMENT_STRAIGHT),
    )
    return labels


def breakdown_by_segment(
    errors_m: NDArray[np.float64],
    labels: NDArray[np.str_],
) -> dict[str, ErrorStats]:
    """Group per-sample errors in metres by segment label in canonical order."""
    _require(
        errors_m.dtype == np.float64 and errors_m.ndim == 1 and len(errors_m) >= 1,
        "errors_m must be non-empty 1D float64",
    )
    _require(bool(np.isfinite(errors_m).all()), "errors_m must be finite")
    _require(bool((errors_m >= 0.0).all()), "errors_m must be non-negative")
    _require(labels.shape == errors_m.shape, "labels and errors_m must have matching 1D shape")
    unknown = set(np.unique(labels).tolist()) - set(SEGMENT_ORDER)
    _require(not unknown, f"unknown segment labels: {sorted(unknown)}")

    result: dict[str, ErrorStats] = {}
    for seg in SEGMENT_ORDER:
        mask = labels == seg
        if bool(mask.any()):
            result[seg] = _summarise_errors(errors_m[mask])
    return result
