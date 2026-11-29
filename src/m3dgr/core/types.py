"""Domain types shared by all stages.

Units are SI and times are integer nanoseconds (conventions rules 4 and 5).
A pose array named ``T_a_b`` maps points from frame ``b`` into frame ``a``
(rule 6). Every type checks its arrays when it is created, so a wrong shape,
dtype or unit mistake fails where the object is made, not stages later.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from numpy.typing import NDArray

# Largest accepted deviation of R^T R from the identity. Rotations computed in
# float64 are orthonormal to about 1e-12; 1e-6 still catches a scaled or
# sheared matrix.
ROTATION_TOLERANCE = 1e-6


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise ValueError(message)


@dataclass(frozen=True)
class LidarScan:
    """One LiDAR sweep.

    Attributes:
        stamp_ns: ``header.stamp`` of the message, in ns. For the Livox
            sensors this is the start of the sweep (docs/data.md).
        frame: Name of the sensor frame the points are expressed in.
        points: ``(N, 3)`` float64 point coordinates in metres, in ``frame``.
        point_time_ns: ``(N,)`` int64 absolute capture time of each point, in
            ns.
    """

    stamp_ns: int
    frame: str
    points: NDArray[np.float64]
    point_time_ns: NDArray[np.int64]

    def __post_init__(self) -> None:
        _require(bool(self.frame), "frame must not be empty")
        _require(
            self.points.dtype == np.float64 and self.points.ndim == 2 and self.points.shape[1] == 3,
            f"points must be float64 (N, 3), got {self.points.dtype} {self.points.shape}",
        )
        _require(
            self.point_time_ns.dtype == np.int64
            and self.point_time_ns.shape == (len(self.points),),
            f"point_time_ns must be int64 ({len(self.points)},), "
            f"got {self.point_time_ns.dtype} {self.point_time_ns.shape}",
        )
        _require(bool(np.isfinite(self.points).all()), "points must be finite")


@dataclass(frozen=True)
class Trajectory:
    """A sequence of timed rigid poses ``T_world_body``.

    Attributes:
        stamps_ns: ``(N,)`` int64 times in ns, strictly increasing.
        T_world_body: ``(N, 4, 4)`` float64 homogeneous transforms that map
            points from ``body_frame`` into ``world_frame``. Translations are
            in metres.
        world_frame: Name of the fixed frame.
        body_frame: Name of the moving frame.
    """

    stamps_ns: NDArray[np.int64]
    T_world_body: NDArray[np.float64]
    world_frame: str
    body_frame: str

    def __post_init__(self) -> None:
        n = len(self.stamps_ns)
        _require(bool(self.world_frame) and bool(self.body_frame), "frame names must not be empty")
        _require(
            self.stamps_ns.dtype == np.int64 and self.stamps_ns.shape == (n,),
            f"stamps_ns must be int64 (N,), got {self.stamps_ns.dtype} {self.stamps_ns.shape}",
        )
        _require(bool((np.diff(self.stamps_ns) > 0).all()), "stamps_ns must be strictly increasing")
        T = self.T_world_body
        _require(
            T.dtype == np.float64 and T.shape == (n, 4, 4),
            f"T_world_body must be float64 ({n}, 4, 4), got {T.dtype} {T.shape}",
        )
        _require(bool(np.isfinite(T).all()), "T_world_body must be finite")
        _require(
            bool((T[:, 3, :] == np.array([0.0, 0.0, 0.0, 1.0])).all()),
            "last row of each pose must be [0, 0, 0, 1]",
        )
        R = T[:, :3, :3]
        RtR = np.einsum("nji,njk->nik", R, R)
        _require(
            bool(np.abs(RtR - np.eye(3)).max(initial=0.0) <= ROTATION_TOLERANCE),
            f"rotations must be orthonormal (tolerance {ROTATION_TOLERANCE})",
        )
        _require(bool((np.linalg.det(R) > 0).all()), "rotations must have determinant +1")

    def __len__(self) -> int:
        return len(self.stamps_ns)
