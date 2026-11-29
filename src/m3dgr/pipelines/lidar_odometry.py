"""LiDAR odometry with KISS-ICP (D-007).

Timing convention. KISS-ICP deskews each scan to the time of its *last* point:
a point at normalised time ``s`` in ``[0, 1]`` is moved by
``exp((s - 1) * log(delta))``, which is the identity at ``s = 1``. The pose it
then estimates is the sensor's pose at that moment. Each pose is therefore
stamped with the scan's largest point time, about 100 ms after
``header.stamp`` for the Livox sensors (docs/data.md). Checked in the KISS-ICP
v1.3.0 source, ``cpp/kiss_icp/core/Preprocessing.cpp``.

The first pose is the identity: the world frame is the sensor frame at the end
of the first scan.
"""

from __future__ import annotations

import time
from collections.abc import Iterable
from dataclasses import dataclass
from pathlib import Path
from typing import Literal, Self

import numpy as np
from kiss_icp.config import KISSConfig
from kiss_icp.kiss_icp import KissICP
from pydantic import (
    BaseModel,
    ConfigDict,
    NonNegativeFloat,
    NonNegativeInt,
    PositiveFloat,
    PositiveInt,
    model_validator,
)

from m3dgr.core.types import LidarScan, Trajectory


class _Strict(BaseModel):
    # Unknown keys are errors (rule 15); KISS-ICP's own models ignore them.
    # No field has a default, so every value is written in the config file.
    model_config = ConfigDict(extra="forbid", frozen=True)


class DataParams(_Strict):
    # KISS-ICP keeps points with min_range < range < max_range.
    max_range: PositiveFloat  # m
    min_range: NonNegativeFloat  # m
    # The pose timestamps assume deskewing (see module docstring).
    deskew: Literal[True]


class MappingParams(_Strict):
    voxel_size: PositiveFloat  # m
    max_points_per_voxel: PositiveInt


class RegistrationParams(_Strict):
    max_num_iterations: PositiveInt
    convergence_criterion: PositiveFloat
    max_num_threads: NonNegativeInt  # 0: as many as the machine has


class AdaptiveThresholdParams(_Strict):
    fixed_threshold: PositiveFloat | None  # m; null: adaptive threshold
    initial_threshold: PositiveFloat  # m
    min_motion_th: NonNegativeFloat  # m


class KissIcpParams(_Strict):
    """KISS-ICP's parameters, mirroring ``kiss_icp.config.KISSConfig`` v1.3.0."""

    data: DataParams
    mapping: MappingParams
    registration: RegistrationParams
    adaptive_threshold: AdaptiveThresholdParams

    @model_validator(mode="after")
    def _ranges_ordered(self) -> Self:
        if self.data.min_range >= self.data.max_range:
            raise ValueError("data.min_range must be smaller than data.max_range")
        return self

    def to_kiss_config(self) -> KISSConfig:
        # Every section is passed explicitly: KISSConfig is a pydantic-settings
        # model, and any section left out could be filled from KISS_ICP_*
        # environment variables.
        return KISSConfig(
            out_dir="unused",  # KISS-ICP's own pipeline writes there; this code does not
            data=self.data.model_dump(),
            mapping=self.mapping.model_dump(),
            registration=self.registration.model_dump(),
            adaptive_threshold=self.adaptive_threshold.model_dump(),
        )


class OdometryConfig(_Strict):
    """One KISS-ICP run: which scans to read, and with which parameters."""

    bag: Path
    topic: str
    frame: str  # sensor frame of the topic (frames are assigned by topic)
    output_dir: Path
    kiss_icp: KissIcpParams


@dataclass(frozen=True)
class ScanStats:
    """Per-scan numbers from one registration."""

    n_input: int  # real points given to KISS-ICP
    n_after_range_filter: int
    n_registration: int  # points left after downsampling, used for ICP
    register_s: float  # wall time of the registration


def run_kiss_icp(
    scans: Iterable[LidarScan], params: KissIcpParams, world_frame: str
) -> tuple[Trajectory, list[ScanStats]]:
    """Register every scan in order and return ``T_<world>_<sensor>`` at each scan's end.

    Raises:
        ValueError: If a scan has no points or the scans' frames differ.
    """
    odometry = KissICP(params.to_kiss_config())
    stamps: list[int] = []
    poses: list[np.ndarray] = []
    stats: list[ScanStats] = []
    frame: str | None = None
    for scan in scans:
        if frame is None:
            frame = scan.frame
        if scan.frame != frame:
            raise ValueError(f"scan frame {scan.frame!r} differs from the first, {frame!r}")
        if not len(scan.points):
            raise ValueError(f"scan at {scan.stamp_ns} ns has no points")
        # Seconds since the scan's start. KISS-ICP rescales them to [0, 1]
        # within the scan, so only their order and spacing matter; small values
        # keep float64 precise.
        rel_s = (scan.point_time_ns - scan.stamp_ns) / 1e9
        t0 = time.perf_counter()
        deskewed, source = odometry.register_frame(scan.points, rel_s)
        register_s = time.perf_counter() - t0
        stamps.append(int(scan.point_time_ns.max()))
        poses.append(np.array(odometry.last_pose, dtype=np.float64))
        stats.append(ScanStats(len(scan.points), len(deskewed), len(source), register_s))
    if frame is None:
        raise ValueError("no scans")
    trajectory = Trajectory(
        stamps_ns=np.array(stamps, dtype=np.int64),
        T_world_body=np.stack(poses),
        world_frame=world_frame,
        body_frame=frame,
    )
    return trajectory, stats
