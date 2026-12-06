"""Run KISS-SLAM inside the m3dgr/kiss-slam container on one Livox topic.

Reads scans via ``m3dgr.io.livox`` (identical point decoding and scan-end
timestamps to ``m3dgr-kiss-icp``), feeds them into ``kiss_slam.slam.KissSLAM``,
and writes ``trajectory.tum`` (``T_map_<frame>``), ``config.yaml``,
``closures.json``, and ``run.json``.

Usage (inside ``docker compose run --rm -T kiss-slam``):
    python3 /ws/scripts/container_kiss_slam.py /ws/configs/kiss_slam/mid360.yaml
"""

from __future__ import annotations

import argparse
import json
import logging
import platform
import shutil
import time
from dataclasses import dataclass
from datetime import UTC, datetime
from importlib.metadata import version
from itertools import islice
from pathlib import Path
from typing import Any

import numpy as np
from pydantic import BaseModel, ConfigDict, NonNegativeInt, PositiveFloat, PositiveInt

from m3dgr.core.types import Trajectory
from m3dgr.io.config import load_yaml
from m3dgr.io.livox import read_livox_scans
from m3dgr.io.provenance import recorded_sha256
from m3dgr.io.tum import write_tum
from m3dgr.pipelines.lidar_odometry import KissIcpParams

log = logging.getLogger(__name__)

PROGRESS_EVERY = 500


class _Strict(BaseModel):
    model_config = ConfigDict(extra="forbid", frozen=True)


class LocalMapperParams(_Strict):
    voxel_size: PositiveFloat
    splitting_distance: PositiveFloat


class MapClosuresParams(_Strict):
    density_map_resolution: PositiveFloat
    density_threshold: PositiveFloat
    hamming_distance_threshold: NonNegativeInt
    inliers_threshold: PositiveInt


class LoopCloserParams(_Strict):
    overlap_threshold: PositiveFloat
    detector: MapClosuresParams


class PoseGraphOptimizerParams(_Strict):
    max_iterations: PositiveInt


class KissSlamParams(_Strict):
    """KISS-SLAM configuration mirroring ``kiss_slam.config.KissSLAMConfig`` v0.0.2."""

    odometry: KissIcpParams
    local_mapper: LocalMapperParams
    loop_closer: LoopCloserParams
    pose_graph_optimizer: PoseGraphOptimizerParams

    def to_kiss_slam_config(self) -> Any:
        # Container-only imports keep YAML validation testable on the host venv.
        from kiss_slam.config import (  # type: ignore[import-not-found]
            KissOdometryConfig,
            KissSLAMConfig,
            LocalMapperConfig,
            LoopCloserConfig,
            OccupancyMapperConfig,
            PoseGraphOptimizerConfig,
        )
        from map_closures.config.config import (  # type: ignore[import-not-found]
            MapClosuresConfig,
        )

        kiss_cfg = self.odometry.to_kiss_config()
        odometry_cfg = KissOdometryConfig(
            preprocessing=kiss_cfg.data,
            registration=kiss_cfg.registration,
            mapping=kiss_cfg.mapping,
            adaptive_threshold=kiss_cfg.adaptive_threshold,
        )
        return KissSLAMConfig(
            out_dir="unused",
            odometry=odometry_cfg,
            local_mapper=LocalMapperConfig(**self.local_mapper.model_dump()),
            occupancy_mapper=OccupancyMapperConfig(
                max_range=float(self.odometry.data.max_range),
            ),
            loop_closer=LoopCloserConfig(
                detector=MapClosuresConfig(**self.loop_closer.detector.model_dump()),
                overlap_threshold=float(self.loop_closer.overlap_threshold),
            ),
            pose_graph_optimizer=PoseGraphOptimizerConfig(
                **self.pose_graph_optimizer.model_dump(),
            ),
        )


class SlamRunConfig(_Strict):
    """One KISS-SLAM run: input bag, topic, frame, and SLAM parameters."""

    bag: Path
    topic: str
    frame: str
    output_dir: Path
    kiss_slam: KissSlamParams


@dataclass(frozen=True)
class SlamRunStats:
    """Summary statistics from one KISS-SLAM run."""

    n_scans: int
    n_local_maps: int
    closures: list[tuple[int, int]]
    n_zero_points_mean: float
    n_input_mean: float
    decode_s: list[float]
    process_s: list[float]
    optimize_s: float


def _ms_summary(seconds: list[float]) -> dict[str, float]:
    values = 1e3 * np.array(seconds, dtype=np.float64)
    return {
        "mean": float(values.mean()),
        "p95": float(np.percentile(values, 95)),
        "max": float(values.max()),
    }


def run_kiss_slam(
    config: SlamRunConfig,
    *,
    max_scans: int | None,
    world_frame: str = "map",
) -> tuple[Trajectory, SlamRunStats]:
    """Run KISS-SLAM over scans from ``config.bag`` and return optimized trajectory."""
    from kiss_slam.slam import KissSLAM  # type: ignore[import-not-found]

    slam = KissSLAM(config.kiss_slam.to_kiss_slam_config())
    stamps_ns: list[int] = []
    decode_s: list[float] = []
    process_s: list[float] = []
    n_zeros: list[int] = []
    n_inputs: list[int] = []

    source = islice(read_livox_scans(config.bag, config.topic, config.frame), max_scans)
    while True:
        t0 = time.perf_counter()
        try:
            scan, n_zero = next(source)
        except StopIteration:
            break
        decode_s.append(time.perf_counter() - t0)
        n_zeros.append(n_zero)
        n_inputs.append(len(scan.points))

        rel_s = (scan.point_time_ns - scan.stamp_ns) / 1e9
        tp0 = time.perf_counter()
        slam.process_scan(scan.points, rel_s)
        process_s.append(time.perf_counter() - tp0)
        stamps_ns.append(int(scan.point_time_ns.max()))

        if len(stamps_ns) % PROGRESS_EVERY == 0:
            log.info("scan %d (closures=%d)", len(stamps_ns), len(slam.get_closures()))

    if not stamps_ns:
        raise ValueError("no scans read from bag")

    to0 = time.perf_counter()
    slam.generate_new_node()
    slam.local_map_graph.erase_last_local_map()
    poses, _ = slam.fine_grained_optimization()
    optimize_s = time.perf_counter() - to0

    pose_arr = np.asarray(poses, dtype=np.float64)
    if len(pose_arr) != len(stamps_ns):
        raise ValueError(
            f"pose count mismatch: fine_grained_optimization returned {len(pose_arr)} "
            f"for {len(stamps_ns)} scans"
        )

    trajectory = Trajectory(
        stamps_ns=np.array(stamps_ns, dtype=np.int64),
        T_world_body=pose_arr,
        world_frame=world_frame,
        body_frame=config.frame,
    )
    closures = [(int(src), int(dst)) for src, dst in slam.get_closures()]
    stats = SlamRunStats(
        n_scans=len(stamps_ns),
        n_local_maps=len(slam.get_keyposes()),
        closures=closures,
        n_zero_points_mean=float(np.mean(n_zeros)),
        n_input_mean=float(np.mean(n_inputs)),
        decode_s=decode_s,
        process_s=process_s,
        optimize_s=optimize_s,
    )
    return trajectory, stats


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("config", type=Path)
    parser.add_argument("--max-scans", type=int, default=None)
    parser.add_argument("--sums", type=Path, default=Path("data/SHA256SUMS"))
    parser.add_argument("--git-commit", required=True)
    parser.add_argument("--git-dirty", action="store_true")
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")

    config = SlamRunConfig.model_validate(load_yaml(args.config))
    input_sha256 = recorded_sha256(config.bag, args.sums)
    if args.git_dirty:
        log.warning("uncommitted changes: this run is not reproducible from its commit")

    started = datetime.now(UTC)
    run_id = f"{args.config.stem}_{started:%Y%m%dT%H%M%SZ}_{args.git_commit[:7]}"
    out = config.output_dir / run_id
    out.mkdir(parents=True, exist_ok=False)
    log.info("run %s", out)

    t0 = time.perf_counter()
    trajectory, stats = run_kiss_slam(config, max_scans=args.max_scans, world_frame="map")
    wall_s = time.perf_counter() - t0

    write_tum(trajectory, out / "trajectory.tum")
    shutil.copyfile(args.config, out / "config.yaml")

    closures_payload = {
        "n_local_maps": stats.n_local_maps,
        "n_closures": len(stats.closures),
        "closures": [[src, dst] for src, dst in stats.closures],
    }
    (out / "closures.json").write_text(json.dumps(closures_payload, indent=2) + "\n", newline="\n")

    span_s = (int(trajectory.stamps_ns[-1]) - int(trajectory.stamps_ns[0])) / 1e9
    record: dict[str, Any] = {
        "run_id": run_id,
        "created_utc": started.isoformat(timespec="seconds"),
        "git_commit": args.git_commit,
        "git_dirty": args.git_dirty,
        "input": {
            "bag": config.bag.as_posix(),
            "sha256_recorded": input_sha256,
            "topic": config.topic,
            "max_scans": args.max_scans,
        },
        "versions": {
            "kiss-slam": version("kiss-slam"),
            "kiss-icp": version("kiss-icp"),
            "map-closures": version("map_closures"),
            "open3d": version("open3d"),
            "numpy": version("numpy"),
            "scipy": version("scipy"),
            "python": platform.python_version(),
        },
        "scans": stats.n_scans,
        "n_local_maps": stats.n_local_maps,
        "n_closures": len(stats.closures),
        "points_per_scan_mean": {
            "zero_points_removed": stats.n_zero_points_mean,
            "input": stats.n_input_mean,
        },
        "timing": {
            "decode_ms": _ms_summary(stats.decode_s),
            "process_ms": _ms_summary(stats.process_s),
            "optimize_s": stats.optimize_s,
            "wall_s": wall_s,
            "sequence_s": span_s,
        },
    }
    (out / "run.json").write_text(json.dumps(record, indent=2) + "\n", newline="\n")
    log.info(
        "done: %d poses, %d local maps, %d closures in %.1f s",
        len(trajectory),
        stats.n_local_maps,
        len(stats.closures),
        wall_s,
    )


if __name__ == "__main__":
    main()
