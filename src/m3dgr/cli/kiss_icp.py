"""Run KISS-ICP odometry on one LiDAR topic, as configured in a YAML file.

Writes a new folder ``<output_dir>/<config name>_<UTC time>_<commit>/`` with:

- ``trajectory.tum``: ``T_odom_<frame>``, one pose per scan, stamped at the
  scan's last point (see m3dgr.pipelines.lidar_odometry),
- ``config.yaml``: a copy of the config file,
- ``run.json``: commit, input checksum, versions, point counts and timings.

Usage:
    uv run m3dgr-kiss-icp configs/kiss_icp/mid360.yaml [--max-scans N]
"""

from __future__ import annotations

import argparse
import json
import logging
import platform
import shutil
import sys
import time
from collections.abc import Iterator
from datetime import UTC, datetime
from importlib.metadata import version
from itertools import islice
from pathlib import Path
from typing import Any

import numpy as np

from m3dgr.core.types import LidarScan
from m3dgr.io.config import load_yaml
from m3dgr.io.livox import read_livox_scans
from m3dgr.io.provenance import git_commit, git_dirty, recorded_sha256
from m3dgr.io.tum import write_tum
from m3dgr.pipelines.lidar_odometry import OdometryConfig, run_kiss_icp

log = logging.getLogger(__name__)

PROGRESS_EVERY = 500  # scans between progress messages


class TimedScans:
    """Yields scans from the bag and records the zero-point counts and decode times."""

    def __init__(self, config: OdometryConfig, max_scans: int | None) -> None:
        self._source = islice(read_livox_scans(config.bag, config.topic, config.frame), max_scans)
        self.n_zero_points: list[int] = []
        self.decode_s: list[float] = []

    def __iter__(self) -> Iterator[LidarScan]:
        while True:
            t0 = time.perf_counter()
            try:
                scan, n_zero = next(self._source)
            except StopIteration:
                return
            self.decode_s.append(time.perf_counter() - t0)
            self.n_zero_points.append(n_zero)
            if len(self.decode_s) % PROGRESS_EVERY == 0:
                log.info("scan %d", len(self.decode_s))
            yield scan


def ms_summary(seconds: list[float]) -> dict[str, float]:
    values = 1e3 * np.array(seconds)
    return {
        "mean": float(values.mean()),
        "p95": float(np.percentile(values, 95)),
        "max": float(values.max()),
    }


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("config", type=Path)
    parser.add_argument("--max-scans", type=int, default=None, help="stop after N scans")
    parser.add_argument(
        "--sums",
        type=Path,
        default=Path("data/SHA256SUMS"),
        help="checksum file that must list the input bag",
    )
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")

    config = OdometryConfig.model_validate(load_yaml(args.config))
    # Fails before any work if the input is not checksummed (KeyError).
    input_sha256 = recorded_sha256(config.bag, args.sums)
    commit, dirty = git_commit(), git_dirty()
    if dirty:
        log.warning("uncommitted changes: this run is not reproducible from its commit")
    started = datetime.now(UTC)
    run_id = f"{args.config.stem}_{started:%Y%m%dT%H%M%SZ}_{commit[:7]}"
    out = config.output_dir / run_id
    out.mkdir(parents=True, exist_ok=False)  # never overwrite an earlier run
    log.info("run %s", out)

    scans = TimedScans(config, args.max_scans)
    t0 = time.perf_counter()
    trajectory, stats = run_kiss_icp(scans, config.kiss_icp, world_frame="odom")
    wall_s = time.perf_counter() - t0

    write_tum(trajectory, out / "trajectory.tum")
    shutil.copyfile(args.config, out / "config.yaml")
    span_s = (int(trajectory.stamps_ns[-1]) - int(trajectory.stamps_ns[0])) / 1e9
    record: dict[str, Any] = {
        "run_id": run_id,
        "created_utc": started.isoformat(timespec="seconds"),
        "command": " ".join(["m3dgr-kiss-icp", *(sys.argv[1:] if argv is None else argv)]),
        "git_commit": commit,
        "git_dirty": dirty,
        "input": {
            "bag": config.bag.as_posix(),
            # Looked up, not recomputed: `sha256sum -c` checks the file itself.
            "sha256_recorded": input_sha256,
            "topic": config.topic,
            "max_scans": args.max_scans,
        },
        "versions": {
            "kiss-icp": version("kiss-icp"),
            "numpy": version("numpy"),
            "python": platform.python_version(),
            "platform": platform.platform(),
        },
        "scans": len(stats),
        "points_per_scan_mean": {
            "zero_points_removed": float(np.mean(scans.n_zero_points)),
            "input": float(np.mean([s.n_input for s in stats])),
            "after_range_filter": float(np.mean([s.n_after_range_filter for s in stats])),
            "used_for_registration": float(np.mean([s.n_registration for s in stats])),
        },
        "timing": {
            "decode_ms": ms_summary(scans.decode_s),
            "register_ms": ms_summary([s.register_s for s in stats]),
            "wall_s": wall_s,
            "sequence_s": span_s,
            # Above 1: registration alone keeps up with the sensor.
            "register_realtime_factor": span_s / sum(s.register_s for s in stats),
        },
    }
    (out / "run.json").write_text(json.dumps(record, indent=2) + "\n", newline="\n")
    log.info("done: %d poses over %.1f s of data in %.1f s", len(trajectory), span_s, wall_s)


if __name__ == "__main__":
    main()
