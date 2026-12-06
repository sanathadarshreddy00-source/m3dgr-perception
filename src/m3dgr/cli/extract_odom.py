"""Extract onboard wheel odometry (``/odom``) from a ROS bag to TUM format.

Writes a new folder ``<output_dir>/<config name>_<UTC time>_<commit>/`` with:

- ``trajectory.tum``: ``T_<world_frame>_<body_frame>``,
- ``config.yaml``: a copy of the config file,
- ``run.json``: commit, input checksum, versions, pose count, path length, and span.

Usage:
    uv run m3dgr-extract-odom configs/odom/outdoor01.yaml
"""

from __future__ import annotations

import argparse
import json
import logging
import platform
import shutil
import sys
from datetime import UTC, datetime
from importlib.metadata import version
from pathlib import Path
from typing import Any, Self

import numpy as np
from pydantic import BaseModel, ConfigDict, model_validator

from m3dgr.io.config import load_yaml
from m3dgr.io.odom import read_odom_trajectory
from m3dgr.io.provenance import git_commit, git_dirty, recorded_sha256
from m3dgr.io.tum import write_tum

log = logging.getLogger(__name__)


class ExtractOdomConfig(BaseModel):
    """Strict configuration for extracting wheel odometry from a ROS bag."""

    model_config = ConfigDict(extra="forbid", frozen=True)

    bag: Path
    topic: str
    world_frame: str
    body_frame: str
    output_dir: Path

    @model_validator(mode="after")
    def _check_strings(self) -> Self:
        for name, val in (
            ("topic", self.topic),
            ("world_frame", self.world_frame),
            ("body_frame", self.body_frame),
        ):
            if not val.strip():
                raise ValueError(f"{name} must not be empty")
        return self


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("config", type=Path)
    parser.add_argument(
        "--sums",
        type=Path,
        default=Path("data/SHA256SUMS"),
        help="checksum file that must list the input bag",
    )
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")

    config = ExtractOdomConfig.model_validate(load_yaml(args.config))
    input_sha256 = recorded_sha256(config.bag, args.sums)
    commit, dirty = git_commit(), git_dirty()
    if dirty:
        log.warning("uncommitted changes: this run is not reproducible from its commit")

    started = datetime.now(UTC)
    run_id = f"{args.config.stem}_{started:%Y%m%dT%H%M%SZ}_{commit[:7]}"
    out = config.output_dir / run_id
    out.mkdir(parents=True, exist_ok=False)
    log.info("run %s", out)

    trajectory = read_odom_trajectory(
        config.bag,
        topic=config.topic,
        world_frame=config.world_frame,
        body_frame=config.body_frame,
    )
    write_tum(trajectory, out / "trajectory.tum")
    shutil.copyfile(args.config, out / "config.yaml")

    xyz = trajectory.T_world_body[:, :3, 3]
    path_length_m = float(np.linalg.norm(np.diff(xyz, axis=0), axis=1).sum())
    end_dist_m = float(np.linalg.norm(xyz[-1] - xyz[0]))
    span_s = (int(trajectory.stamps_ns[-1]) - int(trajectory.stamps_ns[0])) / 1e9

    record: dict[str, Any] = {
        "run_id": run_id,
        "created_utc": started.isoformat(timespec="seconds"),
        "command": " ".join(["m3dgr-extract-odom", *(sys.argv[1:] if argv is None else argv)]),
        "git_commit": commit,
        "git_dirty": dirty,
        "input": {
            "bag": config.bag.as_posix(),
            "sha256_recorded": input_sha256,
            "topic": config.topic,
        },
        "versions": {
            "numpy": version("numpy"),
            "scipy": version("scipy"),
            "python": platform.python_version(),
            "platform": platform.platform(),
        },
        "poses": len(trajectory),
        "span_s": span_s,
        "path_length_m": path_length_m,
        "end_distance_from_start_m": end_dist_m,
    }
    (out / "run.json").write_text(json.dumps(record, indent=2) + "\n", newline="\n")
    log.info(
        "done: %d poses, path=%.2f m, end_dist=%.2f m",
        len(trajectory),
        path_length_m,
        end_dist_m,
    )


if __name__ == "__main__":
    main()
