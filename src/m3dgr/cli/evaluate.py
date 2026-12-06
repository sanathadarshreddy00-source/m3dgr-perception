"""Evaluate one estimated trajectory against the cleaned reference and save plots.

Writes a new folder ``<output_dir>/<config name>_<UTC time>_<commit>/`` with:

- ``metrics.json``: alignment, whole-sequence ATE, segment ATE, and RPE metrics,
- ``config.yaml``: a copy of the config file,
- ``run.json``: commit, input checksums, versions, and generated plot paths,
- ``plots/``: ``trajectory_xy.png``, ``ate_over_time.png``, ``error_breakdown.png``.

Usage:
    uv run m3dgr-evaluate configs/evaluation/kiss_icp_mid360.yaml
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
from typing import Any

from m3dgr.io.config import load_yaml
from m3dgr.io.odom import read_odom_speeds
from m3dgr.io.provenance import git_commit, git_dirty, recorded_sha256
from m3dgr.io.tum import read_reference_triplets, read_tum
from m3dgr.pipelines.evaluation import (
    EvaluationConfig,
    evaluate_trajectory,
    metrics_to_dict,
)
from m3dgr.pipelines.plots import save_evaluation_plots

log = logging.getLogger(__name__)


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("config", type=Path)
    parser.add_argument(
        "--sums",
        type=Path,
        default=Path("data/SHA256SUMS"),
        help="checksum file that must list the input bag and reference trajectory",
    )
    args = parser.parse_args(argv)
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")

    config = EvaluationConfig.model_validate(load_yaml(args.config))
    # Fail before doing work if raw inputs are not listed in SHA256SUMS.
    bag_sha256 = recorded_sha256(config.bag, args.sums)
    ref_sha256 = recorded_sha256(config.reference_txt, args.sums)
    commit, dirty = git_commit(), git_dirty()
    if dirty:
        log.warning("uncommitted changes: this run is not reproducible from its commit")

    started = datetime.now(UTC)
    run_id = f"{args.config.stem}_{started:%Y%m%dT%H%M%SZ}_{commit[:7]}"
    out = config.output_dir / run_id
    out.mkdir(parents=True, exist_ok=False)
    log.info("run %s", out)

    reference, raw_ref_rows = read_reference_triplets(config.reference_txt)
    estimate = read_tum(
        config.estimate_tum,
        world_frame=config.estimate_world_frame,
        body_frame=config.estimate_body_frame,
    )
    odom_t_ns, odom_v_mps, odom_w_radps = read_odom_speeds(config.bag, config.odom_topic)

    outputs = evaluate_trajectory(
        reference,
        estimate,
        odom_t_ns,
        odom_v_mps,
        odom_w_radps,
        with_scale=config.with_scale,
        lever_arm_body_m=config.lever_arm_body_m,
        rpe_deltas_m=[float(d) for d in config.rpe_deltas_m],
        segment_thresholds=config.segment_thresholds,
    )
    plot_paths = save_evaluation_plots(outputs, out / "plots", title_prefix=args.config.stem)

    metrics = metrics_to_dict(outputs)
    metrics["reference_raw_rows"] = raw_ref_rows
    metrics["reference_triplets"] = len(reference)
    metrics["estimate_poses"] = len(estimate)
    (out / "metrics.json").write_text(json.dumps(metrics, indent=2) + "\n", newline="\n")
    shutil.copyfile(args.config, out / "config.yaml")

    record: dict[str, Any] = {
        "run_id": run_id,
        "created_utc": started.isoformat(timespec="seconds"),
        "command": " ".join(["m3dgr-evaluate", *(sys.argv[1:] if argv is None else argv)]),
        "git_commit": commit,
        "git_dirty": dirty,
        "input": {
            "estimate_tum": config.estimate_tum.as_posix(),
            "reference_txt": config.reference_txt.as_posix(),
            "reference_sha256_recorded": ref_sha256,
            "bag": config.bag.as_posix(),
            "bag_sha256_recorded": bag_sha256,
            "odom_topic": config.odom_topic,
        },
        "versions": {
            "numpy": version("numpy"),
            "scipy": version("scipy"),
            "matplotlib": version("matplotlib"),
            "python": platform.python_version(),
            "platform": platform.platform(),
        },
        "plots": [p.relative_to(out).as_posix() for p in plot_paths],
    }
    (out / "run.json").write_text(json.dumps(record, indent=2) + "\n", newline="\n")
    log.info(
        "done: ATE RMS=%.4f m (median=%.4f m) over %d matched poses",
        outputs.ate.rms_m,
        outputs.ate.median_m,
        len(outputs.matched),
    )


if __name__ == "__main__":
    main()
