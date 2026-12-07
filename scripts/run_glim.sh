#!/usr/bin/env bash
# Prepare PointCloud2 MCAP cache and run headless GLIM (CPU mode) on Outdoor01.
#
# Usage:
#   bash scripts/run_glim.sh <mid360|avia> [--max-scans N]
set -euo pipefail

SENSOR="${1:-}"
shift || true

case "${SENSOR}" in
  mid360 | avia)
    CONFIG_DIR="configs/glim/${SENSOR}"
    ;;
  *)
    echo "Usage: bash scripts/run_glim.sh <mid360|avia> [--max-scans N]" >&2
    exit 2
    ;;
esac

MAX_SCANS=""

while [ $# -gt 0 ]; do
  case "$1" in
    --max-scans)
      MAX_SCANS="${2:-}"
      shift 2
      ;;
    *)
      echo "Unknown option: $1" >&2
      exit 2
      ;;
  esac
done

GIT_COMMIT="$(git rev-parse HEAD)"
SHORT_SHA="$(git rev-parse --short HEAD)"
UTC_STAMP="$(date -u +%Y%m%dT%H%M%SZ)"
DIRTY_FLAG=""
if [ -n "$(git status --porcelain)" ]; then
  DIRTY_FLAG="--git-dirty"
fi

RUN_DIR="outputs/glim/${SENSOR}_${UTC_STAMP}_${SHORT_SHA}"
mkdir -p "${RUN_DIR}/dump"

MAX_FLAG=""
if [ -n "${MAX_SCANS}" ]; then
  CACHE_DIR="${RUN_DIR}/bag_cache"
  MAX_FLAG="--max-scans ${MAX_SCANS}"
else
  CACHE_DIR="outputs/glim/_cache/${SENSOR}"
fi

uv run python scripts/prepare_glim_bag.py prepare \
  --sensor "${SENSOR}" \
  --output "${CACHE_DIR}" \
  ${MAX_FLAG}

T0="$(date +%s)"
MSYS_NO_PATHCONV=1 docker compose run --rm -T glim bash -c \
  "source /opt/ros/jazzy/setup.bash && ros2 run glim_ros glim_rosbag /ws/${CACHE_DIR} --ros-args -p config_path:=/ws/${CONFIG_DIR} -p dump_path:=/ws/${RUN_DIR}/dump -p auto_quit:=true" \
  2>&1 | tee "${RUN_DIR}/glim.log"
T1="$(date +%s)"
WALL_S="$((T1 - T0))"

uv run python scripts/prepare_glim_bag.py finalize \
  --sensor "${SENSOR}" \
  --run-dir "${RUN_DIR}" \
  --config-dir "${CONFIG_DIR}" \
  --bag-cache "${CACHE_DIR}" \
  --git-commit "${GIT_COMMIT}" \
  ${DIRTY_FLAG} \
  --wall-time-s "${WALL_S}"
