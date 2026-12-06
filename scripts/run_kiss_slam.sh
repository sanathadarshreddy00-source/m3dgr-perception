#!/usr/bin/env bash
# Run KISS-SLAM inside the isolated Python 3.12 Docker container on Outdoor01.
#
# Usage: bash scripts/run_kiss_slam.sh <mid360|avia> [--max-scans N]
set -euo pipefail

SENSOR="${1:-}"
shift || true

case "${SENSOR}" in
  mid360 | avia)
    CONFIG="configs/kiss_slam/${SENSOR}.yaml"
    ;;
  *)
    echo "Usage: bash scripts/run_kiss_slam.sh <mid360|avia> [--max-scans N]" >&2
    exit 2
    ;;
esac

GIT_COMMIT="$(git rev-parse HEAD)"
DIRTY_FLAG=""
if [ -n "$(git status --porcelain)" ]; then
  DIRTY_FLAG="--git-dirty"
fi

MSYS_NO_PATHCONV=1 docker compose run --rm -T kiss-slam \
  python3 -u /ws/scripts/container_kiss_slam.py \
  "/ws/${CONFIG}" \
  --sums /ws/data/SHA256SUMS \
  --git-commit "${GIT_COMMIT}" \
  ${DIRTY_FLAG} \
  "$@"
