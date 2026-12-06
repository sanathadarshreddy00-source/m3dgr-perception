#!/usr/bin/env bash
# Run FAST-LIO2 inside the ROS 2 Jazzy container on Outdoor01_ros2 for one sensor.
#
# Usage: bash scripts/run_fast_lio2.sh <mid360|avia> [playback_rate]
set -euo pipefail

SENSOR="${1:-}"
RATE="${2:-1.0}"

case "${SENSOR}" in
  mid360)
    CONFIG="configs/fast_lio2/mid360.yaml"
    BODY_FRAME="mid360_imu"
    BAG_TOPICS="/livox/mid360/lidar /livox/mid360/imu"
    RELAY_FLAG=""
    ;;
  avia)
    CONFIG="configs/fast_lio2/avia.yaml"
    BODY_FRAME="avia_imu"
    BAG_TOPICS="/livox/avia/lidar /livox/avia/imu"
    RELAY_FLAG="--relay-avia"
    ;;
  *)
    echo "Usage: bash scripts/run_fast_lio2.sh <mid360|avia> [playback_rate]" >&2
    exit 2
    ;;
esac

GIT_SHA="$(git rev-parse --short HEAD)"
DIRTY=""
if [ -n "$(git status --porcelain)" ]; then
  DIRTY="-dirty"
fi
RUN_UTC="$(date -u +%Y%m%dT%H%M%SZ)"
RUN_DIR="outputs/fast_lio2/${SENSOR}_${RUN_UTC}_${GIT_SHA}"
mkdir -p "${RUN_DIR}"
cp "${CONFIG}" "${RUN_DIR}/config.yaml"

START_NS="$(date +%s%N)"

MSYS_NO_PATHCONV=1 docker compose run --rm -T ros bash -c "
set -euo pipefail
set +u
source /opt/ros/jazzy/setup.bash
source /opt/fast_lio_ws/install/setup.bash
set -u

ros2 run fast_lio fastlio_mapping \
  --ros-args --params-file /ws/${CONFIG} \
  > /ws/${RUN_DIR}/fast_lio2.log 2>&1 &
LIO_PID=\$!

python3 -u /ws/scripts/ros2_fast_lio2_bridge.py \
  --odom-topic /Odometry \
  --out-tum /ws/${RUN_DIR}/trajectory.tum \
  --world-frame camera_init \
  --body-frame ${BODY_FRAME} \
  ${RELAY_FLAG} \
  > /ws/${RUN_DIR}/bridge.log 2>&1 &
BRIDGE_PID=\$!

sleep 2
ros2 bag play /ws/data/interim/Outdoor01_ros2 \
  --storage mcap \
  --clock 200 \
  --rate ${RATE} \
  --topics ${BAG_TOPICS} \
  > /ws/${RUN_DIR}/bag_play.log 2>&1

sleep 3
kill -INT \${BRIDGE_PID}
wait \${BRIDGE_PID} || true
kill -INT \${LIO_PID} || true
sleep 2
kill -TERM \${LIO_PID} 2>/dev/null || true
wait \${LIO_PID} 2>/dev/null || true
"

END_NS="$(date +%s%N)"
ELAPSED_S="$(uv run python -c "print(round((${END_NS} - ${START_NS}) / 1e9, 2))" 2>/dev/null || echo "0")"

uv run python -c "
import json
from pathlib import Path
Path('${RUN_DIR}/run.json').write_text(json.dumps({
    'sensor': '${SENSOR}',
    'playback_rate': float('${RATE}'),
    'git_sha': '${GIT_SHA}${DIRTY}',
    'utc': '${RUN_UTC}',
    'fast_lio_ros2_commit': '2fffc570a25d0df172720bac034fbdb6a13d2162',
    'bag': 'data/interim/Outdoor01_ros2',
    'config': '${CONFIG}',
    'elapsed_s': float('${ELAPSED_S}'),
}, indent=2) + '\n', newline='\n')
"

echo "Completed ${SENSOR} run -> ${RUN_DIR}"
