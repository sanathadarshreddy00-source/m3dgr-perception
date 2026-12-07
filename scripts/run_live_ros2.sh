#!/usr/bin/env bash
# Single-command live ROS 2 localisation: C++ Lifecycle preprocess + FAST-LIO2 on Outdoor01.
#
# Usage:
#   bash scripts/run_live_ros2.sh <mid360|avia> [playback_rate]
set -euo pipefail

SENSOR="${1:-}"
RATE="${2:-1.0}"

case "${SENSOR}" in
  mid360)
    BODY_FRAME="mid360_imu"
    BAG_TOPICS="/livox/mid360/lidar /livox/mid360/imu"
    ;;
  avia)
    BODY_FRAME="avia_imu"
    BAG_TOPICS="/livox/avia/lidar /livox/avia/imu"
    ;;
  *)
    echo "Usage: bash scripts/run_live_ros2.sh <mid360|avia> [playback_rate]" >&2
    exit 2
    ;;
esac

GIT_SHA="$(git rev-parse --short HEAD)"
DIRTY=""
if [ -n "$(git status --porcelain)" ]; then
  DIRTY="-dirty"
fi
RUN_UTC="$(date -u +%Y%m%dT%H%M%SZ)"
RUN_DIR="outputs/live_ros2/${SENSOR}_${RUN_UTC}_${GIT_SHA}"
mkdir -p "${RUN_DIR}"

START_NS="$(date +%s%N)"

MSYS_NO_PATHCONV=1 docker compose run --rm -T ros bash -c "
set -euo pipefail
set +u
source /opt/ros/jazzy/setup.bash
source /opt/fast_lio_ws/install/setup.bash
source /opt/m3dgr_ros_ws/install/setup.bash
set -u

stop_pid() {
  local pid=\"\$1\"
  kill -TERM \"\${pid}\" 2>/dev/null || true
  for _ in 1 2 3 4 5 6; do
    kill -0 \"\${pid}\" 2>/dev/null || break
    sleep 0.5
  done
  kill -KILL \"\${pid}\" 2>/dev/null || true
  wait \"\${pid}\" 2>/dev/null || true
}

ros2 launch m3dgr_livox_preprocess live_localisation.launch.py \
  sensor:=${SENSOR} \
  stats_json_path:=/ws/${RUN_DIR}/cpp_preprocess_stats.json \
  enable_fast_lio:=true \
  > /ws/${RUN_DIR}/launch.log 2>&1 &
LAUNCH_PID=\$!

python3 -u /ws/scripts/ros2_fast_lio2_bridge.py \
  --odom-topic /Odometry \
  --out-tum /ws/${RUN_DIR}/trajectory.tum \
  --world-frame camera_init \
  --body-frame ${BODY_FRAME} \
  > /ws/${RUN_DIR}/bridge.log 2>&1 &
BRIDGE_PID=\$!

# Wait for Lifecycle node to reach active state and FAST-LIO2 to initialize.
sleep 5
ros2 bag play /ws/data/interim/Outdoor01_ros2 \
  --storage mcap \
  --clock 200 \
  --rate ${RATE} \
  --topics ${BAG_TOPICS} \
  > /ws/${RUN_DIR}/bag_play.log 2>&1

sleep 3
ros2 lifecycle set /m3dgr_livox_preprocess deactivate >/dev/null 2>&1 || true
stop_pid \${BRIDGE_PID}
stop_pid \${LAUNCH_PID}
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
    'pipeline': 'm3dgr_livox_preprocess (C++ Lifecycle) + FAST-LIO2',
    'bag': 'data/interim/Outdoor01_ros2',
    'elapsed_s': float('${ELAPSED_S}'),
}, indent=2) + '\n', newline='\n')
"

echo "Completed live ROS 2 ${SENSOR} run -> ${RUN_DIR}"
