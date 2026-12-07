#!/usr/bin/env bash
# Benchmark C++ vs Python ROS 2 Livox preprocessing at 1.0x real-time playback.
#
# Usage:
#   bash scripts/benchmark_livox_preprocess.sh <mid360|avia> [duration_s]
set -euo pipefail

SENSOR="${1:-}"
DURATION="${2:-120}"

case "${SENSOR}" in
  mid360 | avia)
    LIDAR_TOPIC="/livox/${SENSOR}/lidar"
    ;;
  *)
    echo "Usage: bash scripts/benchmark_livox_preprocess.sh <mid360|avia> [duration_s]" >&2
    exit 2
    ;;
esac

GIT_SHA="$(git rev-parse --short HEAD)"
RUN_UTC="$(date -u +%Y%m%dT%H%M%SZ)"
OUT_DIR="outputs/benchmarks/${SENSOR}_${RUN_UTC}_${GIT_SHA}"
mkdir -p "${OUT_DIR}"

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
  for _ in 1 2 3 4; do
    kill -0 \"\${pid}\" 2>/dev/null || break
    sleep 0.5
  done
  kill -KILL \"\${pid}\" 2>/dev/null || true
  wait \"\${pid}\" 2>/dev/null || true
}

echo '=== Benchmarking C++ LifecycleNode (${SENSOR}, ${DURATION}s @ 1.0x) ==='
/opt/m3dgr_ros_ws/install/m3dgr_livox_preprocess/lib/m3dgr_livox_preprocess/livox_preprocess_node \
  --ros-args --params-file /ws/ros2_ws/src/m3dgr_livox_preprocess/config/${SENSOR}.yaml \
  -p stats_json_path:=/ws/${OUT_DIR}/cpp_stats.json \
  > /ws/${OUT_DIR}/cpp_node.log 2>&1 &
CPP_PID=\$!

sleep 2
ros2 lifecycle set /m3dgr_livox_preprocess configure
ros2 lifecycle set /m3dgr_livox_preprocess activate

timeout -s TERM ${DURATION}s ros2 bag play /ws/data/interim/Outdoor01_ros2 \
  --storage mcap \
  --clock 200 \
  --rate 1.0 \
  --topics ${LIDAR_TOPIC} \
  > /ws/${OUT_DIR}/cpp_bag.log 2>&1 || true

sleep 1
ros2 lifecycle set /m3dgr_livox_preprocess deactivate || true
ros2 lifecycle set /m3dgr_livox_preprocess shutdown || true
stop_pid \${CPP_PID}

echo '=== Benchmarking Python rclpy node (${SENSOR}, ${DURATION}s @ 1.0x) ==='
python3 -u /ws/scripts/ros2_python_livox_preprocess.py \
  --sensor ${SENSOR} \
  --stats-json /ws/${OUT_DIR}/python_stats.json \
  > /ws/${OUT_DIR}/python_node.log 2>&1 &
PY_PID=\$!

sleep 2
timeout -s TERM ${DURATION}s ros2 bag play /ws/data/interim/Outdoor01_ros2 \
  --storage mcap \
  --clock 200 \
  --rate 1.0 \
  --topics ${LIDAR_TOPIC} \
  > /ws/${OUT_DIR}/python_bag.log 2>&1 || true

sleep 1
stop_pid \${PY_PID}
"

echo "Benchmark finished -> ${OUT_DIR}"
