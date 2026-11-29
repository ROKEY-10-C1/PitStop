#!/usr/bin/env bash
# OmniGraph 셀 standalone 실행기. ROS2 브리지 내장 Jazzy 라이브러리를 프로세스 시작 전에 경로에 넣는다.
# (실행 중에 ros_env.py로 미리 올리는 방식은 체결 장면을 렌더할 때 Isaac이 죽는다.)
#   ./omnigraph/run.sh [--build] [--gui [--play]] [--t-max 400]
#   ./omnigraph/run.sh --isaac      # Isaac Sim 앱(GUI)을 같은 환경으로 띄움 → cell_scene.usda 열고 Play
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ISAAC="${ISAAC_SIM:-$HOME/isaacsim}"
LIB="$ISAAC/exts/isaacsim.ros2.bridge/jazzy/lib"
[ -d "$LIB" ] || { echo "ROS2 브리지 lib 없음: $LIB (ISAAC_SIM 확인)" >&2; exit 1; }
# 시스템 ROS를 source한 셸이어도 Isaac 안에서는 내장 Jazzy만 쓴다
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH CMAKE_PREFIX_PATH
export ROS_DISTRO=jazzy RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export LD_LIBRARY_PATH="$LIB${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONUNBUFFERED=1
# 장착 셀은 검증된 고정 셀(티칭 + 레이저)로 돈다. wheel_cell 모듈이 import될 때 읽으므로 시작 전에 정한다.
REPO="$(dirname "$HERE")"
export MOUNT_FIXED="${MOUNT_FIXED:-1}"
export CELL_CONFIG="${CELL_CONFIG:-$REPO/wheel_mount_sim/config/fixed.json}"
if [ "${1:-}" = "--isaac" ]; then
    shift
    exec "$ISAAC/isaac-sim.sh" "$@"
fi
exec "$ISAAC/python.sh" "$HERE/run_headless.py" "$@"
