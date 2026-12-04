#!/usr/bin/env bash
# OmniGraph 셀 standalone 실행기. ROS2 브리지 내장 Jazzy 라이브러리를 프로세스 시작 전에 경로에 넣는다.
# (실행 중에 ros_env.py로 미리 올리는 방식은 체결 장면을 렌더할 때 Isaac이 죽는다.)
#   ./isaac/run.sh [--build] [--gui [--play]] [--t-max 400]
#   ./isaac/run.sh --isaac      # Isaac Sim 앱(GUI)을 같은 환경으로 띄움 → cell_scene.usda 열고 Play
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ISAAC="${ISAAC_SIM:-${ISAAC_SIM_ROOT:-$HOME/isaacsim}}"
export ISAAC_SIM="$ISAAC"   # Isaac 안 코드(common/paths.py)도 같은 위치를 쓴다
LIB="$ISAAC/exts/isaacsim.ros2.bridge/jazzy/lib"
[ -d "$LIB" ] || { echo "ROS2 브리지 lib 없음: $LIB (ISAAC_SIM 확인)" >&2; exit 1; }
# 시스템 ROS를 source한 셸이어도 Isaac 안에서는 내장 Jazzy만 쓴다
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH CMAKE_PREFIX_PATH
export ROS_DISTRO=jazzy RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export LD_LIBRARY_PATH="$LIB${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export PYTHONUNBUFFERED=1
# 셀 그래프(build_cell_graph.py DOMAIN_ID)와 Isaac 안 rclpy 노드(배출구 카메라·비전 클라이언트·체결 모니터)를
# 같은 도메인에 둔다. 그래프는 CN7_ROS_DOMAIN만 보고 rclpy는 ROS_DOMAIN_ID만 보므로 둘을 맞춘다(2026-12-02, 103 전환 때 어긋남).
export CN7_ROS_DOMAIN="${CN7_ROS_DOMAIN:-103}"
export ROS_DOMAIN_ID="$CN7_ROS_DOMAIN"
# 장착 셀은 검증된 고정 셀(티칭 + 레이저)로 돈다. wheel_cell 모듈이 import될 때 읽으므로 시작 전에 정한다.
REPO="$(dirname "$HERE")"
export CELL_CONFIG="${CELL_CONFIG:-$REPO/isaac/data/mount/config/fixed.json}"
if [ "${1:-}" = "--isaac" ]; then
    shift
    exec "$ISAAC/isaac-sim.sh" "$@"
fi
exec "$ISAAC/python.sh" "$HERE/run_headless.py" "$@"
