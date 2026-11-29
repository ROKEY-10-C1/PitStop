#!/usr/bin/env bash
set -eu
here="$(cd "$(dirname "$0")" && pwd)"
isaac="${ISAAC_SIM_ROOT:-$HOME/isaacsim}"
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export LD_LIBRARY_PATH="$isaac/exts/isaacsim.ros2.bridge/jazzy/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
unset PYTHONPATH AMENT_PREFIX_PATH
exec "$isaac/python.sh" -B "$here/main.py" "$@"
