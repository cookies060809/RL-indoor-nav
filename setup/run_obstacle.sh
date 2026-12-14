#!/usr/bin/env bash
# Spawn and drive the moving obstacle inside an already running Gazebo session.
# Usage: ./setup/run_obstacle.sh 'route:=-3.0,2.0;-3.0,-2.0' 'speed:=0.25'
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$ROOT/setup/workspaces.sh"
source "$ROOT/ros2_ws/install/setup.bash"
exec ros2 launch project_bringup moving_obstacle.launch.py "$@"
