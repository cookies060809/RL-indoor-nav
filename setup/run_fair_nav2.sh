#!/usr/bin/env bash
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$ROOT/setup/workspaces.sh"
source "$ROOT/ros2_ws/install/setup.bash"
exec ros2 launch project_bringup fair_local.launch.py "project_root:=$ROOT" local_controller:=nav2 "$@"
