#!/usr/bin/env bash
# Batch-evaluate home-map goals in Gazebo with a fresh stack per episode.
# Wrapping the interpreter matters: eval_home_goals.py needs rclpy from the
# system Python, while the project venv deliberately does not ship it.
# Usage: ./setup/run_eval_home.sh --stack ppo --goals=0.2,-3.5 --starts=-4.2,-1.5,0.0
# Negative values need the --opt=value form, otherwise argparse reads them as flags.
set -eo pipefail
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
source "$ROOT/setup/workspaces.sh"
exec /usr/bin/python3 "$ROOT/setup/eval_home_goals.py" "$@"
