#!/usr/bin/env bash
# Source the course workspace (wpr_simulation2) wherever it is installed.
#
# The course package is not part of this repository and its install prefix has
# moved twice on the VM (~/ROS2hw, ~/ros2_ws, ~/ros2), so a single hardcoded
# path silently produces "package 'wpr_simulation2' not found" at launch time.
# Override with WPR_WS=<dir containing install/setup.bash>.
for candidate in "${WPR_WS:-}" "$HOME/ros2" "$HOME/ros2/ros2_ws" "$HOME/ros2_ws" \
                 "$HOME/ROS2hw/ros2_ws" "$HOME/ROS2hw"; do
  if [[ -n "$candidate" && -f "$candidate/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "$candidate/install/setup.bash"
    break
  fi
done
