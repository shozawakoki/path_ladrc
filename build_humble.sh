#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "$0")" && pwd)
if [[ $(basename "$(dirname "$root")") != src ]]; then
  echo "Clone into <workspace>/src/path_ladrc" >&2
  exit 1
fi
source /opt/ros/humble/setup.bash
cd "$root/../.."
colcon build --packages-select path_ladrc --symlink-install
source install/setup.bash
ros2 pkg executables path_ladrc
ros2 launch path_ladrc trial.launch.py --show-args
echo 'No robot node has been started.'
