#!/usr/bin/env bash
# Build in a separate, new workspace only. No device access or ROS nodes.
set -eo pipefail
src=$(cd "$(dirname "$0")/.." && pwd -P)
if [[ "$src" != "$HOME/path_dry_ws/src" || ! -d "$src/path_ladrc/.git" ]]; then
  echo 'Use a separate clone at ~/path_dry_ws/src/path_ladrc' >&2
  exit 1
fi
cd "$src"
branch=experiment/path-ladrc-current-dry-run
fetch_pinned() {
  local name=$1 expected=$2
  if [[ ! -e "$name" ]]; then
    git clone --single-branch -b "$branch" "https://github.com/shozawakoki/$name.git" "$name"
  fi
  if [[ ! -d "$name/.git" || "$(git -C "$name" rev-parse HEAD)" != "$expected" || -n "$(git -C "$name" status --porcelain --untracked-files=no)" ]]; then
    echo "Unexpected checkout or tracked changes in $name. Nothing overwritten." >&2
    exit 1
  fi
}
fetch_pinned zlac8015d_hardware c9943a7fbe9e1b0287bfd7aacf58bc688d96cecf
fetch_pinned zlac8015d_can_bringup 31e27efcf0fb443f278e16a4afb3577e607488aa
python3 path_ladrc/dry_monitor.py --verify zlac8015d_hardware
python3 path_ladrc/verify_capture.py zlac8015d_hardware
python3 -m unittest discover -s zlac8015d_can_bringup/tests -p 'test_path_current_dry.py' -v
bash path_ladrc/check.sh
source /opt/ros/humble/setup.bash
cd ..
colcon build --base-paths src/path_ladrc src/zlac8015d_hardware src/zlac8015d_can_bringup \
  --symlink-install --packages-select zlac8015d_hardware zlac_can_bringup path_ladrc
source install/local_setup.bash
for pkg in zlac8015d_hardware zlac_can_bringup path_ladrc; do
  prefix=$(ros2 pkg prefix "$pkg")
  echo "$pkg $prefix"
  [[ "$prefix" == "$PWD/install/$pkg" ]] || exit 1
done
ros2 launch zlac_can_bringup path_current_dry.launch.py --show-args
echo 'Prepared. No driver or simulation has been launched.'
