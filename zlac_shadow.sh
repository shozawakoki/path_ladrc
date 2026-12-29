#!/usr/bin/env bash
# Stage a fresh, independent package. Never source vehicle overlays.
set -eo pipefail
if [[ $# -ne 1 ]]; then echo "usage: bash zlac_shadow.sh SHADOW_TRIAL_DIR" >&2; exit 2; fi
base=$(cd "$(dirname "$0")" && pwd -P)
trial=$(realpath -e "$1")
mkdir -p "$HOME/ladrc_trials"
run=$(mktemp -d "$HOME/ladrc_trials/zlac_shadow_XXXXXXXX")
echo "Bench directory: $run"
cd "$base"
python3 indoor_current.py "$trial" --root "$run"
trace=("$run"/*/trace.txt)
[[ ${#trace[@]} == 1 && -f ${trace[0]} ]]
pkg="$run/ws/src/axle_current_bench"
python3 stage_zlac.py "$pkg"
bash test/zlac/offline.sh "$pkg" "${trace[0]}"
cd "$run/ws"
env -i HOME="$HOME" USER="$(id -un)" LANG=C.UTF-8 PATH=/usr/local/bin:/usr/bin:/bin \
  AXLE_REPLAY="${trace[0]}" ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1 bash --noprofile --norc -ec '
source /opt/ros/humble/setup.bash
colcon build --base-paths src --packages-select axle_current_bench
source install/local_setup.bash
[[ $(ros2 pkg prefix axle_current_bench) == "$PWD/install/axle_current_bench" ]]
lib="$PWD/install/axle_current_bench/lib/libaxle_memory.so"
nm -D --undefined-only "$lib" > ../imports.txt
if grep -E " U (socket|bind|write|read|send|sendto|sendmsg|ioctl)(@|$)" ../imports.txt; then
  echo "Unexpected device access symbol; refusing launch" >&2
  exit 4
fi
nodes=$(ros2 node list --no-daemon --spin-time 2)
if [[ -n "$nodes" ]]; then echo "Domain 94 occupied: $nodes" >&2; exit 3; fi
echo "Memory replay only. Wait for ZLAC_SHADOW_COMPLETE, then Ctrl+C."
ros2 launch axle_current_bench driver.launch.py
' 2>&1 | tee "$run/ros.log"
