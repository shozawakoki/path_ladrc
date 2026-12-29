#!/usr/bin/env bash
# Stage a fresh, independent package. Never source vehicle overlays.
set -eo pipefail
if [[ $# -ne 1 ]]; then echo "usage: bash indoor_bench.sh SHADOW_TRIAL_DIR" >&2; exit 2; fi
base=$(cd "$(dirname "$0")" && pwd -P)
trial=$(realpath -e "$1")
mkdir -p "$HOME/ladrc_trials"
run=$(mktemp -d "$HOME/ladrc_trials/bench_XXXXXXXX")
echo "Bench directory: $run"
cd "$base"
python3 indoor_current.py "$trial" --root "$run"
trace=("$run"/*/trace.txt)
[[ ${#trace[@]} == 1 && -f ${trace[0]} ]]
pkg="$run/ws/src/axle_current_bench"
mkdir -p "$pkg"
cp integration/{current_gate,path_current_port}.hpp integration/bench/{bench.hpp,plugins.cpp,CMakeLists.txt,system.xml,controller.xml,bench.yaml,bench.launch.py} "$pkg/"
cp integration/bench/package.xml.in "$pkg/package.xml"
cd "$run/ws"
env -i HOME="$HOME" USER="$(id -un)" LANG=C.UTF-8 PATH=/usr/local/bin:/usr/bin:/bin \
  AXLE_REPLAY="${trace[0]}" ROS_DOMAIN_ID=93 ROS_LOCALHOST_ONLY=1 bash --noprofile --norc -ec '
source /opt/ros/humble/setup.bash
colcon build --base-paths src --packages-select axle_current_bench
source install/local_setup.bash
[[ $(ros2 pkg prefix axle_current_bench) == "$PWD/install/axle_current_bench" ]]
nodes=$(ros2 node list --no-daemon --spin-time 2)
if [[ -n "$nodes" ]]; then echo "Domain 93 occupied: $nodes" >&2; exit 3; fi
echo "Memory replay only. Wait for BENCH_COMPLETE, then Ctrl+C."
ros2 launch axle_current_bench bench.launch.py
' 2>&1 | tee "$run/ros.log"
