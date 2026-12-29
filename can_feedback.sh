#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
env -i HOME="$HOME" USER="$(id -un)" LANG=C.UTF-8 PATH=/usr/local/bin:/usr/bin:/bin \
  ROS_DOMAIN_ID=95 ROS_LOCALHOST_ONLY=1 bash --noprofile --norc -ec '
source /opt/ros/humble/setup.bash
nodes=$(ros2 node list --no-daemon --spin-time 2)
if [[ -n "$nodes" ]]; then echo "Domain 95 occupied: $nodes" >&2; exit 3; fi
python3 can_feedback.py "$@"
' bash "$@"
