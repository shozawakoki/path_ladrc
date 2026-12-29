#!/usr/bin/env bash
# No motor bringup, CAN setup, automatic arming or restart.
set -eo pipefail
cd "$(dirname "$0")"
case "${1:-}" in
  straight|square) route=$1; shift ;;
  *) echo 'Usage: bash field10.sh straight|square --trial N [--condition flat|loaded|grass] [--shadow | --arm --ekf-offset DX DY]' >&2; exit 2 ;;
esac
live=0
for arg in "$@"; do
  case "$arg" in
    --side|--side=*|--route|--route=*) echo 'Fixed 10 m preset; use outdoor_route.py for shorter distances' >&2; exit 2 ;;
    --shadow|--arm) live=1 ;;
  esac
done
if (( !live )); then exec python3 outdoor_route.py --route "$route" --side 10 "$@"; fi
exec /usr/bin/env -i HOME="$HOME" USER="${USER:-ubuntu}" LANG=C.UTF-8 PATH=/usr/bin:/bin \
 ROS_DOMAIN_ID=92 ROS_LOCALHOST_ONLY=1 /bin/bash --noprofile --norc -c '
 set -eo pipefail
 source /opt/ros/humble/setup.bash
 source "$HOME/ros2_ws/install/local_setup.bash"
 exec python3 -u outdoor_route.py --route "$1" --side 10 "${@:2}"
' bash "$route" "$@"
