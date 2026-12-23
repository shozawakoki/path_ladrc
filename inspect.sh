#!/usr/bin/env bash
# Read only. Pass each source checkout path as an argument.
set -u
for d in "$@"; do
  printf '\n--- %s ---\n' "$d"
  git -C "$d" rev-parse --show-toplevel
  git -C "$d" branch --show-current
  git -C "$d" rev-parse HEAD
  git -C "$d" status --short
  git -C "$d" diff --stat HEAD
done
printf 'ROS_DISTRO=%s\n' "${ROS_DISTRO:-unset}"
if command -v ros2 >/dev/null; then
  for p in zlac8015d_hardware zlac_can_bringup zlac8015d_can path_ladrc; do
    ros2 pkg prefix "$p"
  done
fi
