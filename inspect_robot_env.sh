#!/usr/bin/env bash
# Inspection only. Do not source this file. Do not change the caller's shell.
(
set -eo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)
if [[ $# -ne 0 ]]; then echo 'Usage: bash inspect_robot_env.sh' >&2; exit 2; fi
for key in ZLAC_CONTROL_MODE ZLAC_WHEEL_NO_CURRENT_SLEW ZLAC_WHEEL_ESO_USE_COMMAND; do
  if [[ -n "${!key:-}" ]]; then
    echo "CHECK: parent shell sets $key (ignored in this isolated inspection)" >&2
  fi
done
/usr/bin/env -i HOME="$HOME" USER="${USER:-$(id -un)}" LANG=C.UTF-8 \
  PATH=/usr/bin:/bin PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 \
  /bin/bash --noprofile --norc -c '
    set -eo pipefail
    script_dir="$1"
    cd "$HOME"
    source /opt/ros/humble/setup.bash
    source "$HOME/ros2_ws/install/local_setup.bash"
    /usr/bin/python3 "$script_dir/inspect_current.py" --workspace "$HOME/ros2_ws" --isolated
  ' bash "$here"
)
