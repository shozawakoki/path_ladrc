#!/usr/bin/env bash
# Standalone sensor-only tools. Keep the receiver's working directory.
set -eo pipefail
here=$(cd "$(dirname "$0")" && pwd -P)
exec /usr/bin/env -i HOME="$HOME" USER="${USER:-$(id -un)}" LANG=C.UTF-8 \
 PATH=/usr/bin:/bin ROS_DOMAIN_ID=92 ROS_LOCALHOST_ONLY=1 \
 /bin/bash --noprofile --norc -c '
 set -eo pipefail
 root="$1"
 shift
 source /opt/ros/humble/setup.bash
 source "$HOME/ros2_ws/install/local_setup.bash"
 case "${1:-}" in
  receiver)
    shift
    test -f examples/log_position.py || { echo "Run in the local UM982 repository"; exit 2; }
    exec python3 examples/log_position.py "$@" ;;
  courtyard-sensors) exec ros2 launch "$root/launch/orange_sensors.launch.py" imu:=true experiment:=true combine:=true wheel_input:=/path_ladrc/wheel_odom ;;
  axle-sensors) exec ros2 launch "$root/launch/orange_sensors.launch.py" imu:=true gnss:=true combine:=true ekf:=true wheel_input:=/path_ladrc/wheel_odom ;;
  wheel-sensors) exec ros2 launch "$root/launch/orange_sensors.launch.py" imu:=true gnss:=true combine:=true ekf:=true ;;
  probe) cd "$root"; exec python3 -c "from path_ladrc.probe import main; main()" --seconds 15 ;;
  sensors) exec ros2 launch "$root/launch/handpush.launch.py" ;;
  static|straight|turn|path) exec python3 "$root/outdoor_check.py" "$@" ;;
  topics) exec ros2 topic list -t ;;
  *) echo "Choose receiver, sensors, wheel-sensors, axle-sensors, courtyard-sensors, probe, topics, static, straight, turn or path"; exit 2 ;;
 esac
' bash "$here" "$@"
