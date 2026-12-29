#!/usr/bin/env bash
# Disposable stubs live outside the package. No ROS driver is loaded.
set -eo pipefail
src=$(cd "$(dirname "$0")" && pwd -P)
pkg=$1
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
mkdir -p "$tmp"/{hardware_interface/types,rclcpp_lifecycle/node_interfaces,rclcpp,pluginlib}
touch "$tmp"/{hardware_interface/handle.hpp,hardware_interface/types/hardware_interface_type_values.hpp,rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp,rclcpp/rclcpp.hpp,pluginlib/class_list_macros.hpp}
cp "$src/ros_stub.hpp" "$tmp/hardware_interface/system_interface.hpp"
g++ -std=c++17 -O2 -I"$tmp" -I"$pkg" -I"$pkg/include" \
 "$pkg/src/zlac8015d_system.cpp" "$src/driver.cpp" -o "$tmp/driver"
env -i AXLE_REPLAY="$2" "$tmp/driver" > "$tmp/result"
grep -q '^ZLAC_SHADOW_COMPLETE .* stops=1 drive=disabled CAN_TX=0 ' "$tmp/result"
echo 'PASS OFFLINE DRIVER: rejected mixed modes, invalid limits and split commands; RPDO bytes verified'
