#!/usr/bin/env bash
# Test-compiles the ROS 2 code against stub headers (checks syntax, types and printf formats only),
# on a machine without ROS 2. NOT a replacement for a real `colcon build` on the Pi.
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
STUB="$ROOT/ci/ros_stubs/include"
python3 "$ROOT/ci/gen_msg_stubs.py" "$ROOT/ros2/robot_core_msgs" "$STUB"
FLAGS=(-std=c++17 -fsyntax-only -Wall -Wextra -Wpedantic -Werror -Wformat=2 -Wno-format-zero-length
       -I"$STUB" -I"$ROOT/rc_host/include")
for f in "$ROOT/ros2/robot_core_bridge/src/bridge_node.cpp" \
         "$ROOT/ros2/robot_core_hardware/src/robot_core_system.cpp"; do
  g++ "${FLAGS[@]}" -I"$ROOT/ros2/robot_core_hardware/include" "$f"
  echo "OK  ${f#$ROOT/}"
done
