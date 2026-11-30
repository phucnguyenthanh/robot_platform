#!/usr/bin/env bash
# Create/update a ROS 2 workspace containing robot_platform, and build it.
#   ./build_ws.sh [WS_DIR]        (default ~/ros2_ws)
set -euo pipefail
WS="${1:-$HOME/ros2_ws}"
DISTRO="${ROS_DISTRO:-lyrical}"
PLATFORM="$(cd "$(dirname "$0")/../.." && pwd)"

if [[ ! -f "/opt/ros/$DISTRO/setup.bash" ]]; then
  echo "ROS 2 $DISTRO is not installed (run pi_setup/scripts/install_ros2.sh)." >&2
  exit 1
fi
mkdir -p "$WS/src"
if [[ ! -e "$WS/src/robot_platform" ]]; then
  ln -s "$PLATFORM" "$WS/src/robot_platform"
fi
# shellcheck disable=SC1090
source "/opt/ros/$DISTRO/setup.bash"
cd "$WS"
rosdep install --from-paths src --ignore-src -y --rosdistro "$DISTRO" || \
  echo "WARNING: rosdep did not install every dependency (did you run 'rosdep update'?)" >&2
# The Pi 4 has 4 cores and 4-8 GB of RAM: limit the job count so the C++ build does not run out of memory
MAKEFLAGS="-j2" colcon build --symlink-install --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
echo
echo "Done. Use:  source $WS/install/setup.bash"
echo "Try connecting to the MCU:  rc_ctl info"
