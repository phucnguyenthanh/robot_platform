#!/usr/bin/env bash
# Installs ROS 2 Lyrical (ros-base, no GUI) + ros2_control on Ubuntu 26.04 arm64 (Pi 4).
# Following the official guide: https://docs.ros.org/en/lyrical/Installation/Ubuntu-Install-Debs.html
#   sudo ./install_ros2.sh
set -euo pipefail
DISTRO="${ROS_DISTRO:-lyrical}"

if [[ $EUID -ne 0 ]]; then
  echo "Run with sudo." >&2
  exit 1
fi
. /etc/os-release
if [[ "${VERSION_CODENAME:-}" != "resolute" ]]; then
  echo "WARNING: ROS 2 Lyrical has Tier 1 support on Ubuntu 26.04 (resolute); this machine is ${PRETTY_NAME}." >&2
fi

echo "== Locale UTF-8"
apt-get update
apt-get install -y locales
locale-gen en_US en_US.UTF-8
update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8

echo "== ROS 2 apt repository (ros2-apt-source)"
apt-get install -y software-properties-common curl
add-apt-repository -y universe
ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
  | grep -F "tag_name" | awk -F'"' '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo "${UBUNTU_CODENAME:-${VERSION_CODENAME}}")_all.deb"
dpkg -i /tmp/ros2-apt-source.deb

echo "== ROS 2 ${DISTRO} packages"
apt-get update
apt-get install -y \
  "ros-${DISTRO}-ros-base" \
  ros-dev-tools \
  "ros-${DISTRO}-ros2-control" \
  "ros-${DISTRO}-ros2-controllers" \
  "ros-${DISTRO}-xacro" \
  "ros-${DISTRO}-robot-state-publisher" \
  "ros-${DISTRO}-rosbag2" \
  "ros-${DISTRO}-rosbag2-storage-mcap" \
  build-essential cmake git

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  rosdep init
fi
echo "== Done. As a regular user, run:  rosdep update"
echo "   and add to ~/.bashrc:  source /opt/ros/${DISTRO}/setup.bash"
