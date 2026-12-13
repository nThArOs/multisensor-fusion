#!/usr/bin/env bash
# Installe ROS 2 Jazzy (+ Gazebo Harmonic via ros_gz) sur Ubuntu 24.04.
# Usage : install_ros.sh <paquets supplémentaires...>
set -euo pipefail
export DEBIAN_FRONTEND=noninteractive

apt-get update
apt-get install -y --no-install-recommends ca-certificates curl gnupg locales software-properties-common
locale-gen en_US.UTF-8
add-apt-repository -y universe

# Dépôt ROS 2 officiel (paquet ros2-apt-source).
ROS_APT_SOURCE_VERSION=$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
  | grep -F '"tag_name"' | awk -F'"' '{print $4}')
CODENAME=$(. /etc/os-release && echo "$VERSION_CODENAME")
curl -fsSL -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.${CODENAME}_all.deb"
apt-get install -y /tmp/ros2-apt-source.deb
rm /tmp/ros2-apt-source.deb

apt-get update
apt-get install -y --no-install-recommends \
  ros-jazzy-ros-base \
  ros-jazzy-ros-gz \
  ros-jazzy-rclcpp-components \
  ros-jazzy-tf2-ros \
  ros-jazzy-tf2-eigen \
  ros-jazzy-message-filters \
  ros-jazzy-visualization-msgs \
  ros-jazzy-nav-msgs \
  python3-yaml \
  libeigen3-dev \
  "$@"
rm -rf /var/lib/apt/lists/*
