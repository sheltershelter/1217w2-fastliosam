#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
if [[ $(dpkg --print-architecture) != amd64 || $(. /etc/os-release; echo "$ID:$VERSION_ID") != ubuntu:22.04 ]]; then
  echo '适用 Ubuntu 22.04 amd64。其他系统请使用对应 Ubuntu 环境。' >&2; exit 2
fi
deps=(build-essential cmake python3-dev python3-colcon-common-extensions
      python3-yaml python3-numpy python3-scipy python3-matplotlib
      libeigen3-dev libpcl-dev libboost-all-dev libtbb-dev libpcap-dev libyaml-cpp-dev
      ros-humble-ros-base ros-humble-rviz2 ros-humble-ament-cmake
      ros-humble-rosidl-default-generators ros-humble-pcl-conversions ros-humble-tf2-eigen
      ros-humble-tf2-ros ros-humble-visualization-msgs ros-humble-rosbag2-cpp
      ros-humble-rosbag2-storage-default-plugins ros-humble-ros2bag ros-humble-ros2launch
      ros-humble-ros2topic ros-humble-rclpy ros-humble-nav-msgs ros-humble-sensor-msgs
      iproute2 iputils-ping unzip)
missing=()
for p in "${deps[@]}"; do
  if [[ $(dpkg-query -W -f='${db:Status-Status}' "$p" 2>/dev/null || true) != installed ]]; then missing+=("$p"); fi
done
if (( ${#missing[@]} == 0 )); then echo '依赖已齐全。请执行 bash build.sh'; exit 0; fi
echo "待安装依赖 ${missing[*]}"
if [[ ${1:-} == --check ]]; then exit 1; fi
sudo apt-get update
if ! apt-cache show ros-humble-ros-base >/dev/null 2>&1; then
  if [[ -e /opt/ros/humble/setup.bash ]]; then
    echo '已有 Humble 但 apt 找不到 ROS 2 软件源，请先检查现有软件源。' >&2; exit 1
  fi
  sha256sum -c vendor/ros2-apt-source.sha256
  sudo apt-get --no-remove install -y software-properties-common
  sudo add-apt-repository -y universe
  sudo dpkg -i vendor/ros2-apt-source_*.deb
  sudo apt-get update
fi
sudo apt-get --no-remove install -y "${missing[@]}"
echo '依赖安装完成。请执行 bash build.sh'
