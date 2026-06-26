#!/usr/bin/env bash
set -euo pipefail

# 这个脚本用于在 Ubuntu 22.04 上准备本工作区需要的 ROS2 Humble 环境。
# 当前项目不建议在 Ubuntu 24.04 上硬装 Humble；24.04 官方对应 ROS2 Jazzy。
# 如果你现在的 WSL 是 24.04，请先新建 Ubuntu 22.04 WSL 或使用 22.04 容器。
# 它会安装系统依赖、ROS2 常用包、Gazebo Classic 相关包，并执行 rosdep。
# 注意：Livox-SDK2 和 small_gicp 仍建议按 README 单独编译安装，方便观察错误。

if ! grep -q "22.04" /etc/os-release; then
  echo "当前系统不是 Ubuntu 22.04，请先确认 ROS2 Humble 是否适配。"
  exit 1
fi

sudo apt update
sudo apt install -y \
  curl \
  gnupg \
  lsb-release \
  locales \
  software-properties-common

# 配置 UTF-8 locale，避免 ROS 工具和中文日志出现编码问题。
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# 添加 ROS2 apt 源。
sudo add-apt-repository universe -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "$UBUNTU_CODENAME") main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list >/dev/null

sudo apt update
sudo apt install -y \
  ros-humble-desktop \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool \
  gazebo \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-slam-toolbox \
  ros-humble-xacro \
  ros-humble-joint-state-publisher \
  ros-humble-robot-state-publisher \
  ros-humble-rviz2 \
  ros-humble-tf2-tools \
  ros-humble-tf2-eigen \
  ros-humble-pcl-ros \
  ros-humble-pcl-conversions \
  ros-humble-rclpy \
  libpcl-dev \
  libeigen3-dev \
  libomp-dev

# rosdep 只需要初始化一次；已经初始化时继续执行 update。
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update

cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash

# 安装 package.xml 中声明的依赖。
rosdep install -r --from-paths src --ignore-src --rosdistro humble -y

echo "基础 ROS2/Gazebo 环境准备完成。下一步：编译 Livox-SDK2、small_gicp，然后执行 colcon build。"
