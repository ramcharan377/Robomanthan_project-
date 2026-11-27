#!/bin/bash
# ============================================================
# Edubot Sim — ROS Humble Dependency Installer
# Run once on a fresh machine:  bash install_deps.sh
# ============================================================

set -e

echo "==> Updating apt..."
sudo apt update

echo "==> Installing Ignition Gazebo / ros_gz packages..."
sudo apt install -y \
  ros-humble-ros-gz* \
  ros-humble-ros-ign* \
  ros-humble-gz-ros2-control*

echo "==> Installing Navigation2..."
sudo apt install -y \
  ros-humble-nav2* \
  ros-humble-navigation2

echo "==> Installing SLAM Toolbox..."
sudo apt install -y \
  ros-humble-slam-toolbox

echo "==> Installing ros2_control & controllers..."
sudo apt install -y \
  ros-humble-ros2-control \
  ros-humble-ros2-controllers \
  ros-humble-diff-drive-controller* \
  ros-humble-joint-state-* \
  ros-humble-gz-ros2-control*

echo "==> Installing robot description tools..."
sudo apt install -y \
  ros-humble-robot-state-publisher* \
  ros-humble-xacro \
  ros-humble-joint-state-publisher \
  ros-humble-joint-state-publisher-gui

echo "==> Installing twist & teleop tools..."
sudo apt install -y \
  ros-humble-twist-mux \
  ros-humble-twist-* \
  ros-humble-teleop-twist-keyboard \
  ros-humble-teleop-twist-joy

echo "==> Installing joystick support..."
sudo apt install -y \
  ros-humble-joy \
  ros-humble-joy-linux

echo "==> Installing RViz2..."
sudo apt install -y \
  ros-humble-rviz2

echo "==> Installing Cartographer (for mapping)..."
sudo apt install -y \
  ros-humble-cartographer \
  ros-humble-cartographer-ros

echo "==> Installing additional utilities..."
sudo apt install -y \
  ros-humble-topic-tools \
  ros-humble-rqt* \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool

echo ""
echo "All dependencies installed successfully."
echo "Build the workspace with:"
echo "  cd ~/edubot_sim && colcon build --symlink-install"
echo "  source install/setup.bash"
