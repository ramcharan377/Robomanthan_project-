#!/bin/bash
# ==================================================================
#  EduBot Sim - one-click dependency installer + build
#  Target: Ubuntu 22.04 (Jammy) + ROS 2 Humble + Gazebo (Ignition) Fortress
#
#      cd <workspace>          # the folder containing src/ and utils/
#      ./utils/dependencies.sh
#
#  Safe to re-run. Installs ROS 2 Humble itself if it is missing.
# ==================================================================
set -e
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

# ---------- sanity checks -----------------------------------------
. /etc/os-release
if [ "$VERSION_CODENAME" != "jammy" ]; then
    echo "WARNING: this workspace targets Ubuntu 22.04 (jammy); you are on $PRETTY_NAME."
    read -r -p "Continue anyway? [y/N] " ans; [[ "$ans" =~ ^[Yy]$ ]] || exit 1
fi

echo "==> Base tools"
sudo apt update
sudo apt install -y software-properties-common curl gnupg lsb-release
sudo add-apt-repository -y universe

# ---------- ROS 2 apt repository ----------------------------------
if ! grep -rqs "packages.ros.org/ros2" /etc/apt/sources.list /etc/apt/sources.list.d/; then
    echo "==> Adding the ROS 2 apt repository"
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
        | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
fi
sudo apt update

# ---------- packages -----------------------------------------------
PKGS=(
  # ROS 2 Humble desktop (rviz2, rqt, ...)
  ros-humble-desktop
  # Gazebo Fortress + ROS bridge
  ros-humble-ros-gz
  ros-humble-gz-ros2-control
  # ros2_control
  ros-humble-ros2-control
  ros-humble-ros2-controllers
  # robot description
  ros-humble-xacro
  ros-humble-robot-state-publisher
  ros-humble-joint-state-publisher
  ros-humble-joint-state-publisher-gui
  # teleop
  ros-humble-twist-mux
  ros-humble-teleop-twist-keyboard
  ros-humble-teleop-twist-joy
  ros-humble-joy
  # mapping + navigation
  ros-humble-slam-toolbox
  ros-humble-navigation2
  ros-humble-nav2-bringup
  # build tools
  python3-colcon-common-extensions
  python3-rosdep
  python3-yaml
  # terminal window used for keyboard teleop
  xterm
)
echo "==> Installing ROS / Gazebo / Nav2 / SLAM packages"
sudo apt install -y "${PKGS[@]}"

# ---------- rosdep (catches anything declared in package.xml) -------
source /opt/ros/humble/setup.bash
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    sudo rosdep init
fi
rosdep update
rosdep install --from-paths "$WS/src" --ignore-src -r -y

# ---------- build -------------------------------------------------
echo "==> Building the workspace"
cd "$WS"
rm -rf build install log          # stale build/ from another machine breaks colcon
colcon build --symlink-install

cat <<EOF

==================================================================
 All dependencies installed and the workspace is built.

 In every new terminal:
     source $WS/utils/env.sh

 (optional, to do it automatically)
     echo "source $WS/utils/env.sh" >> ~/.bashrc

 Then:
     ros2 launch edubot_bringup teleop.launch.py
     ros2 launch edubot_bringup mapping.launch.py
     ros2 launch edubot_bringup nav2.launch.py
==================================================================
EOF
