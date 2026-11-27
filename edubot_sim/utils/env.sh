#!/bin/bash
# ------------------------------------------------------------------
#  Source this in every terminal you use for the EduBot simulation:
#
#      source ~/Pictures/edubot_sim/utils/env.sh      (or wherever the workspace lives)
#
#  - sources ROS 2 Humble and this workspace
#  - drops a custom Fast DDS peer profile (FASTRTPS_DEFAULT_PROFILES_FILE) for THIS
#    terminal only; such profiles (used to talk to a real robot) block local discovery,
#    so `ros2 topic list` etc. would not see the simulation.
# ------------------------------------------------------------------
_EDUBOT_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

source /opt/ros/humble/setup.bash
if [ -f "$_EDUBOT_WS/install/setup.bash" ]; then
    source "$_EDUBOT_WS/install/setup.bash"
else
    echo "[edubot] Workspace not built yet. Run: cd $_EDUBOT_WS && colcon build --symlink-install"
fi

if [ -n "$FASTRTPS_DEFAULT_PROFILES_FILE" ]; then
    echo "[edubot] Unsetting FASTRTPS_DEFAULT_PROFILES_FILE ($FASTRTPS_DEFAULT_PROFILES_FILE) in this terminal for local simulation."
    unset FASTRTPS_DEFAULT_PROFILES_FILE
fi

# Keep CLI, launch, embedded ros2_control and all nodes on the same isolated graph.
_EDUBOT_DOMAIN="$(python3 -c 'import sys,yaml; print(yaml.safe_load(open(sys.argv[1]))["simulation"].get("ros_domain_id",73))' "$_EDUBOT_WS/master.yaml")" || return 1
export ROS_DOMAIN_ID="$_EDUBOT_DOMAIN"
export EDUBOT_WS="$_EDUBOT_WS"
echo "[edubot] Ready. ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}  workspace=$EDUBOT_WS"
