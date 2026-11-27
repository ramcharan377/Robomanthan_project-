#!/bin/bash
# ------------------------------------------------------------------
#  Save the map currently being built by mapping.launch.py
#
#    ./utils/save_map.sh <map_name>          e.g.  ./utils/save_map.sh my_house
#
#  Writes into src/edubot_controller/maps/:
#    <map_name>.pgm / <map_name>.yaml          -> used by Nav2 (nav2.launch.py)
#    <map_name>_serial.posegraph / .data       -> slam_toolbox pose graph (to continue mapping later)
#  then rebuilds edubot_controller so the new files are installed.
#
#  Run it in a second terminal while mapping.launch.py is still running.
# ------------------------------------------------------------------
set -e
NAME="$1"
if [ -z "$NAME" ]; then
    echo "Usage: $0 <map_name>"
    exit 1
fi

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$WS/utils/env.sh" > /dev/null
MAPS="$WS/src/edubot_controller/maps"

echo "==> Saving occupancy grid to $MAPS/$NAME.{pgm,yaml}"
ros2 run nav2_map_server map_saver_cli -f "$MAPS/$NAME" \
    --ros-args -p save_map_timeout:=10.0 -p use_sim_time:=true

echo "==> Saving slam_toolbox pose graph to $MAPS/${NAME}_serial"
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
    "{filename: '$MAPS/${NAME}_serial'}" || echo "   (pose graph not saved - is slam_toolbox running?)"

echo "==> Installing the new map files"
(cd "$WS" && colcon build --symlink-install --packages-select edubot_controller > /dev/null)

cat <<EOF

Map saved. To navigate on it:
  1. In root master.yaml set world to the world you mapped and map: $NAME.yaml.
  2. Set initial_pose to the robot's spawn pose in the saved MAP frame (often 0,0,0
     if you mapped from the same spawn pose; verify in RViz).
  3. Stop mapping, then run: ros2 launch edubot_bringup nav2.launch.py
  The map has already been installed. No rebuild is needed for master.yaml edits.
EOF
