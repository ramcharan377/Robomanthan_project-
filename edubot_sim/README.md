## Detours for newly observed obstacles

NavFn uses the live global costmap for both RViz and mission goals. The global
obstacle layer adds planning clearance around laser returns in previously free
space. The configured rectangle's outer radius plus the safety margin determines
the distance (about 0.64 m with the supplied settings). Very near the base the
extra buffer is limited so a path can lead away. Ordinary obstacle marking and
ray clearing remain active. A return that disappears behind another obstacle
needs a later clear observation before its old position can be freed.
The local safety gate still checks the chassis sweep against the scan and local
costmap. The navigation tree periodically plans to the same goal and waits or
attempts a guarded backup on failure without clearing the global obstacle memory.

In Gazebo send a goal, insert a LiDAR-height box several metres ahead with
space to pass, and inspect the Global Costmap and /plan in RViz. Verify arrival
at the original goal. Move the box into a different part of the path and repeat.
If the entire route is blocked, verify the robot stops; reopen it and observe
whether planning resumes within the configured recovery/goal timeout.

## Costmap startup and manual mission start

With the supplied master.yaml, run `ros2 launch edubot_bringup nav2.launch.py teleop:=false`.
Wait for “Navigation ready: map, local and global costmaps verified” and the mission
manager's IDLE message. In another terminal source utils/env.sh from the same
workspace and call `ros2 service call /mission/start std_srvs/srv/Trigger '{}'`.
Manual RViz goals are available while the manager is idle. To omit the manager,
pass automatic_mission:=false. To stop roaming, call /mission/stop with the same type.

The localization stage checks the static map, lifecycle states and the map-to-base
transform. The final check also requires time-aligned scans and both live costmaps
in occupancy-grid and raw formats. RViz requests retained full costmaps. The
safety node receives the footprint parameter explicitly as a string.
If startup stalls, inspect the first lifecycle ERROR and the last waiting line.

## Continuous autonomous roaming

Run `ros2 launch edubot_bringup autonomy.launch.py` to bring up Nav2. Wait for
`IDLE: waiting for mission start`. In a second terminal in the workspace, run
`source utils/env.sh`, then `ros2 service call /mission/start std_srvs/srv/Trigger "{}"`.
Once started, the mission continuously chooses reachable goals
across the known map. It samples clear cells, prioritizes less-visited regions
and asks Nav2 to verify a route before driving. This is roaming, not a guarantee
of visiting every cell. A temporarily obstructed map causes a new selection
cycle after a delay. Stop with Ctrl+C or the /mission/stop service.

The default global planner is NavFn A*. It uses static map costs and LiDAR
obstacle marks from up to 5 m away. The installed Humble replanning and recovery
tree requests a new path to the active goal at 2 Hz. DWB follows the path, with
the independent LiDAR/footprint gate still active. Lattice planning is optional.

1. In a clean terminal source ROS Humble, run `colcon build --symlink-install`
   from the workspace root, then `source utils/env.sh` and
   `ros2 launch edubot_bringup autonomy.launch.py`.
2. During a waypoint leg, place a box at LiDAR height across the displayed
   path, several metres ahead. Leave room to drive around one side.
3. In RViz display the global costmap and /plan. Check that the box appears
   on the global costmap and that the new path passes around it. Watch
   `ros2 topic echo /mission/status` for REACHED at the same waypoint.
4. Move the box away while it is in scanner view and check that its old mark
   clears. For a separate blocked-passage test, close the entire passage and
   check recovery rather than expecting a path through it.

# Full-map goal navigation tuning (current revision)

The previous strict cost threshold 1 prohibited all inflation under the entire predicted footprint. In the default room, a 2 m partition doorway could be effectively blocked: 0.64 m footprint width + 2 × (0.75 m inflation + 0.10 m margin) = 2.34 m. This is a geometric illustration, not a live trajectory measurement. Normal Nav2 inflation is a graded cost, not a physical obstacle.

Current defaults: `safety.stop_on_inflation: false`, `stop_cost_threshold: 254`, `safety_margin: 0.05`, `slowdown_distance: 0.20`. In normal mode the safety gate checks the swept polygon for lethal/unknown cells (254/255) and independently checks LiDAR points; the standard DWB planner still rejects unsafe trajectories and uses inflation costs. Checking 253 under the entire polygon would count the inscribed-radius clearance twice. `stop_cost_threshold` is used only when `stop_on_inflation: true`; set it to 1 for the earlier strict behaviour. Inflation radius remains 0.75 m. The gate tries slower versions of a requested arc when appropriate, checks each before publishing and never forces motion through a blocked footprint. It cannot independently plan a detour. NavFn now uses A*, and the progress checker allows 30 s to move 0.10 m to accommodate slow manoeuvres. No changes to robot geometry, maps, clock guard, pose alignment or map/costmap startup. All old sections below that describe strict defaults are historical.

To test: launch as described below, wait for navigation readiness, then send a goal in the opposite room through the doorway. Choose a free cell with sufficient space for the final orientation. Test several destinations on both sides of the partition. In RViz you can toggle Local Costmap and Global Costmap individually: local is a rolling 8 m window, global spans the map. Purple/blue inflation cells are traversable if safe, cyan indicates inscribed cost and magenta lethal cost (display blending may change colours). Grey is free mapped space. A single 2D Goal Pose commands a point-to-point trip, not an exploration or coverage mission.

If stopped, inspect the safety node log and compare `/cmd_vel_safety_input` with `/diff_cont/cmd_vel_unstamped` in separately sourced terminals. A nonzero input with zero output means the safety gate is withholding the command; a zero input indicates an upstream planning/controller issue. Never disable fresh-data checks just to make the robot move. Not live-tested in ROS/Gazebo; no guarantee that all reachable goals will succeed.

---

# Clock isolation and synchronized spawn update

This revision fixes the launch architecture responsible for possible mixed clocks and independent spawn/AMCL overrides. The actual cause of the reported backward clock jumps has not been reproduced in Gazebo.

## Quick start for this revision

Close previous simulation sessions. Extract to a new folder, open a fresh terminal, enter `edubot_sim`, then run:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source utils/env.sh
ros2 launch edubot_bringup nav2.launch.py teleop:=false
```

`utils/env.sh` now sets `ROS_DOMAIN_ID` from `master.yaml` (default 73). Source it in **every** terminal, including debugging terminals. If you change the domain, stop the launch and source again. A launch lock prevents two EduBot sessions on the same domain for this Linux user. Each launch uses a unique `IGN_PARTITION` and `GZ_PARTITION`, isolating Gazebo transport from orphaned simulations. Gazebo clock is bridged to `/edubot/clock_raw`; `clock_guard.py` forwards to `/clock` and shuts the launch down if time reverses or multiple clock publishers are detected. This deliberately does not restamp scans or silently hide resets. Navigation waits for a single advancing clock and valid timestamped scan TF after a two-second startup observation window. Controller and navigation simulation-time settings are retained.

```bash
ros2 topic info /clock -v
ros2 topic info /edubot/clock_raw -v
ros2 topic echo /clock --once
ros2 run tf2_ros tf2_echo map base_link --ros-args -p use_sim_time:=true
```

Expect one publisher on each clock topic. Do not reset Gazebo time mid-run; restart the launch instead. The safety gate remains enabled by default. If the guard stops the launch, read its error rather than disabling it.

## One spawn configuration

```yaml
world: simple_room
map: null
initial_pose: null
spawn_pose: {x: -1.0, y: 0.0, yaw: 0.0}
map_from_world: null
```

`spawn_pose` is in Gazebo world coordinates, in metres and radians. `initial_pose` is an alternative in map coordinates; do not specify both. Both null uses the registry anchors. The navigation launch derives both poses from one SE(2) transform: `T_map_robot = T_map_world * T_world_robot`. For simple_room the map and world frames coincide. For hall1demo the saved map uses a different origin and orientation; its registered start is world (1.8, 7, -1.57) and map (0, 0, 0). Different numbers do not mean a physical mismatch. This revision preserves that registered alignment (not independently measured). For a custom map, provide `map_from_world: {x: ..., y: ..., yaw: ...}` describing the Gazebo world origin in map coordinates. If a new map was made with its origin at the mapping spawn, this transform is the inverse of that spawn pose; verify from landmarks. A custom map is rejected if no explicit alignment is supplied. When using a custom map via CLI, set the corresponding world in master.yaml as well. AMCL can still drift or converge incorrectly; verify scan overlay against walls before commanding motion. The RViz fixed frame is `map`, not `odom`.

All prior safety, footprint, inflation, obstacle range, world and map controls remain. This is static-tested source, not live-tested ROS/Gazebo software.

---

# Obstacle avoidance update

This revision uses a conservative 0.69 x 0.64 m footprint, including the drive-wheel spherical collision shapes (outer lateral extent 0.2782 m), 0.75 m inflation, 3 m obstacle marking and 3.5 m clearing, an 8 m rolling local costmap, DWB ObstacleFootprint critic, a local static layer, 0.25 m/s maximum autonomous speed, 20 Hz simulated LiDAR and 0.12 m simulated minimum range. These are conservative starting values, not a guarantee of collision-free motion. A planar LiDAR cannot detect objects below or above its scan plane. Map alignment, TF, and live scan coverage must be verified in RViz. The larger footprint can prevent passage through narrow gaps. Do not shrink it below physical collision geometry. The master YAML still overrides footprint, inflation and ranges. Earlier default values mentioned in the original documentation below refer to the previous revision.

Run `python3 utils/test_master_config.py` and rebuild with `colcon build --symlink-install`. Launch `ros2 launch edubot_bringup nav2.launch.py teleop:=false`. Verify `/scan`, local and global costmaps, and published footprint before sending goals.

# EduBot — single-caster autonomous mobile robot

ROS 2 Humble · Ubuntu 22.04 · Gazebo Fortress · Nav2 · SLAM Toolbox

This workspace simulates a two-wheel differential-drive mobile robot with one passive caster contact and a 2D LiDAR. It supports manual driving, mapping and autonomous navigation to a goal. The robot camera, its optical frame, camera bridge and camera-only launch/configuration have been removed. Existing chassis, drive joints, LiDAR, maps, controller plugins and default navigation tuning are preserved. Historical files under `legacy/` are reference material, not active launch files.

## 1. Quick start

Extract the ZIP into a new directory (do not overlay an old workspace, because deleted camera files could survive). On a machine where the previous workspace worked:

```bash
cd ~/edubot_sim                     # use your actual extracted path
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source utils/env.sh
ros2 launch edubot_bringup nav2.launch.py
```

For a fresh Ubuntu 22.04 machine, inspect and run `./utils/dependencies.sh` from the workspace root instead of the build command. It installs ROS/Gazebo dependencies, runs rosdep and rebuilds (removes generated build/install/log directories). Internet and sudo are needed. Source `utils/env.sh` in every terminal; this sets `EDUBOT_WS`, sources ROS and the overlay, and unsets `FASTRTPS_DEFAULT_PROFILES_FILE` for local DDS discovery. All terminals need the same ROS_DOMAIN_ID.

In RViz, wait for the map, robot, scan and active Nav2 status. AMCL starts from the configured pose. Use **2D Pose Estimate** if the estimate is wrong, then **2D Goal Pose** and drag the heading in a free region. Nav2 drives to the goal; no keyboard movement is required. Press Ctrl+C to stop a mode before launching another. Use `teleop:=false` to disable keyboard override or `gui:=false` for headless Gazebo (RViz can still run).

| Mode | Command | Purpose |
|---|---|---|
| Navigation | `ros2 launch edubot_bringup nav2.launch.py` | Known map, AMCL, goal-driven navigation |
| Mapping | `ros2 launch edubot_bringup mapping.launch.py` | Build a map by manually exploring |
| Teleop | `ros2 launch edubot_bringup teleop.launch.py` | Manual driving without Nav2 or SLAM |
| Core | `ros2 launch edubot_bringup sim.launch.py` | Shared Gazebo/robot/controller stack |

Click the keyboard xterm to focus it: `i` forward, `,` reverse, `j` left, `l` right, `k` stop; `u/o/m/.` arcs; `q/z` change both speeds, `w/x` linear, `e/c` angular. Optional joystick: `joystick:=true`; hold enable button 6 (turbo 7). Joystick and keyboard can temporarily override navigation. Mapping is manual exploration, not autonomous frontier exploration.

## 2. Master YAML — central configuration

`master.yaml` sits beside `src/` at the workspace root. Edit it in a text editor, save, stop the running launch and restart. **No rebuild is needed for master.yaml changes.** It is not a ROS node parameter file by itself: the launch helper reads it and translates values into real Nav2 parameters.

```yaml
world: simple_room
map: null
initial_pose: null
navigation:
  footprint: [[0.47, 0.25], [0.47, -0.25], [-0.16, -0.25], [-0.16, 0.25]]
  inflation_radius: 0.55
  obstacle_detection_range: 2.5
  obstacle_clearing_range: null
  local_costmap_size: null
```

| Setting | Units / interpretation | Actual destination |
|---|---|---|
| world | Registry name or absolute `.world` path | Gazebo launch and world registry lookup |
| map | Filename in installed `edubot_controller/maps` or absolute YAML path; null = world registry map | Nav2 map_server `yaml_filename` |
| initial_pose | `{x: ..., y: ..., yaw: ...}` metres/radians in map coordinates; null = registry | AMCL initial pose |
| footprint | Ordered convex polygon of [x,y] points, containing origin | Both costmaps `footprint` (ROS string encoding) |
| inflation_radius | metres, positive | Both `inflation_layer.inflation_radius` |
| obstacle_detection_range | metres from LiDAR, 0.3–12 | Local voxel/global obstacle `scan.obstacle_max_range` |
| obstacle_clearing_range | metres; null = detection + 0.5 capped at 12 | Both `scan.raytrace_max_range` |
| local_costmap_size | integer metres, square rolling window; null = automatic | Local costmap width and height |

The default footprint is 0.63 m long and 0.50 m wide, asymmetric around the drive axle. x is forward, y left. This is the **navigation footprint**, not the `base_footprint` TF frame or physical chassis. Do not shrink below the robot's true swept geometry to squeeze through doors. Changing inflation does not enlarge the physical robot; the costmap puts a graded cost around obstacles. The existing inflation cost scaling factor is 3.0. Larger inflation typically favors more clearance but may make narrow paths expensive. It is not a guaranteed minimum obstacle clearance or safety-rated stop.

Detection controls how far scan returns are marked in Nav2, not the sensor's physical 12 m range or AMCL/SLAM scan range. Clearing raytraces free space along measurements; it must be at least the marking range. The original rolling window is 4 × 4 m, so some 2.5 m returns lie outside it; the global costmap still uses the full configured range within its map bounds. To preserve the previous behavior, auto size stays 4 m for detection <=2.5 and clearing <=3.0; beyond that it becomes `ceil(2*(clearing+0.35))` metres, accounting for the forward LiDAR offset. Explicit size overrides auto; larger grids use more CPU/RAM. An explicit small size clips detection. Costmaps are not emergency stop systems; obstacle visibility, sensor field of view, occlusion, latency and braking matter.

Example: larger clearance and longer detection in warehouse hall:

```yaml
world: hall1demo
map: null
initial_pose: null
navigation:
  footprint: [[0.47, 0.25], [0.47, -0.25], [-0.16, -0.25], [-0.16, 0.25]]
  inflation_radius: 0.70
  obstacle_detection_range: 4.0
  obstacle_clearing_range: null
  local_costmap_size: null
```

This selects `hall1demo.yaml`, sets marking to 4.0 m, clearing to 4.5 m and the local window to 10 m. These are example tuning values, not simulation-validated optimums. To test range alone, edit just that key. The master helper rejects nonnumeric/nonfinite values, invalid polygons, out-of-range sensing and invalid local sizes before launching.

### Configuration precedence and internals

1. `master_config:=/absolute/path/file.yaml` overrides `EDUBOT_MASTER_CONFIG`, then `EDUBOT_WS/master.yaml`, then workspace discovery from current directory or installed helper path.
2. Explicit `world:=...` overrides `world` in master. If a different world is chosen on CLI, master map/initial pose are ignored to avoid accidental mismatch, and that world's registry defaults apply.
3. Explicit `map:=...` overrides master/registry map; `initial_x`, `initial_y`, `initial_yaw` override the selected initial pose. Make sure a custom map and spawn match. Map and image are checked for existence. A custom unregistered world requires a map for navigation and defaults to spawn (0,0,0.05, yaw 0); set an appropriate pose.
4. `params_file:=...` can supply another full Nav2 configuration with the same costmap layer structure. Master fields override its corresponding settings. Other parameters remain unchanged.
5. `nav2.launch.py` loads the base Nav2 YAML, calls `master_config.py`, applies AMCL pose, and writes a temporary generated parameter file passed to both localization and navigation launches. No original config is rewritten. `sim.launch.py` uses the same selected world and master file. Mapping and teleop use the world, but do not launch Nav2 costmaps, so the navigation tuning has no effect in those modes.

## 3. Worlds and maps

A **Gazebo world** describes simulated physical geometry, lighting, physics and models. A **map** is the robot's representation for localization/planning. They are not interchangeable. A map must correspond to the actual world and coordinate frame.

| Registry name | World | Map selection / status |
|---|---|---|
| simple_room | simple_room.world | simple_room.yaml, generated from geometry; map frame equals world frame |
| hall1demo | hall1demo.world | hall1demo.yaml, registry initial map pose (0,0,0) |
| small_warehouse | small_warehouse.world | No default map registered; small_warehouse_savee.yaml exists but alignment is not verified |
| small_house | small_house.world | Map it first |
| empty | empty.world | No default map |

Additional `hall1custom.yaml` exists; its alignment is not assumed. `worlds.yaml` defines Gazebo spawn and map-frame pose separately; for simple_room the start is (-1,0,0), for hall1demo the world spawn is (1.8,7,-1.57) while map pose is (0,0,0). Add new world/model assets under description/worlds and models, update registry if needed, rebuild the relevant packages. `utils/generate_simple_room.py` creates a matching world and occupancy grid from a shared geometry definition. Other .world files exist but are not registered defaults.

### Map types (theory and actual usage)

- **Occupancy grid**: metric 2D raster with occupied/free/unknown cells. This is what Nav2 consumes here. ROS `nav_msgs/OccupancyGrid` commonly represents free 0, occupied 100, unknown -1. At 0.05 m resolution each cell covers 5 cm × 5 cm.
- **Trinary map**: saved PGM grayscale and YAML thresholds (here occupied 0.65, free 0.25, negate 0), interpreted as free, occupied or unknown. `origin: [x,y,yaw]` locates the image's lower-left in map coordinates. Map server converts pixel values into occupancy; PGM rows run top-down whereas map y increases upwards. `scale` and `raw` map modes retain more value information; this workspace uses trinary.
- **Costmap**: navigation-specific grid with free, inflated, lethal and unknown costs. It is dynamic and derived from map plus sensors; not the same as the saved occupancy map.
- **Pose graph**: robot poses as nodes, odometry/scan-match constraints as edges; optimization corrects drift. SLAM Toolbox saves `.posegraph` and `.data` to continue mapping. These are not the YAML/PGM used by AMCL.
- **Topological map**: graph of places and connections, useful for high-level routing; not implemented here.
- **Feature map**: landmarks/lines and descriptors rather than every cell; used in landmark SLAM, not here.
- **3D point cloud / voxel / OctoMap / elevation map**: represents 3D geometry or height; useful for rough terrain/manipulators. The local Nav2 voxel layer is a limited vertical obstacle representation projected to a 2D costmap, not a full 3D SLAM map.

### Create and save a map

Set `world: small_house`, `map: null`, `initial_pose: null` in master. Then:

```bash
source utils/env.sh
ros2 launch edubot_bringup mapping.launch.py
```

Drive slowly, cover corridors and revisit places for loop closure. In another terminal from workspace root:

```bash
source utils/env.sh
./utils/save_map.sh my_house
```

The script saves PGM/YAML with map_saver_cli, requests pose graph serialization, and rebuilds edubot_controller to install the files. Stop mapping. Set `map: my_house.yaml` and supply the explicit `map_from_world` alignment described above, then launch Nav2. Do not run AMCL and mapping SLAM simultaneously because both may publish map→odom.

## 4. Architecture and ROS 2 fundamentals

```text
Gazebo world + robot physics
   | GPU LiDAR, simulation clock
   v
ros_gz_bridge -> /scan, /edubot/clock_raw -> clock_guard -> /clock
   |                      wheel feedback via gz_ros2_control
   |                                |
   |                       diff_cont -> /diff_cont/odom, odom->base_link
   |                       joint_broad -> /joint_states
   |                                |
   |                       robot_state_publisher -> robot TF
   v                                v
Mapping: SLAM Toolbox -> /map, map->odom
Navigation: map_server -> /map; AMCL -> map->odom
   |                                |
   +--------> Nav2 global/local costmaps <---------+
                     |
 RViz goal -> BT navigator -> NavFn path -> DWB velocity
                     |                       |
                     |              /cmd_vel_nav -> velocity_smoother -> /cmd_vel
                     |                       |
 keyboard /cmd_vel_key + joystick /cmd_vel_joy + navigation
                     v
                  twist_mux -> /diff_cont/cmd_vel_unstamped
                     v
          diff_drive_controller -> wheel joints -> Gazebo physics
```

A **node** is a running computation (e.g. AMCL). A **topic** is asynchronous publish/subscribe data; publishers and subscribers need matching type and compatible QoS. A **service** is request/reply for short operations. An **action** supports longer jobs with feedback/result/cancellation (e.g. NavigateToPose). A **parameter** configures a node. A **launch file** starts/configures multiple nodes; Python launch substitutions are resolved at runtime. DDS transports ROS 2 messages; discovery, domain ID and QoS affect connectivity. `ament` provides package build/install conventions, `colcon` orchestrates builds, `rosdep` resolves system dependencies. `package.xml` declares package/dependencies; `CMakeLists.txt` installs resources for CMake packages, `setup.py`/`setup.cfg` install the Python keyboard executable. `src` is source; `build`, `install`, `log` are generated. Source the overlay after building.

| Topic/action | Type or role |
|---|---|
| /scan | sensor_msgs/msg/LaserScan, LiDAR ranges |
| /clock | rosgraph_msgs/msg/Clock, simulation time |
| /joint_states | sensor_msgs/msg/JointState, wheel positions/velocities |
| /robot_description | robot model XML published by robot_state_publisher |
| /diff_cont/odom | nav_msgs/msg/Odometry, local pose/twist |
| /tf, /tf_static | dynamic/static coordinate transforms |
| /map | nav_msgs/msg/OccupancyGrid |
| /amcl_pose | geometry_msgs/msg/PoseWithCovarianceStamped |
| /cmd_vel_nav | raw Nav2 controller velocity |
| /cmd_vel | smoothed navigation velocity |
| /cmd_vel_key, /cmd_vel_joy | manual Twist inputs |
| /diff_cont/cmd_vel_unstamped | selected Twist input to drive controller |
| /navigate_to_pose | Nav2 action for goal navigation |
| /local_costmap/costmap, /global_costmap/costmap | RViz visualization of grids |

QoS durability: static map/TF data are typically transient-local so late subscribers can receive them; scans may use best-effort sensor QoS. `use_sim_time: true` makes nodes use Gazebo `/clock`, not wall time. Paused Gazebo can stop time-based processing.

## 5. Robot model, URDF, Xacro and simulation

URDF (Unified Robot Description Format) is XML describing links (rigid bodies) and joints (connections). A link's visual geometry is what you see; collision geometry is used for contacts; inertial mass, centre of mass and inertia tensor determine acceleration. A joint has parent/child, origin xyz and rpy (roll/pitch/yaw in radians), type and axis. Fixed joints cannot rotate; continuous joints can rotate indefinitely. Xacro is a macro language that expands variables, reusable blocks, arguments and conditional includes into URDF. YAML is indentation-based data, not executable code. SDF is Gazebo's simulation description format for worlds, models, sensors and plugins; `.world` files in this project contain simulation definitions. STL meshes are CAD geometry; scale 0.001 converts millimetre meshes into metres.

`robot.urdf.xacro` is the entry point. It includes materials, `robot_core.xacro`, the selected control block and `lidar.xacro`. `robot_core` defines `base_link`, fixed `base_footprint`, chassis mesh, left/right drive links/joints, battery and caster. `inertial_macros.xacro` generates mass/inertia blocks, `edubot.materials.xacro` names colors. `face.xacro` remains optional/commented out. `ros2_control.xacro` switches between simulated Gazebo hardware and a real Arduino hardware plugin reference; the latter is not a verified real-robot setup. `gazebo_control.xacro` is an alternative native Gazebo DiffDrive plugin, not used in standard bringup. Do not activate both drive implementations. Camera Xacros are removed; the world model library can still contain decorative security cameras unrelated to the robot.

The robot has wheel radius r=0.1032 m, wheel separation L=0.35 m, caster radius 0.05 m. The caster is fixed at x=0.35, y=0 and z=-0.0532 relative to chassis, so its lowest point aligns with drive wheels. This is a low-friction simulated passive support (mu1=mu2=0.001), not a mechanically articulated swivel caster. The robot is supported by three contacts. The wheel visuals are cylinders, but the supplied drive collision geometries are spheres; that existing simplification was not changed. A real robot would use more realistic tire/caster contact and inertial properties.

Gazebo simulates gravity, inertia, friction, collisions and sensor data. The `gz_ros2_control` plugin exposes simulated joints as ros2_control hardware; controller_manager loads diff_cont and joint_broad after spawn. Without plugins, an URDF can render in RViz but will not necessarily move or generate simulated sensor data. `joint_state_broadcaster` publishes measured joint state; `robot_state_publisher` uses it and URDF to publish moving and fixed TF. `ros_gz_bridge` translates Gazebo transport messages to ROS messages (clock and scan only). RViz is a visualizer, not a physics simulator.

## 6. Differential drive, kinematics and odometry

Differential drive uses independently controlled left and right drive wheels. It can move forward/backward and rotate, but cannot command independent lateral velocity (nonholonomic constraint). Let omega_R and omega_L be signed wheel angular velocities in rad/s, r the radius, L the wheel-centre separation, v forward velocity and w yaw rate.

```text
v_R = r * omega_R                  v_L = r * omega_L
v = (v_R + v_L)/2                  w = (v_R - v_L)/L
omega_R = (v + w*L/2)/r            omega_L = (v - w*L/2)/r
x_dot = v*cos(theta)               y_dot = v*sin(theta)
theta_dot = w                      R = v/w (w != 0)
```

These equations assume ideal rolling without slip. Equal velocities drive straight; opposite velocities rotate in place; unequal same-sign velocities follow an arc. Example v=0.2 m/s, w=0.5 rad/s gives right ~2.786 rad/s and left ~1.090 rad/s. Wheel joint axis conventions are handled by the controller/model.

For encoder increments dphi_R, dphi_L: ds_R=r*dphi_R, ds_L=r*dphi_L, ds=(ds_R+ds_L)/2, dtheta=(ds_R-ds_L)/L. Midpoint approximation: x+=ds*cos(theta+dtheta/2), y+=ds*sin(theta+dtheta/2), theta+=dtheta. Odometry integrates wheel feedback and drifts with slip/calibration errors. In this workspace diff_cont publishes `/diff_cont/odom` and `odom→base_link`; controller manager update rate 30 Hz, configured odom publish rate 50 Hz (actual rate depends on updates). `use_stamped_vel: false` means plain geometry_msgs/Twist. Controller conversion to wheel velocity is not the same as high-level path planning. Low-level motor PID theory: u=Kp*e+Ki*integral(e)+Kd*de/dt; P reacts to error, I removes bias, D damps changes. No separate custom PID tuning node is active here.

## 7. Coordinate transforms, localization and EKF

ROS TF relates frames. `map` is globally corrected but may jump; `odom` is locally continuous but drifts; `base_link` is rigidly attached to the robot; `base_footprint` is conventionally a ground-planar base frame. In this particular URDF base_footprint is a zero-offset fixed child of base_link, not a separate projection computation. `laser_frame` is fixed to chassis; drive wheel frames move, caster is fixed. Typical active tree:

```text
map --(AMCL OR SLAM Toolbox)--> odom --(diff_cont)--> base_link
                                                        |--> base_footprint
                                                        +--> chassis --> laser_frame, left_wheel,
                                                                        right_wheel, caster_wheel, battery
```

Transforms include translation and rotation; yaw is rotation about z, represented in ROS poses as a quaternion. For planar yaw, qz=sin(yaw/2), qw=cos(yaw/2), qx=qy=0. Scan points must be transformed to the costmap frame at their timestamps. Incorrect TF, stale time or duplicate publishers can stop navigation.

**Localization** estimates where the robot is in an existing map. **AMCL** (Adaptive Monte Carlo Localization) is the active navigation localization algorithm: initialize particles around a pose; propagate them using differential-drive odometry; score using LiDAR likelihood against the map; normalize/resample and adapt particle count. Here 500–2000 particles, likelihood_field model, 60 sampled beams, 0.3–12 m laser limits, updates after configured motion thresholds. It estimates pose and broadcasts map→odom to correct global drift. Symmetric rooms, poor initial pose or insufficient features can confuse it.

**Kalman filter (KF)** estimates a state and its uncertainty for linear models with Gaussian noise. **Extended Kalman Filter (EKF)** handles nonlinear motion/measurement by Jacobian linearization. **Unscented Kalman Filter (UKF)** propagates sigma points through nonlinear functions instead of computing Jacobians. For a planar robot a possible state is [x,y,yaw,v,w]; robot_localization uses a larger 15-variable state (position, orientation, linear/angular velocity, linear acceleration). Prediction uses a motion model, correction uses noisy observations:

```text
x_pred = f(x,u)                    P_pred = F P F^T + Q
innovation = z - h(x_pred)         S = H P_pred H^T + R
K = P_pred H^T S^-1               x_new = x_pred + K innovation
P_new = (I-KH) P_pred              (simplified covariance update)
```

F,H are Jacobians; P covariance, Q process noise, R sensor measurement noise, K gain. Smaller reliable measurement covariance gives more measurement influence. Wheel odometry and IMU angular velocity can be fused with an EKF for smoother local pose, and GPS or other observations can support global estimation. IMU senses angular velocity/linear acceleration; biases and covariance calibration matter. Do not treat a raw LaserScan as a direct pose measurement for robot_localization; a scan-matching estimator must first produce an appropriate pose/odometry observation.

**Important: no EKF node, IMU or robot_localization configuration is active in this supplied workspace.** Existing wheel odometry plus AMCL (navigation) or SLAM (mapping) are retained. EKF is theory here, not a claimed implemented feature. A future EKF integration would install robot_localization, configure odom0/imu0 inputs and covariance, use two_d_mode, publish odom→base_link from EKF, disable diff_cont's duplicate TF broadcast and update Nav2 odom_topic to filtered odometry. Keep AMCL as map→odom authority. Test separately before deployment.

## 8. LiDAR and SLAM

LiDAR (Light Detection and Ranging) measures distances using emitted light; time-of-flight principle d=c*delta_t/2. A 2D scanner samples a plane. For beam i, angle=angle_min+i*angle_increment, x=d*cos(angle), y=d*sin(angle). A LaserScan includes frame/timestamp, angles, ranges, min/max range and optional intensities. Invalid/inf readings need sensor-layer handling. This model uses simulated `gpu_lidar`, 360 samples over roughly 360 degrees (-3.14 to 3.14 radians), 20 Hz, 0.12–12 m. `laser_joint` locates it 0.35 m forward and 0.25 m above chassis; sensor pose adds 0.03 m height. A 2D scan cannot see obstacles above/below its beam plane, and near-range blind spots exist. No camera is needed for the existing LiDAR-based navigation.

SLAM (Simultaneous Localization and Mapping) estimates pose and builds a map in unknown environments. SLAM Toolbox online asynchronous mapping uses scan matching against prior scans and odometry as a motion prior, adds pose-graph constraints, detects loop closures when revisiting places, and optimizes the graph (configured Ceres solver with Levenberg–Marquardt). It publishes map→odom and a 0.05 m occupancy grid, configured map update interval 5 s, maximum laser range 12 m, scan matching and loop closing enabled. Loop closure reduces accumulated drift. Scan matching can fail in long featureless corridors or rapid movement. Other approaches: Gmapping (particle-filter grid SLAM), Cartographer (submap/graph optimization), visual SLAM, LiDAR-inertial SLAM; offline CAD-derived maps or known-map mapping are alternatives when a map already exists. The Cartographer package here is only a placeholder, not an active algorithm. `nav2.yaml` and `mapper_params_online_async_localization.yaml` are alternate SLAM localization configs, not standard AMCL bringup.

## 9. Nav2 autonomous navigation and obstacle avoidance

Nav2 receives a goal (position and orientation in map frame) from RViz or an action client. The behavior tree coordinates planning, control, progress checks, replanning and recovery. Lifecycle manager configures/activates managed nodes in order. Map server loads the occupancy grid. AMCL estimates pose; costmaps fuse static and sensor obstacles. Planner server computes a global path, controller server selects velocity, velocity smoother limits acceleration, and drive controller moves the wheels. A goal is reached when position and heading tolerances are satisfied (configured 0.25 m and 0.25 rad). The original Nav2 launch provides autonomous goal navigation; the new autonomy launch adds automatic goal selection and mission execution (see the final section).

**Global planner**: NavFn (`nav2_navfn_planner/NavfnPlanner`, `use_astar: false`) uses Dijkstra-style cost propagation on the global grid. Dijkstra expands low accumulated costs g(n); A* adds heuristic h(n), f=g+h, to guide search. A path is a sequence of positions; a trajectory additionally specifies timing/velocity. SimpleSmoother is available for refining path geometry when requested by the behavior tree. The configured planner allows unknown space, but collision safety still depends on local observation.

**Local planner/controller**: DWB (Dynamic Window Based) samples feasible linear/angular velocities and simulates trajectories, evaluates critics and selects low-cost candidates. Here vx samples 20, angular samples 20, horizon 2.5 s, frequency 20 Hz, forward max 0.5 m/s, yaw max 1 rad/s, lateral velocity zero. Critics include BaseObstacle, PathAlign/PathDist, GoalAlign/GoalDist, RotateToGoal and Oscillation. BaseObstacle scores costmap cells; this config does not use the separate full-polygon ObstacleFootprint critic. Footprint still affects costmap inflation/clearing and other collision checks; the existing critic configuration is preserved. Alternatives include Regulated Pure Pursuit, TEB and MPPI (not active here).

**Obstacle avoidance** is the response to obstacles using detection, free-space estimation, path choice and velocity control. Static layer imports saved map; global obstacle layer marks current LiDAR returns and raytraces cleared cells; local voxel layer projects obstacle voxels into a rolling grid; inflation layer assigns decaying cost with distance from obstacles. A simplified inflation formula outside the inscribed radius is cost ≈ 252*exp(-k*(d-r_inscribed)), truncated at inflation radius; lethal and inscribed cells use special costs. Higher k decays faster. Robot footprint is the collision envelope. Global costmap is in map frame; local costmap is in odom frame, rolling with robot. Both use 0.05 m resolution, 5 Hz update and 3 Hz publish. This lets Nav2 replan when a new obstacle blocks the path; it may stop or attempt recovery if no safe trajectory exists. Obstacle avoidance is not guaranteed for hidden, fast-moving or unobserved obstacles, and no dedicated collision monitor is configured. Braking distance is approximately v²/(2a) plus v*latency; sensor detection and costmap coverage must exceed safe stopping needs.

**Recoveries**: Spin, BackUp, DriveOnHeading, Wait and AssistedTeleop behavior plugins are configured. BT controls when relevant behaviors run; progress checker detects a stuck robot. **Waypoint follower** can execute multiple goals; velocity smoother (20 Hz, OPEN_LOOP feedback mode) limits speed/acceleration between controller and mux. OPEN_LOOP here describes the smoother's velocity estimate, not the entire robot's localization. Keyboard priority 50, joystick 100, navigation 10, each mux timeout 0.5 s. Manual commands can bypass Nav2 obstacle avoidance; use carefully.

## 10. Source package and file guide

| Package / directory | Role and significant files |
|---|---|
| edubot_bringup/launch | `sim.launch.py` shared simulator; `nav2.launch.py` resolves master/map, AMCL pose and starts Nav2 after clock/TF readiness; `master_config.py` validation and parameter mapping; `mapping.launch.py` adds async SLAM; `teleop.launch.py` manual mode; `localization_launch.py` map_server/AMCL/lifecycle; `navigation_launch.py` Nav2 servers, remappings, lifecycle/composition options; `launch_robot.launch.py` older real-hardware entry, not standard sim |
| edubot_bringup/config, rviz, legacy | `worlds.yaml` environment registry; RViz profiles for navigation/mapping/teleop; historical launch/config experiments (not installed) |
| edubot_description/urdf | Robot entry Xacro, geometry, materials, inertial macros, LiDAR, ros2_control and alternate native Gazebo plugin; optional face |
| edubot_description/launch | `robot_state_publisher.launch.py` expands Xacro and publishes TF; `display.launch.py` visual inspection; `gazebo.launch.py` older partial simulation entry; use bringup for full simulation |
| edubot_description/meshes, models, photos, worlds, rviz | STL and other model assets, AWS world models, photos, SDF environments and visualization settings; assets are not ROS algorithms |
| edubot_controller/config | `my_controllers.yaml` wheel geometry, controller types, odom; `gaz_ros2_ctl_use_sim.yaml` simulation time settings; `gz_bridge.yaml` clock/scan bridges; `twist_mux.yaml` command priorities; `joystick.yaml` axes/buttons; `nav2_params.yaml` full active Nav2 base config; `mapper_params_online_async_mapping.yaml` active SLAM mapping; alternate localization YAMLs; `empty.yaml` placeholder |
| edubot_controller/maps | PGM occupancy images, metadata YAML and serialized pose graphs |
| edubot_joystick_node | `joystick.launch.py` joy and teleop_twist_joy with remapping |
| edubot_teleop_twist_keyboard | Python executable publishes Twist from keyboard; package metadata, resource marker, license and lint tests |
| edubot_localization | Standalone localization launch (not used by main bringup) |
| edubot_cartographer_slam | Empty source/include placeholder with package/CMake files, not a working Cartographer implementation |
| src/.vscode, src/README.md | Editor metadata and original source documentation |
| utils | dependencies.sh installs/builds, env.sh sources environment, save_map.sh saves map/graph, generate_simple_room.py generates world and map, test_master_config.py validates central config without ROS |

## 11. Diagnostics and verification on your laptop

Run in a second sourced terminal while the simulator runs:

```bash
ros2 node list
ros2 topic list
ros2 topic hz /scan
ros2 topic echo /scan --once
ros2 topic info /scan -v
ros2 topic echo /clock --once
ros2 control list_controllers
ros2 topic echo /diff_cont/odom --once
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo map base_link
ros2 run tf2_tools view_frames
ros2 action info /navigate_to_pose
ros2 lifecycle get /amcl
ros2 lifecycle get /controller_server
ros2 topic echo /cmd_vel
```

Expected: scan ~20 Hz in real-time simulation, active diff_cont/joint_broad, advancing simulation clock, valid map→base transform in mapping/navigation, active Nav2 nodes in navigation. Confirm actual master values (while Nav2 runs):

```bash
ros2 param get /local_costmap/local_costmap footprint
ros2 param get /global_costmap/global_costmap footprint
ros2 param get /local_costmap/local_costmap inflation_layer.inflation_radius
ros2 param get /global_costmap/global_costmap inflation_layer.inflation_radius
ros2 param get /local_costmap/local_costmap voxel_layer.scan.obstacle_max_range
ros2 param get /global_costmap/global_costmap obstacle_layer.scan.obstacle_max_range
ros2 param get /local_costmap/local_costmap width
ros2 param get /map_server yaml_filename
ros2 topic list | grep -i camera  # no robot camera topics expected
```

Inspect TF for `caster_wheel` and absence of `camera_link`/`camera_link_optical`. Send a nearby collision-free goal, then a goal around a corner. Verify progress and goal success, then add a visible obstacle in simulation with sufficient room to reroute and check costmap marking/replanning. Change master range or inflation, restart, rerun parameter checks. Switch to hall1demo and verify map alignment. Test before relying on any changed tuning. Purely static checks: `python3 utils/test_master_config.py` (requires PyYAML). Live ROS/Gazebo tests must be run on the target laptop; they were not available in the archive-editing environment.

### Common failures

- No scan: check Gazebo unpaused, GPU sensor support, bridge process/config, Gazebo transport `ign topic -l`, ROS `/scan` type/QoS, `/clock` and `laser_frame` TF. Check `/scan` is publishing before blaming Nav2.
- No robot spawn: source env.sh; inspect DDS domain/profile, robot_description, xacro and package paths. Rebuild after source/URDF changes. Do not use stale install from a previous workspace.
- No motion: check active controllers, `/cmd_vel`, mux output and odometry. Stop keyboard/joystick override, verify velocity type and joint names. For a brief manual test in teleop mode only, `ros2 topic pub --rate 10 /cmd_vel geometry_msgs/msg/Twist '{linear: {x: 0.1}, angular: {z: 0.0}}'`; Ctrl+C then send zero if needed. Never publish competing velocity commands during autonomous testing.
- Map missing/misaligned: map YAML and PGM must exist, world registry must match, AMCL pose must be in map frame. Use 2D Pose Estimate; remap the environment if necessary.
- TF timeout: confirm time is consistent, odom and robot_state_publisher running, localization active; avoid multiple TF publishers or duplicate simulation instances.
- Stuck in narrow passage: verify footprint is physically accurate, examine inflated costs, avoid artificially shrinking the model, and ensure a feasible route. Larger local window increases computation.
- Gazebo lag: use simple_room or `gui:=false`, keep detection window modest. GPU LiDAR still requires compatible rendering support.
- Duplicate Gazebo/clock: stop previous simulation, inspect `pgrep -af 'ign gazebo'`; terminate only the old matching instance. Existing shutdown handler targets workspace worlds.
- Missing dependency: run dependency script or rosdep after sourcing Humble; inspect errors, do not ignore failed builds.

## 12. Scope and validation

The default values match the previous working single-caster workspace. The navigation algorithms, physical drive model, maps and LiDAR are unchanged. New code centralizes world/map/pose and costmap tuning, removes robot camera components, and adds configuration checks and this guide. Configuration tests are ROS-independent; they do not prove Gazebo physics or autonomous goal success. No EKF, new hardware, autonomous exploration or safety-rated obstacle stop was added. For deeper study consult ROS 2 Humble, Nav2, SLAM Toolbox, ros2_control, robot_localization and Gazebo Fortress documentation for your installed versions.

## Strict obstacle safety and clock/TF readiness (updated)

Navigation now waits for an advancing `/clock`, a recent `/scan`, and a valid `odom → laser_frame` transform at the scan timestamp instead of relying on a fixed eight-second delay. The clock bridge defaults to the selected SDF world's scoped clock; `simulation.world_clock: false` selects the ordinary Gazebo `/clock` if needed. Controller manager, differential drive and joint broadcaster explicitly use simulation time. Do not restamp old scans with the current time: that masks the transform problem rather than correcting it. Occasional startup drops in RViz can still occur while AMCL establishes `map → odom`.

In navigation mode, twist_mux sends all selected velocity commands (including teleop overrides) to `/cmd_vel_safety_input`; `costmap_safety` is the final publisher to `/diff_cont/cmd_vel_unstamped`. It checks the current and predicted convex footprint against raw local costmap cells, including cells inside the polygon, and independently checks direct LiDAR returns transformed at their original stamp. Cell intersection is conservatively approximated by a circumscribed cell radius. It stops on missing data/TF, stale data by default, or prohibited costs. It halves both linear and angular velocities in the slowdown zone. The controller's 0.3-second command timeout provides a further software fallback if the gate exits. Mapping and standalone teleop do not use the costmap gate, because they have no active local Nav2 costmap.

Edit `master.yaml` and restart navigation to apply changes. `navigation.cost_scaling_factor` controls decay in both inflation layers. `safety.stop_cost_threshold: 1` prohibits any positive raw cost under the footprint (including inflation); 50 or 100 is less restrictive. `stop_on_inflation: false` enforces at least the inscribed/lethal threshold of 253 instead. Unknown cells (255) also stop the robot. `safety_margin` is an extra geometric margin, `prediction_time` is the constant-command lookahead horizon, `slowdown_distance` extends the slowdown zone, and `check_frequency` is a target wall timer rate. `auto_resume: false` latches a predicted collision stop until restart. `data_timeout` checks reception age and message stamp age; `command_timeout` checks upstream velocity age. Keep stale-data and LiDAR checks enabled. The LiDAR check is implemented in the custom node, not the stock Nav2 Collision Monitor package.

Strict inflation exclusion can cause the robot to remain stopped even at its initial pose or in a narrow corridor. Because the original DWB planner is retained, it may repeatedly propose a blocked trajectory; automatic alternative path generation respecting the exact threshold is not guaranteed. Reduce the inflation radius, safety margin or increase the threshold only after confirming adequate physical clearance. This is simulation software protection, not a certified emergency stop; actual braking, latency, obstacles outside the LiDAR plane and localization error still matter. Live Gazebo validation is required.

After building and sourcing, run `ros2 launch edubot_bringup nav2.launch.py teleop:=false`. Check `ros2 topic echo /clock --once`, `ros2 topic hz /scan`, `ros2 topic info /diff_cont/cmd_vel_unstamped -v` (only the gate should publish in guarded navigation), and `ros2 topic echo /diff_cont/cmd_vel_unstamped`. In RViz, test with the original map, then add an obstacle at LiDAR height in the path. Confirm that the raw costmap shows the obstacle and the output velocity becomes zero before the configured boundary. Do not use a physical robot to perform initial testing.

## Map and costmap startup verification (latest revision)

`nav2.launch.py` now starts localization only after simulation TF readiness, then waits for active map_server and AMCL, a nonempty `/map`, and a transform at the latest laser timestamp. Only then does it launch navigation. The second readiness stage checks all navigation lifecycle servers and both occupancy-grid and raw costmap streams. Each stage uses `simulation.startup_timeout` from master.yaml as a wall-time limit and logs missing prerequisites every five seconds. A timeout shuts down the launch rather than silently running with missing costmaps. Wait for `[edubot] Navigation ready: map, local and global costmaps verified` before sending goals.

The static map remains transient-local/reliable in RViz; both costmap displays request volatile/reliable delivery because full costmaps are published periodically. Both static layers explicitly use `/map`. The map filename is also inserted into the generated parameter file. No obstacle safety settings were removed.

If readiness fails, inspect the first lifecycle server error and the `waiting:` messages. In a separate terminal sourced with `source utils/env.sh`, run `ros2 lifecycle get /map_server`, `ros2 lifecycle get /amcl`, `ros2 lifecycle get /controller_server`, `ros2 lifecycle get /planner_server`, and `ros2 topic info /local_costmap/costmap -v`. The launch intentionally does not manufacture a map or costmap to conceal a failure. Static checks are not a substitute for a live Humble/Gazebo test.

## Autonomous mission manager (automatic destination assignment)

The `edubot_autonomy` package adds a high-level goal client, not a new motion controller. The working NavFn A*, DWB, AMCL, clock guard, both costmaps and predictive safety gate are unchanged. `mission_manager.py` sends `nav2_msgs/action/NavigateToPose` goals after the existing lifecycle/map/TF/costmap readiness checker succeeds. `goal_selector.py` validates configuration and converts occupancy-grid cells into map coordinates (including rotated map origins). The manager also uses `ComputePathToPose` to check candidate reachability. It never publishes velocity commands and therefore does not bypass the safety gate.

### Build and launch

Extract this ZIP to a new directory, close any previous simulation, and open a fresh terminal:

```bash
cd ~/autonomous_mission_ws/edubot_sim
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source utils/env.sh
ros2 launch edubot_bringup autonomy.launch.py
```

The optional `waypoints` mission visits (-4, 3.5), (3.5, 1.5), (3, -3.5), then the initial localized pose when configured for a single cycle with return home. These points and their connectivity were checked offline against the bundled simple_room map; live execution is not certified. They are in the **map** frame, in metres; yaw is radians. For another map, replace the coordinates or use random mode. Do not send RViz goals while an automatic mission is active: they can preempt the action server goal. Use the stop service and wait for terminal status first.

Manual mode remains exactly as before: `ros2 launch edubot_bringup nav2.launch.py teleop:=false`. The autonomy launch with `mission.mode: manual` or `mission.enabled: false` also leaves navigation manual (no mission node). For manual triggering of an otherwise automatic mode set `auto_start: false` before launch.

### Master configuration

Edit the `mission:` section of `master.yaml` and restart the launch. No rebuild is needed for YAML edits.

| Setting | Effect |
|---|---|
| enabled / auto_start | Create the mission manager for an automatic mode / start immediately after readiness |
| mode: single_goal | Visit `destination` once; set `return_to_home: false` to stay at it |
| mode: waypoints | Visit `waypoints` in order |
| mode: patrol | Repeat waypoints until stopped (regardless of loop) |
| mode: random | Choose known-free, reachable map destinations automatically |
| mode: manual | Do not start a mission manager |
| loop | Repeat waypoint or random cycles; no automatic return home while looping |
| return_to_home | Visit the localized pose captured at mission start after a finite mission |
| wait_at_waypoint | Wall-clock dwell after each destination slot |
| random_navigation.number_of_goals | Destination slots per cycle; skipped goals count as slots |
| minimum_goal_distance | Minimum distance from current robot position |
| minimum_obstacle_clearance | Minimum centre-to-obstacle distance; actual bound is at least footprint circumscribed radius plus safety margin |
| max_candidates / seed | Bound random search and optionally reproduce the candidate sequence |
| recovery.enabled / max_retries | Enable mission-level retries after failure, in addition to Nav2's own default BT recovery |
| retry_delay / goal_timeout | Wall-clock delay and timeout per navigation attempt; preflight has a separate 20 s timeout |
| skip_unreachable_goal | Skip after failed attempts or terminate mission |
| replanning.enabled / frequency | True uses the standard Nav2 BT (1 Hz default, configurable by editing the installed BT copy); false uses a plan-once BT without built-in BT recovery; mission retries remain available |

Random mode checks a conservative circumscribed disk against the static occupancy grid, rejects unknown or nonfree cells and the map exterior, and calls the live global planner before sending a navigation goal. The planner can still fail later if the environment changes. Random navigation is not systematic coverage or unknown-space exploration. The conservative disk can reject some valid narrow goal locations; it is deliberately not used to replace the actual navigation footprint. A temporary failure may be retried or skipped according to YAML. A full unsuccessful loop stops rather than retrying forever.

### Mission services and feedback

In a second terminal, source `utils/env.sh` from the same workspace. Use:

```bash
ros2 topic echo /mission/status --qos-durability transient_local
ros2 service call /mission/stop std_srvs/srv/Trigger '{}'
ros2 service call /mission/start std_srvs/srv/Trigger '{}'
ros2 action info /navigate_to_pose
```

The start service begins a fresh mission from the current pose; it does not resume midway through an old list. Stop requests cancel the current mission action and wait for a terminal action result. The stop service is not an emergency stop; if action cancellation cannot be confirmed, the manager refuses further goals and reports that the simulation should be stopped. Use Ctrl+C on the full launch to shut down the simulation. Do not use multiple simultaneous goal clients. Mission status includes readiness, goals, remaining distance, retries, skips and completion. Timeouts use wall time, so pausing Gazebo can cause a goal to time out.

### Dynamic obstacles and validation

With replanning enabled, the standard Nav2 behavior tree periodically recomputes the global route; DWB responds to local obstacles and the existing independent predictive safety gate can slow or stop commands. If there is no safe route the robot should stop, retry or skip rather than drive through an obstacle. A planar LiDAR, finite update rates, inertia and model errors limit collision protection. This is simulation software, not a certified safety system.

Offline checks: `python3 utils/test_master_config.py` and `python3 utils/test_mission_config.py`. On the target system verify the default waypoint mission including return home, single goal, patrol cancellation, random goals, manual navigation, and an added LiDAR-visible obstacle in the planned path. Check that the robot reroutes or stops, and that `/mission/status` reports success only after Nav2 returns a succeeded action result. ROS 2 Humble/Gazebo were unavailable during archive editing; no live build or motion test was performed.
