"""
EduBot core simulation bring-up (used by teleop / mapping / nav2 launch files).

Starts:  Gazebo (Ignition Fortress) + world, robot_state_publisher, robot spawn,
         ros2_control controllers (diff_cont, joint_broad), ros_gz bridges,
         twist_mux, keyboard teleop (in its own xterm window), optional joystick,
         and RViz.

Arguments (all optional):
  world:=simple_room        environment name from config/worlds.yaml, or a path to a .world file
  rviz:=true                start RViz
  rviz_config:=<path>       RViz config file
  teleop:=true              open the keyboard teleop window
  joystick:=false           start joy + teleop_twist_joy
  gui:=true                 false = run Gazebo headless (server only)
  spawn_x/spawn_y/spawn_yaw override the spawn pose from worlds.yaml
"""
import os
import runpy
import subprocess
import time
import json
import tempfile
import uuid
import fcntl
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (UnsetEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, EmitEvent)
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node


def stop_stray_gazebo(context, *args, **kwargs):
    """`ign gazebo` is a Ruby wrapper; on Ctrl+C the wrapper dies but its server/GUI
    children can survive and break the next launch (two simulators, duplicate /clock).
    Stop only Gazebo processes running a world from THIS workspace."""
    worlds_dir = os.path.join(get_package_share_directory('edubot_description'), 'worlds')
    pattern = f'gazebo.*{worlds_dir}'
    subprocess.run(['pkill', '-INT', '-f', pattern], check=False)
    for _ in range(10):
        time.sleep(0.5)
        if subprocess.run(['pgrep', '-f', pattern], capture_output=True).returncode != 0:
            return []
    subprocess.run(['pkill', '-KILL', '-f', pattern], check=False)
    return []


def load_world_registry():
    path = os.path.join(get_package_share_directory('edubot_bringup'), 'config', 'worlds.yaml')
    with open(path, 'r') as f:
        return yaml.safe_load(f)


def resolve_world(name):
    """Return (world_file_path, entry_dict) for a registry name or a .world path."""
    registry = load_world_registry()
    worlds_dir = os.path.join(get_package_share_directory('edubot_description'), 'worlds')
    if not name:
        name = registry.get('default', 'simple_room')
    if name in registry['worlds']:
        entry = registry['worlds'][name]
        path = os.path.join(worlds_dir, entry['world'])
        if not os.path.isfile(path):
            raise RuntimeError(f'World file not found: {path}')
        return path, entry, name
    # Allow a direct path / filename to a world file
    path = name if os.path.isabs(name) else os.path.join(worlds_dir, name)
    if not os.path.exists(path):
        raise RuntimeError(
            f"Unknown world '{name}'. Use one of {list(registry['worlds'].keys())} "
            f"or a path to a .world file.")
    entry = {'spawn': {'x': 0.0, 'y': 0.0, 'z': 0.05, 'yaw': 0.0}, 'map': '',
             'initial_pose': {'x': 0.0, 'y': 0.0, 'yaw': 0.0}}
    return path, entry, os.path.splitext(os.path.basename(path))[0]


def launch_setup(context, *args, **kwargs):
    master = runpy.run_path(os.path.join(get_package_share_directory('edubot_bringup'), 'launch', 'master_config.py'))
    cfg, config_path = master['load_master'](LaunchConfiguration('master_config').perform(context))
    world_arg = LaunchConfiguration('world').perform(context) or cfg['world']
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    world_path, entry, world_name = resolve_world(world_arg)

    spawn = dict(entry['spawn'])
    if world_arg == cfg['world']:
        spawn.update(master['resolve_poses'](cfg, entry)[0])
    for key in ('x', 'y', 'yaw'):
        override = LaunchConfiguration('spawn_' + key).perform(context)
        if override != '':
            spawn[key] = float(override)

    domain = str(cfg['simulation'].get('ros_domain_id', 73))
    if os.environ.get('ROS_DOMAIN_ID', '0') != domain:
        raise RuntimeError('ROS domain mismatch: source utils/env.sh before launching (master.yaml ros_domain_id=' + domain + ')')
    # One EduBot launch per user/domain, including sessions from other workspace copies.
    global _domain_lock
    _domain_lock = open(os.path.join(tempfile.gettempdir(), f'edubot_{os.getuid()}_domain_{domain}.lock'), 'a')
    try:
        fcntl.flock(_domain_lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise RuntimeError('Another EduBot simulation is running on ROS domain ' + domain)
    partition = 'edubot_' + uuid.uuid4().hex
    desc_share = get_package_share_directory('edubot_description')
    ctrl_share = get_package_share_directory('edubot_controller')

    # Gazebo needs to find model:// URIs (world models) and package://edubot_description meshes
    resource_paths = [
        os.path.join(desc_share, 'models'),
        os.path.dirname(desc_share),
        os.path.join(desc_share, 'worlds'),
    ]
    existing = os.environ.get('IGN_GAZEBO_RESOURCE_PATH', '')
    set_resource_path = SetEnvironmentVariable(
        'IGN_GAZEBO_RESOURCE_PATH', ':'.join(resource_paths + ([existing] if existing else [])))

    rsp = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            desc_share, 'launch', 'robot_state_publisher.launch.py')),
        launch_arguments={'use_sim_time': 'true', 'use_ros2_control': 'true'}.items())

    gz_args = f'-r -v 2 {world_path}' + ('' if gui else ' -s')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())

    spawn_entity = Node(
        package='ros_gz_sim', executable='create', output='screen',
        arguments=['-topic', 'robot_description', '-name', 'edubot',
                   '-x', str(spawn['x']), '-y', str(spawn['y']),
                   '-z', str(spawn.get('z', 0.05)), '-Y', str(spawn['yaw'])])

    joint_broad_spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['joint_broad', '--controller-manager-timeout', '120'])
    diff_drive_spawner = Node(
        package='controller_manager', executable='spawner', output='screen',
        arguments=['diff_cont', '--controller-manager-timeout', '120'])

    # Start controllers only after the robot exists in Gazebo
    start_controllers = RegisterEventHandler(OnProcessExit(
        target_action=spawn_entity, on_exit=[joint_broad_spawner, diff_drive_spawner]))

    # Bridge the selected world's clock explicitly; avoid ambiguous global Gazebo clocks.
    world_element = ET.parse(world_path).getroot().find('world')
    bridge_cfg = yaml.safe_load(open(os.path.join(ctrl_share, 'config', 'gz_bridge.yaml')))
    bridge_cfg[0]['ros_topic_name'] = '/edubot/clock_raw'
    bridge_cfg[0]['gz_topic_name'] = ('/world/' + world_element.attrib['name'] + '/clock'
                                      if cfg['simulation']['world_clock'] else '/clock')
    clock_file = tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False)
    yaml.safe_dump(bridge_cfg, clock_file)
    clock_file.close()
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        parameters=[{'config_file': clock_file.name,
                     'use_sim_time': True}])

    clock_guard = Node(package='edubot_bringup', executable='clock_guard.py', output='screen',
                       parameters=[{'use_sim_time': False}])
    guard_exit = RegisterEventHandler(OnProcessExit(target_action=clock_guard,
        on_exit=[EmitEvent(event=Shutdown(reason='Simulation clock guard exited'))]))

    safety = cfg['safety']
    gate_enabled = safety['enabled'] and LaunchConfiguration('navigation_safety').perform(context).lower() == 'true'
    gate_params = {k:v for k,v in safety.items() if k != 'enabled'}
    for key in ('slowdown_distance', 'safety_margin', 'prediction_time', 'check_frequency', 'data_timeout', 'command_timeout'):
        gate_params[key] = float(gate_params[key])
    gate_params.update(use_sim_time=True, footprint=ParameterValue(json.dumps(cfg['navigation']['footprint']), value_type=str))
    gate = Node(package='edubot_bringup', executable='costmap_safety_node.py',
                output='screen', parameters=[gate_params])
    twist_mux = Node(
        package='twist_mux', executable='twist_mux', output='screen',
        parameters=[os.path.join(ctrl_share, 'config', 'twist_mux.yaml'), {'use_sim_time': True}],
        remappings=[('/cmd_vel_out', '/cmd_vel_safety_input' if gate_enabled else '/diff_cont/cmd_vel_unstamped')])

    # Keyboard teleop needs a real terminal -> open it in its own xterm window
    keyboard_teleop = Node(
        package='edubot_teleop_twist_keyboard', executable='teleop_twist_keyboard',
        name='teleop_keyboard', output='screen',
        prefix='xterm -title "EduBot keyboard teleop (keep this window focused)" '
               '-fa Monospace -fs 11 -geometry 70x24 -e',
        remappings=[('cmd_vel', 'cmd_vel_key')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('teleop')))

    joystick = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('edubot_joystick_node'), 'launch', 'joystick.launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items(),
        condition=IfCondition(LaunchConfiguration('joystick')))

    rviz = Node(
        package='rviz2', executable='rviz2', output='log',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')))

    return [
        LogInfo(msg=f'[edubot] master config: {config_path}'),
        LogInfo(msg=f'[edubot] world "{world_name}" -> {world_path}, spawn {spawn}'),
        SetEnvironmentVariable('IGN_PARTITION', partition),
        SetEnvironmentVariable('GZ_PARTITION', partition),
        set_resource_path, guard_exit, clock_guard, rsp, gazebo, start_controllers, spawn_entity,
        bridge, twist_mux, *([gate] if gate_enabled else []), keyboard_teleop, joystick, rviz,
    ]


def generate_launch_description():
    bringup_share = get_package_share_directory('edubot_bringup')
    # The robot's ~/.bashrc may point Fast DDS at a remote peer list, which stops local
    # discovery (nodes can't see each other). The sim is local, so drop it for these processes.
    return LaunchDescription([
        UnsetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE'),
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=stop_stray_gazebo)])),
        DeclareLaunchArgument('master_config', default_value='', description='Path to root master.yaml'),
        DeclareLaunchArgument('navigation_safety', default_value='false'),
        DeclareLaunchArgument('world', default_value='',
                              description='Environment name from config/worlds.yaml or a .world path '
                                          '(empty = master.yaml world)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rviz_config',
                              default_value=os.path.join(bringup_share, 'rviz', 'teleop.rviz')),
        DeclareLaunchArgument('teleop', default_value='true',
                              description='Open keyboard teleop in an xterm window'),
        DeclareLaunchArgument('joystick', default_value='false'),
        DeclareLaunchArgument('gui', default_value='true',
                              description='Show the Gazebo GUI (false = headless)'),
        DeclareLaunchArgument('spawn_x', default_value=''),
        DeclareLaunchArgument('spawn_y', default_value=''),
        DeclareLaunchArgument('spawn_yaw', default_value=''),
        OpaqueFunction(function=launch_setup),
    ])
