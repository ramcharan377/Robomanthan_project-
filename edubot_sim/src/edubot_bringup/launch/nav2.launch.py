"""
NAV2:  Gazebo + RViz + keyboard teleop + map_server/AMCL + Nav2 navigation.

  ros2 launch edubot_bringup nav2.launch.py                       # default world + its map
  ros2 launch edubot_bringup nav2.launch.py world:=hall1demo
  ros2 launch edubot_bringup nav2.launch.py world:=small_house map:=my_house.yaml

AMCL is initialised automatically from 'initial_pose' in config/worlds.yaml.
Send goals with the "2D Goal Pose" (Nav2 Goal) tool in RViz.
The keyboard teleop window overrides Nav2 while you hold a key (twist_mux priority).
"""
import os
import runpy
import tempfile
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (UnsetEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, EmitEvent)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch_ros.actions import Node
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def launch_setup(context, *args, **kwargs):
    bringup = get_package_share_directory('edubot_bringup')
    ctrl = get_package_share_directory('edubot_controller')

    # Re-use the world resolver from sim.launch.py
    import importlib.util
    spec = importlib.util.spec_from_file_location(
        'edubot_sim_launch', os.path.join(bringup, 'launch', 'sim.launch.py'))
    sim_mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(sim_mod)
    master = runpy.run_path(os.path.join(bringup, 'launch', 'master_config.py'))
    cfg, config_path = master['load_master'](LaunchConfiguration('master_config').perform(context))
    mode = LaunchConfiguration('automatic_mission').perform(context).lower()
    automatic = mode == 'true' or (mode == 'on_request' and
                                   cfg.get('mission', {}).get('auto_start') is False)
    mission_node = None
    if automatic:
        from edubot_autonomy.goal_selector import validate
        mission = validate(cfg['mission'])
        if mission['enabled'] and mission['mode'] != 'manual':
            mission_node = Node(package='edubot_autonomy', executable='mission_manager',
                                output='screen', parameters=[{'use_sim_time': True, 'master_config': config_path}])
    world_arg = LaunchConfiguration('world').perform(context) or cfg['world']
    _, entry, world_name = sim_mod.resolve_world(world_arg)
    use_master_map = world_arg == cfg['world']

    # ---- map -------------------------------------------------------------
    map_arg = LaunchConfiguration('map').perform(context) or (cfg.get('map') if use_master_map else None) or entry.get('map', '')
    if not map_arg:
        raise RuntimeError(
            f"World '{world_name}' has no Nav2 map yet. Build one with mapping.launch.py, "
            f"save it with utils/save_map.sh, then set 'map:' in root master.yaml "
            f"(or pass map:=<file.yaml>).")
    map_path = map_arg if os.path.isabs(map_arg) else os.path.join(ctrl, 'maps', map_arg)
    if not os.path.isfile(map_path):
        raise RuntimeError(f'Map file not found: {map_path}')

    with open(map_path) as stream:
        map_metadata = yaml.safe_load(stream)
    image_path = os.path.join(os.path.dirname(map_path), map_metadata['image'])
    if not os.path.isfile(image_path):
        raise RuntimeError(f'Map image not found: {image_path}')

    # ---- params with AMCL initial pose for this world ------------------
    overrides = {}
    for key in ('x', 'y', 'yaw'):
        override = LaunchConfiguration('initial_' + key).perform(context)
        if override != '':
            overrides[key] = float(override)
    registered_map = os.path.join(ctrl, 'maps', entry.get('map', ''))
    spawn, pose = master['resolve_poses'](cfg, entry, use_master_map, overrides,
                                          os.path.realpath(map_path) != os.path.realpath(registered_map))

    params_src = LaunchConfiguration('params_file').perform(context)
    with open(params_src, 'r') as f:
        params = yaml.safe_load(f)
    master['apply_navigation'](params, cfg)
    if mission_node is not None and mission['replanning']['enabled']:
        options = mission['replanning']
        smac_share = (get_package_share_directory('nav2_smac_planner')
                      if options.get('planner') == 'lattice' else None)
        master['apply_mission_replanning'](params, options, map_metadata['resolution'], smac_share)
    cleanup = []
    replanning = cfg.get('mission', {}).get('replanning', {})
    if replanning.get('enabled', False):
        source = os.path.join(get_package_share_directory('edubot_autonomy'),
                              'behavior_trees', 'dynamic_replan.xml')
        tree = ET.parse(source)
        tree.find('.//RateController').set('hz', str(float(replanning['frequency'])))
        with tempfile.NamedTemporaryFile(prefix='edubot_replan_', suffix='.xml', delete=False) as bt:
            tree.write(bt, encoding='utf-8', xml_declaration=True)
        params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'] = bt.name
        def remove_tree(context):
            if os.path.exists(bt.name):
                os.unlink(bt.name)
        cleanup.append(RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=remove_tree)])))
    params['map_server']['ros__parameters']['yaml_filename'] = map_path
    params['amcl']['ros__parameters']['set_initial_pose'] = True
    params['amcl']['ros__parameters']['initial_pose'] = {
        'x': float(pose['x']), 'y': float(pose['y']), 'z': 0.0, 'yaw': float(pose['yaw'])}
    tmp = tempfile.NamedTemporaryFile('w', prefix='edubot_nav2_', suffix='.yaml', delete=False)
    yaml.safe_dump(params, tmp)
    tmp.close()

    nav_args = {'use_sim_time': 'true', 'params_file': tmp.name, 'autostart': 'true'}

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'sim.launch.py')),
        launch_arguments={
            'world': world_arg,
            'master_config': config_path,
            'navigation_safety': 'true',
            **{'spawn_' + k: str(v) for k, v in spawn.items()},
            'gui': LaunchConfiguration('gui'),
            'joystick': LaunchConfiguration('joystick'),
            'rviz': LaunchConfiguration('rviz'),
            'teleop': LaunchConfiguration('teleop'),
            'rviz_config': os.path.join(bringup, 'rviz', 'nav2.rviz'),
        }.items())

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'localization_launch.py')),
        launch_arguments={**nav_args, 'map': map_path}.items())

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'navigation_launch.py')),
        launch_arguments=nav_args.items())

    ready = Node(package='edubot_bringup', executable='wait_for_sim_tf.py',
                 output='screen', parameters=[{'use_sim_time': True,
                 'startup_timeout': float(cfg['simulation']['startup_timeout'])}])

    def stage_check(stage):
        return Node(package='edubot_bringup', executable='wait_for_nav_data.py',
                    name='wait_for_'+stage, output='screen',
                    parameters=[{'use_sim_time': True, 'stage': stage,
                                 'startup_timeout': float(cfg['simulation']['startup_timeout'])}])

    loc_ready = stage_check('localization')
    nav_ready = stage_check('navigation')

    def on_navigation_ready(event, context):
        if event.returncode == 0:
            return [LogInfo(msg='[edubot] Navigation ready: map, local and global costmaps verified')] + ([mission_node] if mission_node is not None else [])
        return [EmitEvent(event=Shutdown(reason='Nav2 costmap/lifecycle readiness failed; see waiting messages'))]

    def on_localization_ready(event, context):
        if event.returncode == 0:
            return [navigation, RegisterEventHandler(OnProcessExit(target_action=nav_ready, on_exit=on_navigation_ready)), nav_ready]
        return [EmitEvent(event=Shutdown(reason='Map/AMCL readiness failed; see waiting messages'))]

    def on_ready(event, context):
        if event.returncode == 0:
            return [localization, RegisterEventHandler(OnProcessExit(target_action=loc_ready, on_exit=on_localization_ready)), loc_ready]
        return [EmitEvent(event=Shutdown(reason='Simulation clock/TF readiness failed'))]

    return [
        *cleanup,
        LogInfo(msg=f'[edubot] master config: {config_path}'),
        LogInfo(msg=f'[edubot] Navigation tuning: {cfg["navigation"]}; local window {master["local_size"](cfg["navigation"])} m'),
        LogInfo(msg=f'[edubot] Nav2 map: {map_path}, Gazebo spawn: {spawn}, AMCL initial pose: {pose}'),
        sim,
        RegisterEventHandler(OnProcessExit(target_action=ready, on_exit=on_ready)),
        ready,
    ]


def generate_launch_description():
    ctrl = get_package_share_directory('edubot_controller')
    # The robot's ~/.bashrc may point Fast DDS at a remote peer list, which stops local
    # discovery (nodes can't see each other). The sim is local, so drop it for these processes.
    return LaunchDescription([
        UnsetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE'),
        DeclareLaunchArgument('automatic_mission', default_value='on_request',
                              choices=['on_request', 'true', 'false']),
        DeclareLaunchArgument('master_config', default_value='', description='Path to root master.yaml'),
        DeclareLaunchArgument('world', default_value=''),
        DeclareLaunchArgument('map', default_value='',
                              description='Map yaml (name in edubot_controller/maps or full path). '
                                          'Empty = master.yaml or matching world registry map'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(ctrl, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('joystick', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('teleop', default_value='true',
                              description='Open the keyboard teleop window'),
        DeclareLaunchArgument('initial_x', default_value=''),
        DeclareLaunchArgument('initial_y', default_value=''),
        DeclareLaunchArgument('initial_yaw', default_value=''),
        OpaqueFunction(function=launch_setup),
    ])
