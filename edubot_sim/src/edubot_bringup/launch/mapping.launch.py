"""
MAPPING:  Gazebo + RViz + keyboard teleop + slam_toolbox (online async mapping).

  ros2 launch edubot_bringup mapping.launch.py
  ros2 launch edubot_bringup mapping.launch.py world:=small_house

Drive around with the keyboard window, then save the map with:
  ./utils/save_map.sh <map_name>
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import UnsetEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = get_package_share_directory('edubot_bringup')
    ctrl = get_package_share_directory('edubot_controller')
    args = ['master_config', 'world', 'gui', 'joystick', 'rviz', 'teleop']
    defaults = {'master_config': '', 'world': '', 'gui': 'true', 'joystick': 'false', 'rviz': 'true', 'teleop': 'true'}

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'sim.launch.py')),
        launch_arguments={
            **{a: LaunchConfiguration(a) for a in args},
            'rviz_config': os.path.join(bringup, 'rviz', 'mapping.rviz'),
        }.items())

    slam = Node(
        package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
        output='screen',
        parameters=[LaunchConfiguration('slam_params_file'), {'use_sim_time': True}])

    # The robot's ~/.bashrc may point Fast DDS at a remote peer list, which stops local
    # discovery (nodes can't see each other). The sim is local, so drop it for these processes.
    return LaunchDescription(
        [UnsetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE')] +
        [DeclareLaunchArgument(a, default_value=defaults[a]) for a in args] + [
            DeclareLaunchArgument(
                'slam_params_file',
                default_value=os.path.join(ctrl, 'config', 'mapper_params_online_async_mapping.yaml')),
            sim,
            slam,
        ])
