"""
TELEOP:  Gazebo + RViz + keyboard teleop.

  ros2 launch edubot_bringup teleop.launch.py
  ros2 launch edubot_bringup teleop.launch.py world:=hall1demo
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import UnsetEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup = get_package_share_directory('edubot_bringup')
    args = ['master_config', 'world', 'gui', 'joystick', 'rviz']
    defaults = {'master_config': '', 'world': '', 'gui': 'true', 'joystick': 'false', 'rviz': 'true'}

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'sim.launch.py')),
        launch_arguments={
            **{a: LaunchConfiguration(a) for a in args},
            'teleop': 'true',
            'rviz_config': os.path.join(bringup, 'rviz', 'teleop.rviz'),
        }.items())

    # The robot's ~/.bashrc may point Fast DDS at a remote peer list, which stops local
    # discovery (nodes can't see each other). The sim is local, so drop it for these processes.
    return LaunchDescription(
        [UnsetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE')] +
        [DeclareLaunchArgument(a, default_value=defaults[a]) for a in args] + [sim])
