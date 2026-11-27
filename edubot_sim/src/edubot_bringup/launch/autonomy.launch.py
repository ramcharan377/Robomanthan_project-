"""Reuse the tested Nav2 launch; automatic missions start after readiness."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    defaults={'master_config':'','world':'','map':'','gui':'true','rviz':'true','teleop':'false','joystick':'false'}
    return LaunchDescription([DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()]+[
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('edubot_bringup'),'launch','nav2.launch.py')),
        launch_arguments={**{k:LaunchConfiguration(k) for k in defaults},'automatic_mission':'true'}.items())])
