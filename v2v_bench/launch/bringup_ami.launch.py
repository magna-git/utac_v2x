"""Bringup AMI (version détaillée) : perception + com_<method>.launch.py
  ros2 launch v2v_bench bringup_ami.launch.py method:=udp encoding:=json
Pour la démo, préférer : ros2 launch v2v_bench ami.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    lc = LaunchConfiguration
    launch_dir = os.path.join(get_package_share_directory('v2v_bench'), 'launch')
    return LaunchDescription([
        DeclareLaunchArgument('method', default_value='websocket'),
        DeclareLaunchArgument('encoding', default_value='json'),
        DeclareLaunchArgument('ground_enable', default_value='false'),
        DeclareLaunchArgument('lidar_height', default_value='1.0'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'perception_ami.launch.py')),
            launch_arguments={'ground_enable': lc('ground_enable'),
                              'lidar_height': lc('lidar_height')}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource([launch_dir, '/com_', lc('method'), '.launch.py']),
            launch_arguments={'encoding': lc('encoding')}.items()),
    ])
