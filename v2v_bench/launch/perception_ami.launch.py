"""Perception AMI : driver Hesai (launch de l'équipe) + lidar_objects -> /points_obstacles"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    lc = LaunchConfiguration
    hesai_start = os.path.join(
        get_package_share_directory('ami'), 'launch', 'hesai_lidar', 'start.py')

    return LaunchDescription([
        DeclareLaunchArgument('input_topic', default_value='/lidar_points'),
        DeclareLaunchArgument('lidar_height', default_value='1.0'),
        DeclareLaunchArgument('ground_enable', default_value='true'),
        DeclareLaunchArgument('voxel_size', default_value='0.1'),
        DeclareLaunchArgument('lidar_driver', default_value='true',
                              description='false si le driver Hesai tourne déjà'),

        IncludeLaunchDescription(PythonLaunchDescriptionSource(hesai_start),
                                 condition=IfCondition(LaunchConfiguration('lidar_driver'))),

        Node(package='v2v_bench', executable='lidar_objects', output='screen',
             parameters=[{'input_topic': lc('input_topic'),
                          'lidar_height': lc('lidar_height'),
                          'ground_enable': lc('ground_enable'),
                          'voxel_size': lc('voxel_size')}]),
    ])
