"""Perception AMI : driver Hesai (avec NOTRE fichier de config) + lidar_objects -> /points_obstacles

  lidar:=ot128 (défaut) | pandar40   -> config/lidar/<lidar>.yaml
  lidar_driver:=false                -> ne pas lancer le driver (le système de l'AMI le lance déjà)

Les fichiers de l'équipe (ami_ws) ne sont pas modifiés : le driver Hesai reçoit le chemin
de notre fichier avec son paramètre config_path (comme dans ami/launch/hesai_lidar/start.py).
Nouveau LiDAR = ajouter config/lidar/<nom>.yaml, puis lidar:=<nom>.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    lc = LaunchConfiguration
    lidar_config = PathJoinSubstitution(
        [FindPackageShare('v2v_bench'), 'config', 'lidar', [lc('lidar'), '.yaml']])

    return LaunchDescription([
        DeclareLaunchArgument('lidar', default_value='ot128',
                              description='modèle du LiDAR : ot128 ou pandar40 (fichier config/lidar/<lidar>.yaml)'),
        DeclareLaunchArgument('lidar_driver', default_value='true',
                              description='false si le driver Hesai tourne déjà'),
        DeclareLaunchArgument('input_topic', default_value='/lidar_points'),
        DeclareLaunchArgument('lidar_height', default_value='1.0'),
        DeclareLaunchArgument('ground_enable', default_value='true'),
        DeclareLaunchArgument('voxel_size', default_value='0.1'),

        # 1. Driver Hesai -> /lidar_points (mêmes namespace et paramètre que le launch de l'équipe)
        Node(namespace='hesai_ros_driver', package='hesai_ros_driver',
             executable='hesai_ros_driver_node', output='screen',
             parameters=[{'config_path': lidar_config}],
             condition=IfCondition(lc('lidar_driver'))),

        # 2. Filtrage -> /points_obstacles
        Node(package='v2v_bench', executable='lidar_objects', output='screen',
             parameters=[{'input_topic': lc('input_topic'),
                          'lidar_height': lc('lidar_height'),
                          'ground_enable': lc('ground_enable'),
                          'voxel_size': lc('voxel_size')}]),
    ])
