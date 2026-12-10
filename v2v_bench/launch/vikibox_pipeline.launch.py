"""Pipeline complet Vikibox : driver Velodyne -> lidar_objects -> obstacle_alert
ros2 launch v2v_bench vikibox_pipeline.launch.py lidar_height:=0.80 encoding:=cdr
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    lc = LaunchConfiguration
    velodyne_transform = os.path.join(
        get_package_share_directory('velodyne_pointcloud'),
        'launch', 'velodyne_transform_node-VLP16-launch.py')

    return LaunchDescription([
        DeclareLaunchArgument('device_ip', default_value='192.168.199.201'),
        DeclareLaunchArgument('lidar_height', default_value='1.0'),
        DeclareLaunchArgument('ground_enable', default_value='true'),
        DeclareLaunchArgument('voxel_size', default_value='0.1'),
        DeclareLaunchArgument('encoding', default_value='json'),

        # 1. Driver Velodyne : paquets UDP -> /velodyne_packets
        Node(package='velodyne_driver', executable='velodyne_driver_node',
             output='screen',
             parameters=[{'device_ip': lc('device_ip'), 'model': 'VLP16'}]),

        # 2. Conversion : /velodyne_packets -> /velodyne_points
        IncludeLaunchDescription(PythonLaunchDescriptionSource(velodyne_transform)),

        # 3. Filtrage : /velodyne_points -> /points_obstacles
        Node(package='v2v_bench', executable='lidar_objects', output='screen',
             parameters=[{'lidar_height': lc('lidar_height'),
                          'ground_enable': lc('ground_enable'),
                          'voxel_size': lc('voxel_size')}]),

        # 4. Alerte : /points_obstacles -> WebSocket ws://<ip>:9001
        Node(package='v2v_bench', executable='obstacle_alert', output='screen',
             parameters=[{'encoding': lc('encoding')}]),
    ])
