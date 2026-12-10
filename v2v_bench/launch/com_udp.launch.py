"""Communication UDP unicast : obstacle_alert envoie à udp_dest:udp_port
Entrée : /points_obstacles (fourni par un launch perception_*)
Récepteur (autre machine) : ros2 run v2v_bench alert_receiver --ros-args -p transport:=udp
  ros2 launch v2v_bench com_udp.launch.py encoding:=cdr udp_dest:=172.20.67.27
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    lc = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('encoding', default_value='json'),        # json | cdr
        DeclareLaunchArgument('udp_dest', default_value='172.20.67.27'),  # IP du récepteur
        DeclareLaunchArgument('udp_port', default_value='9101'),

        Node(package='v2v_bench', executable='obstacle_alert', output='screen',
             parameters=[{'transport': 'udp',
                          'encoding': lc('encoding'),
                          'udp_dest': lc('udp_dest'),
                          'udp_port': lc('udp_port')}]),
    ])
