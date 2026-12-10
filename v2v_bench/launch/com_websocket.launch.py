"""Communication WebSocket : obstacle_alert (serveur, port 9001)"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    lc = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('encoding', default_value='json'),
        DeclareLaunchArgument('port', default_value='9001'),
        Node(package='v2v_bench', executable='obstacle_alert', output='screen',
             parameters=[{'transport': 'websocket',
                          'encoding': lc('encoding'),
                          'port': lc('port')}]),
    ])
