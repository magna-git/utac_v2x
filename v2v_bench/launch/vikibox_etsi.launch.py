"""Vikibox : réception du CAM ETSI seulement (2e terminal, à côté de vikibox.launch.py).
  ros2 launch v2v_bench vikibox_etsi.launch.py

  v2x_link (UDP 9102) -> /etsi_its_conversion/udp/in
  -> etsi_its_conversion (décodage UPER) -> /etsi_its_conversion/cam/out
La page web de vikibox.launch.py affiche automatiquement le CAM ETSI reçu.
Pré-requis : sudo apt install ros-$ROS_DISTRO-etsi-its-messages
"""
from launch import LaunchDescription
from launch.actions import LogInfo
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        LogInfo(msg='\n==================================================\n'
                    '  VIKIBOX : réception du CAM ETSI (UDP 9102) + décodage\n'
                    '  vérifier : ros2 topic echo /etsi_its_conversion/cam/out --once\n'
                    '=================================================='),
        Node(package='v2v_bench', executable='v2x_link', output='screen',
             parameters=[{'role': 'recv', 'port': 9102}]),
        Node(package='etsi_its_conversion', executable='etsi_its_conversion_node',
             name='etsi_its_conversion', output='screen',
             parameters=[{'ros2udp_etsi_types': ['cam'], 'udp2ros_etsi_types': ['cam']}]),
    ])
