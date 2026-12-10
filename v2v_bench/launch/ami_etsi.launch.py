"""AMI : CAM ETSI seulement (à lancer dans un 2e terminal, à côté de ami.launch.py).
  ros2 launch v2v_bench ami_etsi.launch.py
Options : dest:=<IP du Vikibox>   station_id:=39   rate:=10.0

  cam_etsi (remplit le CAM) -> /etsi/cam/out
  -> etsi_its_conversion (encodage UPER) -> /etsi_its_conversion/udp/out
  -> v2x_link (UDP dest:9102)
Pré-requis : sudo apt install ros-$ROS_DISTRO-etsi-its-messages
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    lc = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('dest', default_value='172.20.67.27', description='IP du Vikibox'),
        DeclareLaunchArgument('station_id', default_value='39', description='identifiant ETSI de l\'AMI'),
        DeclareLaunchArgument('rate', default_value='10.0', description='CAM par seconde'),

        LogInfo(msg=['\n==================================================\n'
                     '  AMI : CAM ETSI (UPER) -> ', lc('dest'), ':9102\n'
                     '  station ', lc('station_id'), ', ', lc('rate'), ' Hz\n'
                     '==================================================']),

        Node(package='v2v_bench', executable='cam_etsi', output='screen',
             parameters=[{'station_id': ParameterValue(lc('station_id'), value_type=int),
                          'rate_hz': ParameterValue(lc('rate'), value_type=float)}]),
        Node(package='etsi_its_conversion', executable='etsi_its_conversion_node',
             name='etsi_its_conversion', output='screen',
             parameters=[{'ros2udp_etsi_types': ['cam'], 'udp2ros_etsi_types': ['cam']}],
             remappings=[('~/cam/in', '/etsi/cam/out')]),
        Node(package='v2v_bench', executable='v2x_link', output='screen',
             parameters=[{'role': 'send', 'dest': lc('dest'), 'port': 9102}]),
    ])
