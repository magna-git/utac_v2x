"""AMI = ÉMETTEUR : LiDAR Hesai -> filtre -> alerte, envoyée au Vikibox.
  ros2 launch v2v_bench ami.launch.py method:=udp
  ros2 launch v2v_bench ami.launch.py method:=websocket
Options (toutes ont une valeur par défaut) :
  method:=udp|websocket   encoding:=json|cdr   dest:=<IP du Vikibox>
  cam:=true|false         (mini-CAM : état du véhicule, 10 Hz)
  lidar_driver:=false     (si le système de l'AMI a déjà lancé le Hesai)
  etsi:=true              (envoie AUSSI un vrai CAM ETSI encodé UPER, port 9102)
  station_id:=39          (identifiant ETSI de l'AMI)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    lc = LaunchConfiguration
    launch_dir = os.path.join(get_package_share_directory('v2v_bench'), 'launch')

    return LaunchDescription([
        DeclareLaunchArgument('method', default_value='udp',
                              description='udp ou websocket'),
        DeclareLaunchArgument('encoding', default_value='json',
                              description='json ou cdr'),
        DeclareLaunchArgument('dest', default_value='172.20.67.27',
                              description='IP du Vikibox (utilisée en UDP)'),
        DeclareLaunchArgument('ground_enable', default_value='false'),
        DeclareLaunchArgument('lidar_height', default_value='1.0'),
        DeclareLaunchArgument('cam', default_value='true',
                              description='envoyer le mini-CAM (état du véhicule)'),
        DeclareLaunchArgument('cam_rate', default_value='10.0'),
        DeclareLaunchArgument('lidar_driver', default_value='true',
                              description='false si le driver Hesai tourne déjà'),
        DeclareLaunchArgument('etsi', default_value='false',
                              description='true : envoie aussi un CAM ETSI (UPER) au Vikibox'),
        DeclareLaunchArgument('station_id', default_value='39'),

        LogInfo(msg=['\n==================================================\n'
                     '  AMI = ÉMETTEUR (LiDAR -> détection -> alerte)\n'
                     '  méthode  : ', lc('method'), '\n'
                     '  encodage : ', lc('encoding'), '\n'
                     '  mini-CAM : ', lc('cam'), ' (', lc('cam_rate'), ' Hz)\n'
                     '  CAM ETSI : ', lc('etsi'), ' (UPER, UDP ', lc('dest'), ':9102)\n'
                     '  UDP       -> envoie au Vikibox ', lc('dest'), ':9101\n'
                     '  WebSocket -> attend le Vikibox sur le port 9001\n'
                     '==================================================']),

        # 1. LiDAR Hesai + filtre -> /points_obstacles
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'perception_ami.launch.py')),
            launch_arguments={'ground_enable': lc('ground_enable'),
                              'lidar_height': lc('lidar_height'),
                              'lidar_driver': lc('lidar_driver')}.items()),

        # 2. Détection + envoi des alertes (+ battement de cœur chaque seconde)
        Node(package='v2v_bench', executable='obstacle_alert', output='screen',
             parameters=[{'transport': lc('method'),
                          'encoding': lc('encoding'),
                          'udp_dest': lc('dest'),
                          'cam_enable': ParameterValue(lc('cam'), value_type=bool),
                          'cam_rate_hz': ParameterValue(lc('cam_rate'), value_type=float)}]),
        # 3. Option etsi:=true : vrai CAM ETSI
        #    cam_etsi (remplit le CAM) -> etsi_its_conversion (UPER) -> v2x_link (UDP)
        GroupAction(condition=IfCondition(lc('etsi')), actions=[
            Node(package='v2v_bench', executable='cam_etsi', output='screen',
                 parameters=[{'station_id': ParameterValue(lc('station_id'), value_type=int),
                              'rate_hz': ParameterValue(lc('cam_rate'), value_type=float)}]),
            Node(package='etsi_its_conversion', executable='etsi_its_conversion_node',
                 name='etsi_its_conversion', output='screen',
                 parameters=[{'ros2udp_etsi_types': ['cam'], 'udp2ros_etsi_types': ['cam']}],
                 remappings=[('~/cam/in', '/etsi/cam/out')]),
            Node(package='v2v_bench', executable='v2x_link', output='screen',
                 parameters=[{'role': 'send', 'dest': lc('dest'), 'port': 9102}]),
        ]),
    ])
