"""AMI = ÉMETTEUR : LiDAR Hesai -> filtre -> alerte, envoyée au Vikibox.
  ros2 launch v2v_bench ami.launch.py method:=udp
  ros2 launch v2v_bench ami.launch.py method:=udp com:=broadcast
  ros2 launch v2v_bench ami.launch.py method:=websocket
Options (toutes ont une valeur par défaut) :
  method:=udp|websocket   com:=unicast|broadcast (UDP seulement)
  encoding:=json|cdr      dest:=<IP du Vikibox>
  cam:=true|false         (mini-CAM : état du véhicule, 10 Hz)
  lidar_driver:=false     (si le système de l'AMI a déjà lancé le Hesai)
  lidar:=ot128|pandar40   (fichier config/lidar/<lidar>.yaml ; ot128 par défaut)
  capteurs:=true          (lance aussi ami_capteurs : CAN + ATLANS, sans nœud de commande ;
                           UNIQUEMENT si le système de l'équipe ne tourne pas :
                           ros2 node list | grep -i -E "can|atlans"  -> doit être vide)
CAM ETSI : lancer à part  ros2 launch v2v_bench ami_etsi.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    lc = LaunchConfiguration
    launch_dir = os.path.join(get_package_share_directory('v2v_bench'), 'launch')

    return LaunchDescription([
        DeclareLaunchArgument('method', default_value='udp',
                              description='udp ou websocket'),
        DeclareLaunchArgument('com', default_value='unicast',
                              description='unicast (une adresse) ou broadcast (tout le sous-réseau, UDP seulement)'),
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
        DeclareLaunchArgument('capteurs', default_value='false',
                              description='true : lancer aussi CAN + ATLANS (ami_capteurs), '
                                          'seulement si le système de l\'équipe ne tourne pas'),
        DeclareLaunchArgument('lidar', default_value='ot128',
                              description='modèle du LiDAR : ot128 ou pandar40'),

        LogInfo(msg=['\n==================================================\n'
                     '  AMI = ÉMETTEUR (LiDAR -> détection -> alerte)\n'
                     '  méthode  : ', lc('method'), ' ', lc('com'), '\n'
                     '  encodage : ', lc('encoding'), '\n'
                     '  LiDAR    : ', lc('lidar'), ' (driver lancé : ', lc('lidar_driver'), ')\n'
                     '  capteurs : ', lc('capteurs'), ' (CAN + ATLANS par ami_capteurs)\n'
                     '  mini-CAM : ', lc('cam'), ' (', lc('cam_rate'), ' Hz)\n'

                     '  UDP       -> envoie au Vikibox ', lc('dest'), ':9101\n'
                     '  WebSocket -> attend le Vikibox sur le port 9001\n'
                     '==================================================']),

        # 0. Capteurs CAN + ATLANS (optionnel, si le système de l'équipe ne tourne pas)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'ami_capteurs.launch.py')),
            condition=IfCondition(lc('capteurs'))),

        # 1. LiDAR Hesai + filtre -> /points_obstacles
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'perception_ami.launch.py')),
            launch_arguments={'ground_enable': lc('ground_enable'),
                              'lidar_height': lc('lidar_height'),
                              'lidar_driver': lc('lidar_driver'),
                              'lidar': lc('lidar')}.items()),

        # 2. Détection + envoi des alertes (+ battement de cœur chaque seconde)
        Node(package='v2v_bench', executable='obstacle_alert', output='screen',
             parameters=[{'transport': lc('method'),
                          'encoding': lc('encoding'),
                          'udp_dest': lc('dest'),
                          'com': lc('com'),
                          'cam_enable': ParameterValue(lc('cam'), value_type=bool),
                          'cam_rate_hz': ParameterValue(lc('cam_rate'), value_type=float)}]),
    ])
