"""AMI : lance SEULEMENT la lecture des capteurs (CAN + ATLANS), rien qui commande la voiture.

  ros2 launch v2v_bench ami_capteurs.launch.py
  ros2 launch v2v_bench ami_capteurs.launch.py atlans:=false

À utiliser UNIQUEMENT quand le système de l'équipe (ami.launch.xml) n'est PAS lancé :
sinon les mêmes nœuds tourneraient deux fois (ports UDP déjà pris, topics en double).
Vérifier avant :  ros2 node list | grep -i -E "can|atlans"   -> doit être vide.

Reprend les fichiers de l'équipe (paquet `ami`) sans les modifier :
  can_udp/can_udp_bridge.launch.xml   pont UDP <-> CAN
  can_udp/can_gateway.launch.xml      décodage CAN (DBC) -> /can_ami/..., /can_continental/...
  atlans/ixblue_ins_driver.launch.xml GPS / centrale inertielle ATLANS
Ne lance PAS : direction, accélérateur, odométrie, Arduino, ami_control.
Prérequis : source ~/ami_ws/software/ros2/install/setup.bash
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    ami = os.path.join(get_package_share_directory('ami'), 'launch')

    def inclure(chemin, condition=None):
        return IncludeLaunchDescription(
            AnyLaunchDescriptionSource(os.path.join(ami, chemin)), condition=condition)

    return LaunchDescription([
        DeclareLaunchArgument('atlans', default_value='true',
                              description='false pour ne pas lancer le driver ATLANS'),
        LogInfo(msg='\n==================================================\n'
                    '  AMI : lecture des capteurs seulement (CAN + ATLANS)\n'
                    '  Aucun nœud de commande (direction, accélérateur, contrôle)\n'
                    '  Ne pas utiliser si ami.launch.xml de l\'équipe tourne déjà\n'
                    '=================================================='),
        inclure('can_udp/can_udp_bridge.launch.xml'),
        inclure('can_udp/can_gateway.launch.xml'),
        inclure('atlans/ixblue_ins_driver.launch.xml',
                IfCondition(LaunchConfiguration('atlans'))),
    ])
