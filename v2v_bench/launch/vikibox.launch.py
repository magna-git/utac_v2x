"""Vikibox = RÉCEPTEUR : reçoit les alertes de l'AMI, les renvoie (écho) et affiche la page web.
  ros2 launch v2v_bench vikibox.launch.py method:=udp
  ros2 launch v2v_bench vikibox.launch.py method:=websocket
Options : method:=udp|websocket   ami:=<IP de l'AMI, utilisée en WebSocket>   web_port:=8080
CAM ETSI : lancer à part  ros2 launch v2v_bench vikibox_etsi.launch.py  (la page l'affiche)
"""
import subprocess

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _my_ips():
    try:
        return subprocess.run(['hostname', '-I'], capture_output=True, text=True).stdout.split()
    except Exception:
        return []


def generate_launch_description():
    lc = LaunchConfiguration
    urls = '\n'.join(f'      http://{ip}:8080' for ip in _my_ips() if ':' not in ip) or '      http://localhost:8080'

    return LaunchDescription([
        DeclareLaunchArgument('method', default_value='udp',
                              description='udp ou websocket (le même que sur l\'AMI)'),
        DeclareLaunchArgument('ami', default_value='172.20.67.39',
                              description='IP de l\'AMI (utilisée en WebSocket)'),
        DeclareLaunchArgument('web_port', default_value='8080'),

        LogInfo(msg=['\n==================================================\n'
                     '  VIKIBOX = RÉCEPTEUR (reçoit + écho + page web)\n'
                     '  méthode : ', lc('method'), '\n'
                     '  UDP       -> écoute sur le port 9101\n'
                     '  WebSocket -> se connecte à l\'AMI ', lc('ami'), ':9001\n'

                     '  Page web (navigateur, PC ou téléphone) :\n' + urls + '\n'
                     '==================================================']),

        Node(package='v2v_bench', executable='alert_receiver', output='screen',
             parameters=[{'transport': lc('method'),
                          'host': lc('ami'),
                          'echo': True,
                          'web_port': lc('web_port')}]),

    ])
