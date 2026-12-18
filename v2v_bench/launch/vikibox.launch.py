"""Vikibox = RÉCEPTEUR : reçoit les alertes de l'AMI, les renvoie (écho) et affiche la page web.
  ros2 launch v2v_bench vikibox.launch.py                    (écoute UDP ET WebSocket : on n'y touche plus)
  ros2 launch v2v_bench vikibox.launch.py reseau:=ruth
Options :
  reseau:=netgear|ruth          (config/reseau/<reseau>.yaml : IP de l'AMI, point de référence)
  method:=tous|udp|websocket    (tous par défaut : c'est l'AMI qui choisit ce qu'elle envoie)
  ami:=<IP de l'AMI>            (remplace celle du fichier réseau ; utilisée en WebSocket)
  web_port:=8080
  etsi:=auto|true|false         (réception du CAM ETSI, port 9102 ; auto = si la pile ETSI est installée)
"""
import math
import os
import subprocess

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _my_ips():
    try:
        return subprocess.run(['hostname', '-I'], capture_output=True, text=True).stdout.split()
    except Exception:
        return []


def _num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return math.nan


def _etsi_installe():
    try:
        get_package_share_directory('etsi_its_conversion')
        return True
    except Exception:
        return False


def setup(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)   # noqa: E731
    path = os.path.join(get_package_share_directory('v2v_bench'), 'config', 'reseau', f'{lc("reseau")}.yaml')
    reseau = {}
    if os.path.isfile(path):
        with open(path) as f:
            reseau = yaml.safe_load(f) or {}
    ami = lc('ami') or str(reseau.get('ami_ip', ''))
    if 'REMPLIR' in ami:
        ami = ''
    port = lc('web_port')
    urls = '\n'.join(f'      http://{ip}:{port}' for ip in _my_ips() if ':' not in ip) or f'      http://localhost:{port}'
    ref_lat, ref_lon = _num(reseau.get('ref_lat')), _num(reseau.get('ref_lon'))
    ref_txt = 'bouton de la page web' if math.isnan(ref_lat) else f'{ref_lat:.6f}, {ref_lon:.6f} (fichier)'

    params = {'transport': lc('method'), 'host': ami or '127.0.0.1', 'echo': True, 'web_port': int(port)}
    if not math.isnan(ref_lat) and not math.isnan(ref_lon):   # sinon : bouton de la page web
        params.update(ref_lat=ref_lat, ref_lon=ref_lon)

    mode = lc('etsi').lower()
    etsi = _etsi_installe() if mode == 'auto' else mode == 'true'
    if etsi and not _etsi_installe():
        etsi = False
        etsi_txt = 'demandé mais etsi_its_conversion introuvable : non lancé'
    else:
        etsi_txt = 'écoute sur le port 9102 + décodage' if etsi else f'non ({mode})'

    actions = [
        LogInfo(msg='\n==================================================\n'
                    '  VIKIBOX = RÉCEPTEUR (reçoit + écho + page web)\n'
                    f'  réseau  : {lc("reseau")}   méthode : {lc("method")}\n'
                    '  UDP       -> écoute sur le port 9101\n'
                    f'  WebSocket -> se connecte à l\'AMI {ami or "(IP inconnue : ami:=<IP>)"}:9001\n'
                    f'  CAM ETSI  -> {etsi_txt}\n'
                    f'  point de référence : {ref_txt}\n'
                    '  Page web (navigateur, PC ou téléphone) :\n' + urls + '\n'
                    '=================================================='),
        Node(package='v2v_bench', executable='alert_receiver', output='screen',
             parameters=[params]),
    ]
    if etsi:
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('v2v_bench'), 'launch', 'vikibox_etsi.launch.py'))))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('reseau', default_value='netgear',
                              description='netgear ou ruth (fichier config/reseau/<reseau>.yaml)'),
        DeclareLaunchArgument('method', default_value='tous',
                              description='tous (UDP et WebSocket à la fois), udp ou websocket'),
        DeclareLaunchArgument('ami', default_value='',
                              description='IP de l\'AMI (vide = celle du fichier réseau)'),
        DeclareLaunchArgument('web_port', default_value='8080'),
        DeclareLaunchArgument('etsi', default_value='auto',
                              description='auto (si la pile ETSI est installée), true ou false'),
        OpaqueFunction(function=setup),
    ])
