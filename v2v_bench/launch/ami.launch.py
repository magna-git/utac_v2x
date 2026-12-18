"""AMI = ÉMETTEUR : LiDAR Hesai -> filtre -> alerte, envoyée au Vikibox.
  ros2 launch v2v_bench ami.launch.py --show-args            (liste des options, ne lance rien)
  ros2 launch v2v_bench ami.launch.py method:=udp
  ros2 launch v2v_bench ami.launch.py method:=udp com:=broadcast
  ros2 launch v2v_bench ami.launch.py method:=websocket reseau:=ruth
Options (toutes ont une valeur par défaut) :
  reseau:=netgear|ruth    (config/reseau/<reseau>.yaml : IP de l'AMI et du Vikibox)
  method:=udp|websocket   com:=unicast|broadcast (UDP seulement)   encoding:=json|cdr
  dest:=<IP du Vikibox>   (remplace celle du fichier réseau)
  source:=lidar|test      (test = alertes générées à 20/s, sans LiDAR : mesure du transport seul)
  cam:=json|etsi|tous|false
                          json (défaut) : notre mini-CAM JSON (avec écho : latence et pertes)
                          etsi : CAM ETSI normé (UPER, ~45 octets) vers le Vikibox, port 9102
                          tous : les deux en même temps ; false : aucun
                          (true = json, pour les anciennes commandes)
  station_id:=39          (identifiant ETSI de l'AMI, cam:=etsi)
  lidar_driver:=auto|true|false
                          auto (défaut) : notre driver Hesai démarre seulement si le port du LiDAR
                          est libre ; s'il est déjà pris (driver de l'équipe), on utilise le sien
                          et tout le reste démarre normalement.
  lidar:=ot128|pandar40   (fichier config/lidar/<lidar>.yaml ; ot128 par défaut)
  capteurs:=true          (lance aussi ami_capteurs : CAN + ATLANS, sans nœud de commande ;
                           UNIQUEMENT si le système de l'équipe ne tourne pas :
                           ros2 node list | grep -i -E "can|atlans"  -> doit être vide)
  csv:=<chemin>           (fichier de résultats ; utilisé par le script campagne)
Exemple, tout en une commande :
  ros2 launch v2v_bench ami.launch.py reseau:=netgear cam:=etsi capteurs:=true
"""
import os
import re
import socket

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SHARE = get_package_share_directory('v2v_bench')
CAM_CHOIX = {'true': 'json', 'json': 'json', 'etsi': 'etsi', 'tous': 'tous', 'false': 'false'}


def etsi_installe():
    """True si la pile ETSI (etsi_its_conversion) est trouvée dans les workspaces sourcés."""
    try:
        get_package_share_directory('etsi_its_conversion')
        return True
    except Exception:
        return False


def load_reseau(nom):
    """config/reseau/<nom>.yaml -> dict (vide si absent)."""
    path = os.path.join(SHARE, 'config', 'reseau', f'{nom}.yaml')
    if not os.path.isfile(path):
        return {}, path
    with open(path) as f:
        return yaml.safe_load(f) or {}, path


def lidar_port(lidar):
    """Port UDP des données du LiDAR, lu dans config/lidar/<lidar>.yaml (2368 par défaut)."""
    try:
        with open(os.path.join(SHARE, 'config', 'lidar', f'{lidar}.yaml')) as f:
            m = re.search(r'^\s*udp_port:\s*(\d+)', f.read(), re.M)
            return int(m.group(1)) if m else 2368
    except OSError:
        return 2368


def port_libre(port):
    """True si personne n'écoute déjà ce port UDP (sinon un autre driver LiDAR tourne)."""
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.bind(('0.0.0.0', port))
        return True
    except OSError:
        return False
    finally:
        s.close()


def setup(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)   # noqa: E731
    launch_dir = os.path.join(SHARE, 'launch')
    actions = []

    # --- Réseau : IP du Vikibox lue dans le fichier, sauf si dest:= est donné ---
    reseau, path = load_reseau(lc('reseau'))
    dest = lc('dest') or str(reseau.get('vikibox_ip', ''))
    if not dest or 'REMPLIR' in dest:
        actions.append(LogInfo(msg=f'ERREUR : IP du Vikibox inconnue. Remplir vikibox_ip dans {path} '
                                   f'ou donner dest:=<IP>'))
        return actions

    # --- CAM : json (notre format), etsi (normé), tous, false ---
    cam = CAM_CHOIX.get(lc('cam').lower())
    if cam is None:
        actions.append(LogInfo(msg=f'ERREUR : cam:={lc("cam")} inconnu (json, etsi, tous ou false)'))
        return actions
    cam_etsi = cam in ('etsi', 'tous')
    if cam_etsi and not etsi_installe():
        actions.append(LogInfo(msg='ATTENTION : cam:=etsi demandé mais etsi_its_conversion est introuvable '
                                   '(sourcer ~/ros2_ws où la pile ETSI est compilée). CAM ETSI non lancé.'))
        cam_etsi = False

    # --- LiDAR : ne jamais bloquer le reste ---
    mode = lc('lidar_driver').lower()
    port = lidar_port(lc('lidar'))
    if lc('source') == 'test':
        driver, why = False, 'source:=test, LiDAR inutile'
    elif mode == 'auto':
        driver = port_libre(port)
        why = (f'port {port} libre : notre driver démarre' if driver else
               f'port {port} déjà pris : un driver LiDAR tourne déjà, on utilise son /lidar_points')
    else:
        driver, why = mode == 'true', f'lidar_driver:={mode}'

    actions.append(LogInfo(msg='\n==================================================\n'
                               '  AMI = ÉMETTEUR (LiDAR -> détection -> alerte)\n'
                               f'  réseau   : {lc("reseau")}  -> Vikibox {dest}\n'
                               f'  méthode  : {lc("method")} {lc("com")}, encodage {lc("encoding")}\n'
                               f'  source   : {lc("source")}\n'
                               f'  LiDAR    : {lc("lidar")} ({why})\n'
                               f'  capteurs : {lc("capteurs")} (CAN + ATLANS par ami_capteurs)\n'
                               f'  CAM      : {cam} ({lc("cam_rate")} Hz)'
                               + (f' ; ETSI -> {dest}:9102, station {lc("station_id")}' if cam_etsi else '')
                               + '\n'
                               '=================================================='))

    # 0. Capteurs CAN + ATLANS (optionnel, si le système de l'équipe ne tourne pas)
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(launch_dir, 'ami_capteurs.launch.py')),
        condition=IfCondition(lc('capteurs'))))

    # 1. LiDAR Hesai (si besoin) + filtre -> /points_obstacles
    if lc('source') != 'test':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'perception_ami.launch.py')),
            launch_arguments={'ground_enable': lc('ground_enable'),
                              'lidar_height': lc('lidar_height'),
                              'lidar_driver': 'true' if driver else 'false',
                              'lidar': lc('lidar')}.items()))

    # 2. Détection + envoi des alertes (+ battement de cœur chaque seconde)
    actions.append(Node(
        package='v2v_bench', executable='obstacle_alert', output='screen',
        parameters=[{'transport': lc('method'),
                     'encoding': lc('encoding'),
                     'udp_dest': dest,
                     'com': lc('com'),
                     'source': lc('source'),
                     'csv_path': lc('csv'),
                     'cam_enable': cam in ('json', 'tous'),
                     'cam_rate_hz': float(lc('cam_rate'))}]))

    # 3. CAM ETSI (cam_etsi -> encodage UPER -> UDP 9102), même cadence que le mini-CAM
    if cam_etsi:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'ami_etsi.launch.py')),
            launch_arguments={'dest': dest, 'station_id': lc('station_id'),
                              'rate': lc('cam_rate')}.items()))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('reseau', default_value='netgear',
                              description='netgear ou ruth (fichier config/reseau/<reseau>.yaml)'),
        DeclareLaunchArgument('method', default_value='udp', description='udp ou websocket'),
        DeclareLaunchArgument('com', default_value='unicast',
                              description='unicast (une adresse) ou broadcast (tout le sous-réseau, UDP seulement)'),
        DeclareLaunchArgument('encoding', default_value='json', description='json ou cdr'),
        DeclareLaunchArgument('dest', default_value='',
                              description='IP du Vikibox (vide = celle du fichier réseau)'),
        DeclareLaunchArgument('source', default_value='lidar',
                              description='lidar (vrai obstacle) ou test (alertes générées, sans LiDAR)'),
        DeclareLaunchArgument('ground_enable', default_value='false'),
        DeclareLaunchArgument('lidar_height', default_value='1.0'),
        DeclareLaunchArgument('station_id', default_value='39',
                              description='identifiant ETSI de l\'AMI (cam:=etsi)'),
        DeclareLaunchArgument('cam', default_value='json',
                              description='json (mini-CAM), etsi (CAM ETSI UPER), tous ou false'),
        DeclareLaunchArgument('cam_rate', default_value='10.0'),
        DeclareLaunchArgument('lidar_driver', default_value='auto',
                              description='auto (démarre si le port du LiDAR est libre), true ou false'),
        DeclareLaunchArgument('capteurs', default_value='false',
                              description='true : lancer aussi CAN + ATLANS (ami_capteurs), '
                                          'seulement si le système de l\'équipe ne tourne pas'),
        DeclareLaunchArgument('lidar', default_value='ot128',
                              description='modèle du LiDAR : ot128 ou pandar40'),
        DeclareLaunchArgument('csv', default_value='',
                              description='fichier CSV des résultats (vide = ~/v2v_results/...)'),
        OpaqueFunction(function=setup),
    ])
