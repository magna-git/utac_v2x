# v2v_bench

Banc de test V2V (PING / Challenge UTAC) : le LiDAR de l'AMI détecte un obstacle, l'AMI envoie
une alerte au Vikibox, le Vikibox la renvoie (écho) et l'AMI mesure le temps de réception.

## Démo : 2 commandes

| Machine | Rôle | Commande |
|---|---|---|
| AMI | émetteur (LiDAR + alerte) | `ros2 launch v2v_bench ami.launch.py method:=udp` |
| Vikibox | récepteur (écho + page web) | `ros2 launch v2v_bench vikibox.launch.py method:=udp` |

Pour WebSocket : `method:=websocket` **sur les deux machines**.

Page web (sur le Vikibox, ouvrable depuis un PC ou un téléphone du même réseau) :
`http://<IP du Vikibox>:8080` (l'adresse exacte s'affiche au lancement).

### Options (valeurs par défaut entre parenthèses)

- AMI : `method` (udp), `encoding` (json | cdr), `dest` (172.20.67.27 = IP du Vikibox)
- Vikibox : `method` (udp), `ami` (172.20.67.39 = IP de l'AMI, pour WebSocket), `web_port` (8080)

En ad hoc : `dest:=10.42.0.2` sur l'AMI, `ami:=10.42.0.1` sur le Vikibox.

## Avant de lancer (chaque nouveau terminal)

```bash
# AMI
source ~/ami_ws/software/ros2/install/setup.bash && source ~/ros2_ws/install/setup.bash
# Vikibox
source ~/ros2_ws/install/setup.bash
```

## Ports

| Usage | Port |
|---|---|
| Alertes WebSocket | 9001 |
| Alertes UDP | 9101 |
| Page web | 8080 |
| ws_bench / udp_bench | 9000 / 9100 |

## Résultats

Chaque test écrit un CSV dans `~/v2v_results/` (sur l'AMI). Le résumé s'affiche à l'arrêt (Ctrl+C).

## Ad hoc

```bash
sudo ~/ros2_ws/src/v2v_bench/scripts/adhoc_on.sh wlp1s0 10.42.0.1/24     # AMI
sudo ~/ros2_ws/src/v2v_bench/scripts/adhoc_on.sh wlp3s0 10.42.0.2/24     # Vikibox
sudo ~/ros2_ws/src/v2v_bench/scripts/adhoc_off.sh wlp1s0 NETGEAR79       # AMI : retour au Netgear
```

## Autres outils

- `ws_bench`, `udp_bench` : messages de test de taille choisie (50 o, 1 Ko, 51 Ko...)
- `vikibox_pipeline.launch.py` : pipeline LiDAR du Vikibox (Velodyne)
- `bringup_ami.launch.py` : version détaillée du lancement AMI

## Mini-CAM (état de l'AMI) — v0.3.0

L'AMI envoie, en plus des alertes, un message `type: "cam"` à 10 Hz (JSON) :
vitesse (km/h, signée), sens de marche, accélérations et lacet (Continental, valeurs brutes),
position et cap (ATLANS), longueur et largeur du véhicule.
Une valeur absente ou plus vieille que 1 s est envoyée à `null` (= non disponible).

Le nœud ne lance rien : il lit les topics du système de l'AMI (`ami.launch.xml`, lancé par l'équipe).

| Donnée | Topic lu |
|---|---|
| vitesse | `/can_ami/signal/Vitesse_Vehicule` |
| sens (0 arrière, 1 neutre, 2 avant) | `/can_ami/signal/Sens_Avancement` |
| accélérations, lacet | `/can_continental/signal/LONG_ACC`, `LAT_ACC`, `YAW_RATE` |
| position | `/ixblue_ins_driver/standard/navsatfix` |
| cap | `/ixblue_ins_driver/standard/imu` |

Lancement sur l'AMI quand `ami.launch.xml` tourne déjà (évite un 2e driver Hesai) :

    ros2 launch v2v_bench ami.launch.py method:=udp lidar_driver:=false

Options : `cam:=false` (désactiver), `cam_rate:=5.0`.
Sur le Vikibox, la page web affiche la section « État de l'AMI (mini-CAM) » ;
les CAM sont aussi republiés sur `/v2v/cam` (std_msgs/String).

À vérifier : position et cap (ATLANS « waiting for position » à l'intérieur), convention du cap,
unités du Continental, valeur 3 de `Sens_Avancement`, dimensions de l'AMI.

## CAM ETSI (UPER) — v0.4.0

Launch **séparés**, à lancer dans un 2e terminal à côté des launch habituels (qui ne changent pas) :
l'AMI envoie un **vrai CAM ETSI** (EN 302 637-2 V1.4.1), encodé en UPER par le dépôt ika `etsi_its_messages`.

Pré-requis (les deux machines) : `sudo apt install ros-$ROS_DISTRO-etsi-its-messages`

    # Vikibox : terminal 1 (comme avant) + terminal 2 (ETSI)
    ros2 launch v2v_bench vikibox.launch.py method:=udp
    ros2 launch v2v_bench vikibox_etsi.launch.py
    # AMI : terminal 1 (comme avant) + terminal 2 (ETSI)
    ros2 launch v2v_bench ami.launch.py method:=udp lidar_driver:=false
    ros2 launch v2v_bench ami_etsi.launch.py

Problème connu (AMI, 10/12/2026) : `undefined symbol ... fastcdr ... serialize` au premier CAM.
Les paquets ETSI attendent ros-jazzy-fastcdr 2.2.8, l'AMI a la 2.2.5 :
`sudo apt install --only-upgrade ros-jazzy-fastcdr` (avec l'accord de l'équipe, système de l'AMI arrêté).

Chaîne :

    AMI     : vehicle_state -> cam_etsi -> /etsi/cam/out -> etsi_its_conversion (UPER)
              -> /etsi_its_conversion/udp/out -> v2x_link (UDP 9102)
    Vikibox : v2x_link (UDP 9102) -> /etsi_its_conversion/udp/in -> etsi_its_conversion
              -> /etsi_its_conversion/cam/out (message CAM décodé)

| Fichier | Rôle |
|---|---|
| `v2v_bench/etsi_units.py` | formules : nos unités -> entiers ETSI (testées : `python3 -m pytest test/ -v`) |
| `v2v_bench/cam_etsi.py` | remplit le message `etsi_its_cam_msgs/CAM` (10 Hz), `UNAVAILABLE` si donnée absente |
| `v2v_bench/v2x_link.py` | transport UDP des octets UPER ; seule brique à changer pour un OBU |
| `test/test_etsi_units.py` | 7 tests des conversions |

Vérifications sur l'AMI :

    ros2 topic echo /etsi/cam/out --once                 # CAM rempli (message ROS)
    ros2 topic echo /etsi_its_conversion/udp/out --once  # octets UPER (4 octets BTP + CAM)

## LiDAR : un fichier de configuration par modèle

Le driver Hesai est lancé avec NOTRE fichier (paramètre `config_path`), les fichiers de l'équipe ne sont pas modifiés.

| Fichier | LiDAR |
|---|---|
| `config/lidar/ot128.yaml` | Hesai OT128, **par défaut** depuis le 10/12/2026 (adresse et calibration à finaliser, voir l'en-tête du fichier) |
| `config/lidar/pandar40.yaml` | Hesai Pandar40, copie exacte de l'ancienne configuration |

    ros2 launch v2v_bench ami.launch.py                   # OT128
    ros2 launch v2v_bench ami.launch.py lidar:=pandar40   # ancien LiDAR

Nouveau LiDAR : copier un des fichiers en `config/lidar/<nom>.yaml`, l'adapter, puis `lidar:=<nom>`.

## Campagne de mesures (v0.5)

Vikibox, une seule fois (écoute UDP **et** WebSocket, l'AMI choisit) :

    ros2 launch v2v_bench vikibox.launch.py reseau:=netgear

AMI :

    ros2 run v2v_bench campagne --reseau netgear --essai              # répétition en labo, 20 s par scénario
    ros2 run v2v_bench campagne --reseau netgear --position parking   # mesure, 2 min par scénario
    ros2 run v2v_bench campagne --reseau ruth --position loin --rapide
    ros2 run v2v_bench analyse ~/v2v_resultats                        # résumé + graphiques de tout

Réglages : `config/reseau/<reseau>.yaml` (IP, interface Wi-Fi, point de référence) et
`config/campagne.yaml` (scénarios, durée, prioritaires ★). Rien n'est écrit en dur.
LiDAR : `lidar_driver:=auto` par défaut, notre driver ne démarre que si le port du LiDAR est libre.
