# UTAC V2X — communication entre la Citroën AMI et le Vikibox

Projet PING ESIGELEC / Challenge UTAC. Deux packages ROS 2 (Jazzy sur l'AMI, Humble sur le Vikibox) :

| Dossier | Package | Statut |
|---|---|---|
| [`v2v_bench/`](v2v_bench/) | **banc V2V actuel** (déc. 2026) : LiDAR → alerte obstacle, mini-CAM et CAM ETSI (UPER), mesure du temps de réception, page web | **utilisé** |
| [`utac_v2x/`](utac_v2x/) | première version (jusqu'au 3 déc. 2026) : transports unicast / broadcast / ad hoc | archivé |

## Installation (dans un workspace ROS 2)

    cd ~/ros2_ws/src && git clone https://github.com/magna-git/utac_v2x.git
    sudo apt install ros-$ROS_DISTRO-etsi-its-messages     # pour l'option etsi:=true
    cd ~/ros2_ws && colcon build --packages-select v2v_bench && source install/setup.bash

## Démo

    # Une seule commande par machine :
    ros2 launch v2v_bench vikibox.launch.py reseau:=netgear                          # Vikibox : UDP + WebSocket + CAM ETSI (etsi:=auto), page web :8080
    ros2 launch v2v_bench ami.launch.py reseau:=netgear cam:=etsi capteurs:=true     # AMI : LiDAR -> alerte, CAM ETSI, capteurs CAN + ATLANS
    # cam:=json (mini-CAM, défaut) | etsi | tous | false

Détails : [`v2v_bench/README.md`](v2v_bench/README.md). Tests des conversions ETSI : `cd v2v_bench && python3 -m pytest test/ -v`.
