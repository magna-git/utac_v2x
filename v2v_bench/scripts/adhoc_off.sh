#!/usr/bin/env bash
# Quitte l'ad hoc et rend la carte à NetworkManager (retour au Netgear).
# Usage :  sudo ./adhoc_off.sh <interface> [nom_connexion_wifi]
#   AMI : sudo ./adhoc_off.sh wlp1s0 NETGEAR79
IF=${1:?interface manquante}; CON=${2:-}
iw dev "$IF" ibss leave 2>/dev/null || true
ip addr flush dev "$IF"
ip link set "$IF" down
iw dev "$IF" set type managed
ip link set "$IF" up
nmcli device set "$IF" managed yes
sleep 2
[ -n "$CON" ] && nmcli connection up "$CON"
ip -br addr show "$IF"
