#!/usr/bin/env bash
# Passe une carte Wi-Fi en ad hoc (IBSS) sur le réseau UTAC-V2X, canal 11.
# Usage :  sudo ./adhoc_on.sh <interface> <ip/24>
#   AMI     : sudo ./adhoc_on.sh wlp1s0 10.42.0.1/24
#   Vikibox : sudo ./adhoc_on.sh wlp3s0 10.42.0.2/24
set -e
IF=${1:?interface manquante}; IP=${2:?ip manquante}
SSID=UTAC-V2X; FREQ=2462          # canal 11

rfkill unblock wifi || true
nmcli device set "$IF" managed no || true        # NetworkManager ne touche plus à la carte

if lsmod | grep -q rtl8723be; then                # carte Realtek de l'AMI : couper l'économie d'énergie
  modprobe -r rtl8723be && modprobe rtl8723be ips=0 fwlps=0 swlps=0
  sleep 3
  nmcli device set "$IF" managed no || true
fi

ip link set "$IF" down
iw dev "$IF" set type ibss
ip link set "$IF" up
sleep 2
iw dev "$IF" ibss join "$SSID" "$FREQ" HT20
ip addr flush dev "$IF"
ip addr add "$IP" dev "$IF"
iw dev "$IF" set power_save off 2>/dev/null || true

echo "Attente de la cellule ad hoc..."
for i in $(seq 1 10); do
  iw dev "$IF" link | grep -q "Joined IBSS" && break
  sleep 1
done
echo "---- état ----"
iw dev "$IF" link
ip -br addr show "$IF"
