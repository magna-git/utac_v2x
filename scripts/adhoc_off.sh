#!/usr/bin/env bash
# adhoc_off.sh : quitte l'ad hoc et rend la carte a NetworkManager
#   AMI     : sudo ./adhoc_off.sh wlp1s0 NETGEAR79
#   Vikibox : sudo ./adhoc_off.sh wlp3s0 NETGEAR79-5G
set -u
IFACE=${1:?carte manquante, ex. wlp1s0}
CONN=${2:-}
[ "$(id -u)" -eq 0 ] || { echo "a lancer avec sudo"; exit 1; }
DRIVER=$(basename "$(readlink -f /sys/class/net/$IFACE/device/driver)")
echo "== $IFACE ($DRIVER) -> retour au Wi-Fi normal"

iw dev "$IFACE" ibss leave 2>/dev/null
ip link set "$IFACE" down
iw dev "$IFACE" set type managed
ip addr flush dev "$IFACE"

if [ "$DRIVER" = "rtl8723be" ]; then
  modprobe -r rtl8723be; sleep 2
  modprobe rtl8723be; sleep 4
fi

nmcli device set "$IFACE" managed yes; sleep 5
[ -n "$CONN" ] && nmcli connection up "$CONN"
nmcli -t -f NAME,DEVICE connection show --active
