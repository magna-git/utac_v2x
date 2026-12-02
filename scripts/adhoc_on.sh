#!/usr/bin/env bash
# adhoc_on.sh : passe une carte Wi-Fi en ad hoc (IBSS), sans NetworkManager
#   sudo ./adhoc_on.sh <carte> <ip/masque> [garde_s] [connexion_retour]
#   AMI     : sudo ./adhoc_on.sh wlp1s0 10.42.0.1/24 300 NETGEAR79
#   Vikibox : sudo ./adhoc_on.sh wlp3s0 10.42.0.2/24 0
set -u
IFACE=${1:?carte manquante, ex. wlp1s0}
ADDR=${2:?adresse manquante, ex. 10.42.0.1/24}
GUARD=${3:-300}
RETURN_CONN=${4:-}
SSID=${SSID:-UTAC-V2X}
FREQ=${FREQ:-2462}          # canal 11
DIR=$(cd "$(dirname "$0")" && pwd)

[ "$(id -u)" -eq 0 ] || { echo "a lancer avec sudo"; exit 1; }
ip link show "$IFACE" >/dev/null 2>&1 || { echo "carte $IFACE introuvable"; exit 1; }
DRIVER=$(basename "$(readlink -f /sys/class/net/$IFACE/device/driver)")
echo "== $IFACE ($DRIVER) -> ad hoc $SSID @ $FREQ MHz, $ADDR"

# 1. Realtek rtl8723be : recharger le pilote SANS economie d'energie
if [ "$DRIVER" = "rtl8723be" ]; then
  echo "-- rechargement rtl8723be ips=0 fwlps=0 swlps=0"
  modprobe -r rtl8723be; sleep 2
  modprobe rtl8723be ips=0 fwlps=0 swlps=0; sleep 4
fi

# 2. NetworkManager lache la carte (APRES le rechargement du pilote)
nmcli device set "$IFACE" managed no; sleep 2

# 3. mode ad hoc
ip link set "$IFACE" down
iw dev "$IFACE" set type ibss
ip link set "$IFACE" up; sleep 3
iw dev "$IFACE" ibss join "$SSID" "$FREQ" HT20; sleep 3
ip addr flush dev "$IFACE"
ip addr add "$ADDR" dev "$IFACE"

# 4. verification
TYPE=$(iw dev "$IFACE" info | awk '/type/{print $2}')
echo "-- type : $TYPE"
ip -br addr show "$IFACE"
iw dev "$IFACE" link | head -n 3
[ "$TYPE" = "IBSS" ] || echo "!! la carte n'est pas en IBSS"

# 5. garde-fou : retour automatique programme
if [ "$GUARD" -gt 0 ]; then
  systemctl stop adhoc-guard.timer adhoc-guard.service 2>/dev/null
  systemctl reset-failed adhoc-guard.timer adhoc-guard.service 2>/dev/null
  systemd-run --unit=adhoc-guard --on-active="${GUARD}s" \
    "$DIR/adhoc_off.sh" "$IFACE" "$RETURN_CONN" >/dev/null
  echo "-- retour automatique dans ${GUARD} s. Pour rester en ad hoc : sudo $DIR/adhoc_keep.sh"
fi
