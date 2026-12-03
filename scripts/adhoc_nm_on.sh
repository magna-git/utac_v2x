#!/bin/bash
# usage: sudo adhoc_nm_on.sh [iface] [profil_nm] [guard_s] [conn_retour]
set -u
IFACE=${1:-wlp1s0}; PROFILE=${2:-utac-adhoc}; GUARD=${3:-900}; RET=${4:-NETGEAR79}
DIR=$(dirname "$(readlink -f "$0")")

if [ "$GUARD" -gt 0 ]; then
  systemctl stop adhoc-guard.timer adhoc-guard.service 2>/dev/null
  systemd-run --unit=adhoc-guard --on-active=${GUARD}s "$DIR/adhoc_off.sh" "$IFACE" "$RET"
fi

DRV=$(basename "$(readlink -f /sys/class/net/$IFACE/device/driver)")
if [ "$DRV" = rtl8723be ]; then
  modprobe -r rtl8723be; sleep 2
  modprobe rtl8723be ips=0 fwlps=0 swlps=0; sleep 5
fi

nmcli device set "$IFACE" managed yes; sleep 3
nmcli connection up "$PROFILE" ifname "$IFACE"
# empêche NetworkManager de basculer seul sur un autre Wi-Fi (non persistant)
nmcli device set "$IFACE" autoconnect no
sleep 3
echo "type=$(iw dev $IFACE info | awk '/type/{print $2}')  ip=$(ip -4 -br addr show $IFACE | awk '{print $3}')"
