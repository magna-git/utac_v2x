#!/usr/bin/env bash
# adhoc_keep.sh : annule le retour automatique (on reste en ad hoc)
[ "$(id -u)" -eq 0 ] || { echo "a lancer avec sudo"; exit 1; }
systemctl stop adhoc-guard.timer 2>/dev/null && echo "retour automatique annule : on reste en ad hoc"
systemctl list-timers --all | grep adhoc-guard || echo "(aucun minuteur actif)"
