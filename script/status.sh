#!/bin/bash
# ROBOT or PC: processes + base state (read-only).
source "$(dirname "$0")/env.sh"
for n in reeman_bridge rviz_waypoints zenoh; do alive $n && echo "[up]   $n (pid $(cat $RUN/$n.pid))" || echo "[down] $n"; done
j() { curl -s -m 3 "$REEMAN_URL/$1"; }
echo "base:    $(j reeman/current_version)"
echo "mode:    $(j reeman/get_mode)   (1 = mapping, 2 = navigation)"
echo "map:     $(j reeman/current_map)"
echo "pose:    $(j reeman/pose)"
B=$(j reeman/base_encode); echo "battery: $B"
echo "$B" | grep -q '"emergencyButton":0' && echo "!! E-STOP IS PRESSED (emergencyButton 0 = pressed)"
systemctl is-active --quiet raisa-agent 2>/dev/null && echo "note:    raisa-agent is ACTIVE (it also commands the base)"
