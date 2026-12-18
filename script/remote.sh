#!/bin/bash
# PC: run a robot-side script over SSH.   script/remote.sh status | zenoh_start | zenoh_stop | start_gst | mapping_start --yes | mapping_save --yes | teleop
ROBOT=${ROBOT:-raisa@192.168.200.52}; DEST=${DEST:-raisa-mobrob}
[ -n "$1" ] || { echo "usage: $0 <status|zenoh_start|zenoh_stop|mapping_start|mapping_save|teleop> [--yes]"; exit 1; }
S=$1; shift
SSH="ssh"; [ -n "$SSHPASS" ] && SSH="sshpass -e ssh"
exec $SSH -t "$ROBOT" "~/$DEST/script/$S.sh $*"      # -t: teleop needs a terminal
