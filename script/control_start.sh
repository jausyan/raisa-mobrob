#!/bin/bash
# ROBOT: start the mission node (raisa_control/control). It only LOADS the mission from config/config.yaml and listens
# to the vision topic; it does not move anything until script/mission_start.sh --yes.   Stop: control_start.sh --stop
#   control_start.sh [--params file.yaml]
source "$(dirname "$0")/env.sh"
export ROS_DOMAIN_ID=$ROBOT_DOMAIN
PARAMS="$WS/install/raisa_control/share/raisa_control/config/config.yaml"
while [ $# -gt 0 ]; do case $1 in
  --params) PARAMS=$2; shift 2;;
  --stop) alive control && kill "$(cat $RUN/control.pid)" && echo "control stopped"; rm -f "$RUN/control.pid"; exit 0;;
  *) echo "unknown option $1"; exit 1;; esac; done
[ -f "$WS/install/raisa_control/share/raisa_control/config/config.yaml" ] || { echo "raisa_control not built: script/build.sh"; exit 1; }
alive reeman_bridge || { echo "reeman_bridge is not running: script/zenoh_start.sh first"; exit 1; }
alive control && { echo "control already running (pid $(cat $RUN/control.pid))"; exit 0; }
CTL=$(ros2 pkg prefix raisa_control)/lib/raisa_control/control
setsid nohup "$CTL" --ros-args --params-file "$PARAMS" > "$RUN/control.log" 2>&1 < /dev/null & echo $! > "$RUN/control.pid"
sleep 2
alive control && { echo "control started (pid $(cat $RUN/control.pid)); mission loaded, NOT started."; grep -E "mission loaded|FATAL" "$RUN/control.log" | sed 's/^\[[A-Z]*\] \[[0-9.]*\] //'; } \
  || { echo "FAILED:"; tail -5 "$RUN/control.log"; rm -f "$RUN/control.pid"; exit 1; }
