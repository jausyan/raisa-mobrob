#!/bin/bash
# ROBOT: start gesture detection (raisa_vision/gesture_node -> /vision/gesture + optional GStreamer RTP/JPEG)
#        and gesture mission (raisa_control/gesture_mission).
#   script/gesture_start.sh                         starts gesture_node (auto GStreamer to SSH client) + gesture_mission
#   script/gesture_start.sh --vision-only           only starts gesture_node (safe echo + video preview without moving)
#   script/gesture_start.sh --gst-host IP --gst-port 5600 | --no-gst
#   script/gesture_start.sh --autostart --yes       arms gesture_mission immediately (robot WILL move on open_palm)
#   script/gesture_start.sh --stop | --status
source "$(dirname "$0")/env.sh"
export ROS_DOMAIN_ID=$ROBOT_DOMAIN
CFG="$WS/install/raisa_control/share/raisa_control/config/gesture.yaml"
VISION_ONLY=0; AUTO=false; YES=0
GST_HOST="${SSH_CLIENT%% *}"; GST_PORT=5600; NO_GST=0
while [ $# -gt 0 ]; do case $1 in
  --vision-only) VISION_ONLY=1; shift;;
  --autostart) AUTO=true; shift;;
  --yes) YES=1; shift;;
  --params) CFG=$2; shift 2;;
  --gst-host) GST_HOST=$2; shift 2;;
  --gst-port) GST_PORT=$2; shift 2;;
  --no-gst) NO_GST=1; shift;;
  --stop)
    alive gesture_mission && kill "$(cat "$RUN/gesture_mission.pid")" && echo "gesture_mission stopped"
    alive gesture_node && kill "$(cat "$RUN/gesture_node.pid")" && echo "gesture_node stopped"
    rm -f "$RUN/gesture_mission.pid" "$RUN/gesture_node.pid"
    exit 0;;
  --status)
    alive gesture_node && echo "gesture_node: running (pid $(cat "$RUN/gesture_node.pid"))" || echo "gesture_node: stopped"
    alive gesture_mission && echo "gesture_mission: running (pid $(cat "$RUN/gesture_mission.pid"))" || echo "gesture_mission: stopped"
    exit 0;;
  *) echo "unknown option $1"; exit 1;; esac; done

[ $NO_GST = 1 ] && GST_HOST=""

if [ $AUTO = true ] && [ $YES != 1 ]; then
cat <<MSG
Autostart mode: the REAL robot will turn and drive toward a person showing 'open_palm'.
 * Someone must stand at the e-stop, and raisa-agent must not be driving the base.
 * Stop at any time:  script/mission_stop.sh   (or script/gesture_start.sh --stop)
Run again with --autostart --yes to proceed.
MSG
exit 0; fi

if [ -n "$GST_HOST" ] && alive gst && grep -q "-> $GST_HOST:$GST_PORT" "$RUN/gst.info" 2>/dev/null; then
  "$(dirname "$0")/start_gst.sh" --stop
fi

GNODE=$(ros2 pkg prefix raisa_vision 2>/dev/null)/lib/raisa_vision/gesture_node
[ -x "$GNODE" ] || { echo "raisa_vision not built: script/build.sh"; exit 1; }
if ! alive gesture_node; then
  setsid nohup "$GNODE" --ros-args -p gst_host:="$GST_HOST" -p gst_port:=$GST_PORT > "$RUN/gesture_node.log" 2>&1 < /dev/null & echo $! > "$RUN/gesture_node.pid"
  sleep 2
  if alive gesture_node; then
    echo "gesture_node started (pid $(cat "$RUN/gesture_node.pid"))"
    if [ -n "$GST_HOST" ]; then
      echo "GStreamer RTP/JPEG -> udp://$GST_HOST:$GST_PORT (view on host: script/gst_host.sh --port $GST_PORT)"
    else
      echo "GStreamer disabled (pass --gst-host <PC_IP> to stream video)"
    fi
  else
    echo "gesture_node FAILED:"; tail -5 "$RUN/gesture_node.log"; rm -f "$RUN/gesture_node.pid"; exit 1
  fi
else
  echo "gesture_node already running (pid $(cat "$RUN/gesture_node.pid"))"
fi

[ $VISION_ONLY = 1 ] && exit 0

alive reeman_bridge || { echo "reeman_bridge is not running: script/zenoh_start.sh first"; exit 1; }
GMIS=$(ros2 pkg prefix raisa_control 2>/dev/null)/lib/raisa_control/gesture_mission
[ -x "$GMIS" ] || { echo "raisa_control not built: script/build.sh"; exit 1; }
if ! alive gesture_mission; then
  setsid nohup "$GMIS" --ros-args --params-file "$CFG" -p mission.autostart:=$AUTO > "$RUN/gesture_mission.log" 2>&1 < /dev/null & echo $! > "$RUN/gesture_mission.pid"
  sleep 2
  alive gesture_mission && echo "gesture_mission started (pid $(cat "$RUN/gesture_mission.pid"), autostart=$AUTO)" || { echo "gesture_mission FAILED:"; tail -5 "$RUN/gesture_mission.log"; rm -f "$RUN/gesture_mission.pid"; exit 1; }
else
  echo "gesture_mission already running (pid $(cat "$RUN/gesture_mission.pid"))"
fi

