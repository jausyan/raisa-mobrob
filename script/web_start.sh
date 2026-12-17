#!/bin/bash
# ROBOT: the web panel for the guide / delivery missions = raisa_web (page + waypoints) + mission_server (runs the missions with moveTo).
#   web_start.sh                start both. The robot only moves when the operator presses "Start" in the panel (and the bridge's safety gate agrees)
#   web_start.sh --kiosk        also open our own kiosk window (own Chrome profile) on the robot screen while a mission runs
#   web_start.sh --pin 1234     admin actions need this PIN (header X-Pin); without --pin they work from localhost only
#   web_start.sh --bind 0.0.0.0 listen on the network (use together with --pin)
#   web_start.sh --stop | --status
# Panel: http://127.0.0.1:8300/   (from your PC: ssh -L 8300:127.0.0.1:8300 raisa@<robot>  then open http://127.0.0.1:8300/)
# Visitor page (what the kiosk window shows): http://127.0.0.1:8300/kiosk
source "$(dirname "$0")/env.sh"
export ROS_DOMAIN_ID=$ROBOT_DOMAIN
MCFG="$WS/src/raisa_control/config/config.yaml"          # nav.* and interactive.* of the missions
KIOSK=false; PIN=""; BIND=127.0.0.1; EXTRA=()
while [ $# -gt 0 ]; do case $1 in
  --kiosk) KIOSK=true; shift;; --pin) PIN=$2; shift 2;; --bind) BIND=$2; shift 2;;
  --stop) for n in raisa_web mission_server; do alive $n && kill "$(cat $RUN/$n.pid)" && echo "$n stopped"; rm -f "$RUN/$n.pid"; done; exit 0;;
  --status) for n in raisa_web mission_server; do alive $n && echo "$n running (pid $(cat $RUN/$n.pid))" || echo "$n not running"; done
            curl -s -m 2 http://127.0.0.1:8300/api/state | python3 -c 'import json,sys; s=json.load(sys.stdin); print("stage", s["ui"].get("stage"), "| mission_server", s["mission_server"], "| waypoints", len(s["waypoints"]))' 2>/dev/null; exit 0;;
  *) EXTRA+=("$1"); shift;; esac; done
[ "$BIND" != 127.0.0.1 ] && [ -z "$PIN" ] && { echo "refusing --bind $BIND without --pin: anyone on the network could send the robot around"; exit 1; }
alive reeman_bridge || echo "note: reeman_bridge is not running (script/zenoh_start.sh); the panel starts, missions are refused until it is"
for n in raisa_web mission_server; do alive $n && { echo "$n already running (pid $(cat $RUN/$n.pid)); --stop first"; exit 0; }; done
PF=(); [ -f "$MCFG" ] && PF=(--params-file "$MCFG")
setsid nohup "$(ros2 pkg prefix raisa_control)/lib/raisa_control/mission_server" --ros-args "${PF[@]}" > "$RUN/mission_server.log" 2>&1 < /dev/null & echo $! > "$RUN/mission_server.pid"
[ -n "$PIN" ] && export RAISA_WEB_PIN="$PIN"
setsid nohup "$(ros2 pkg prefix raisa_web)/lib/raisa_web/raisa_web" --ros-args --params-file "$(ros2 pkg prefix raisa_web)/share/raisa_web/config/web.yaml" \
  -p kiosk_enabled:=$KIOSK -p bind:=$BIND "${EXTRA[@]}" > "$RUN/raisa_web.log" 2>&1 < /dev/null & echo $! > "$RUN/raisa_web.pid"
sleep 3
for n in raisa_web mission_server; do alive $n && echo "$n started (pid $(cat $RUN/$n.pid))" || { echo "$n FAILED:"; tail -5 "$RUN/$n.log"; rm -f "$RUN/$n.pid"; }; done
echo "panel: http://127.0.0.1:8300/   kiosk window: $KIOSK"
