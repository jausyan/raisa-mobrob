#!/bin/bash
# ROBOT: Camera + LiDAR fusion node (vision_person -> person_front/{detected,state,pose,markers,debug_image}).
#   person_start.sh              start in background
#   person_start.sh --stop       stop
#   person_start.sh --status     status + latest detection summary
source "$(dirname "$0")/env.sh"
export ROS_DOMAIN_ID=$ROBOT_DOMAIN
CFG="$WS/install/vision_person/share/vision_person/config/person_fusion.yaml"
case "$1" in
  --stop)
    alive person_fusion && kill "$(cat "$RUN/person_fusion.pid")" && echo "person_fusion stopped"
    rm -f "$RUN/person_fusion.pid"
    exit 0;;
  --status)
    alive person_fusion && { echo "running (pid $(cat "$RUN/person_fusion.pid"))"; tail -3 "$RUN/person_fusion.log" | cut -c1-160; } || echo "not running"
    exit 0;;
esac
[ -f "$CFG" ] || { echo "vision_person not built: script/build.sh"; exit 1; }
alive person_fusion && { echo "already running (pid $(cat "$RUN/person_fusion.pid")); --stop first"; exit 0; }
BIN=$(ros2 pkg prefix vision_person)/lib/vision_person/person_fusion_node
setsid nohup "$BIN" --ros-args --params-file "$CFG" "$@" > "$RUN/person_fusion.log" 2>&1 < /dev/null & echo $! > "$RUN/person_fusion.pid"
sleep 3
alive person_fusion && { echo "person_fusion started (pid $(cat "$RUN/person_fusion.pid"))"; tail -3 "$RUN/person_fusion.log" | cut -c1-160; } \
  || { echo "FAILED:"; tail -10 "$RUN/person_fusion.log"; rm -f "$RUN/person_fusion.pid"; exit 1; }
