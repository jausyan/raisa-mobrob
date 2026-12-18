#!/bin/bash
# ROBOT: start the local speech player (subscribes /mission/say -> /opt/raisa/audio/*.wav via paplay).
#   speech_start.sh [--dry-run] | --stop | --status | --test
source "$(dirname "$0")/env.sh"
export ROS_DOMAIN_ID=$ROBOT_DOMAIN
export XDG_RUNTIME_DIR="/run/user/$(id -u)"
DRY=false; EXTRA=()
while [ $# -gt 0 ]; do case $1 in
  --dry-run) DRY=true; shift;;
  --stop) alive speech && kill "$(cat $RUN/speech.pid)" && echo "speech_node stopped"; rm -f "$RUN/speech.pid"; exit 0;;
  --status) alive speech && { echo "running (pid $(cat $RUN/speech.pid))"; tail -3 "$RUN/speech.log"; } || echo "not running"; exit 0;;
  --test) ros2 topic pub --once /mission/say std_msgs/msg/String "{data: 'Halo, saya Raisa.'}" >/dev/null && echo "test /mission/say sent"; exit 0;;
  *) EXTRA+=("$1"); shift;;
esac; done
[ -x "$WS/install/raisa_vision/lib/raisa_vision/speech_node" ] || { echo "raisa_vision not built: colcon build --packages-select raisa_vision"; exit 1; }
alive speech && { echo "speech_node already running (pid $(cat $RUN/speech.pid))"; exit 0; }
BIN="$WS/install/raisa_vision/lib/raisa_vision/speech_node"
setsid nohup "$BIN" --ros-args -p dry_run:=$DRY "${EXTRA[@]}" > "$RUN/speech.log" 2>&1 < /dev/null & echo $! > "$RUN/speech.pid"
sleep 1
alive speech && { echo "speech_node started (pid $(cat $RUN/speech.pid)), dry_run=$DRY"; tail -3 "$RUN/speech.log"; } \
  || { echo "FAILED:"; tail -5 "$RUN/speech.log"; rm -f "$RUN/speech.pid"; exit 1; }
