#!/bin/bash
# ROBOT/PC: the hand classifier node (vision_hand: MediaPipe + hand_model.npz). It never drives anything.
#   hand_start.sh [-p name:=value ...]     start        hand_start.sh --stop | --status
# It only gets frames while vision_face is in HAND mode (order RAISA-GO:VISION-HAND on /vision/order), so start vision_face too.
# Model: $HAND_MODEL (default models/hand_model.npz, numpy export, no scikit-learn needed; a .pkl works where scikit-learn is installed).
# HAND_PYTHONPATH: extra python packages path, e.g. the handpose venv on the PC (the robot's system python3 has MediaPipe already).
source "$(dirname "$0")/env.sh"
export ROS_DOMAIN_ID=$ROBOT_DOMAIN
case "$1" in
  --stop)   alive hand_node && kill "$(cat $RUN/hand_node.pid)" && echo "hand_node stopped"; rm -f "$RUN/hand_node.pid"; exit 0;;
  --status) alive hand_node && { echo "running (pid $(cat $RUN/hand_node.pid))"; grep -E "frames/s" "$RUN/hand_node.log" | tail -1 | cut -c1-170; } || echo "not running"; exit 0;;
esac
MODEL=${HAND_MODEL:-$WS/models/hand_model.npz}
[ -f "$MODEL" ] || { echo "model not found: $MODEL (script/export_hand_model.py on the PC, copy models/hand_model.npz)"; exit 1; }
CFG="$WS/install/vision_hand/share/vision_hand/config/hand.yaml"
[ -f "$CFG" ] || { echo "vision_hand not built: script/build.sh"; exit 1; }
alive hand_node && { echo "already running (pid $(cat $RUN/hand_node.pid)); --stop first"; exit 0; }
BIN=$(ros2 pkg prefix vision_hand)/lib/vision_hand/hand_node
PYTHONPATH="${HAND_PYTHONPATH:+$HAND_PYTHONPATH:}$PYTHONPATH" PYTHONWARNINGS=ignore GLOG_minloglevel=2 \
  setsid nohup "$BIN" --ros-args --params-file "$CFG" -p model_path:="$MODEL" "$@" > "$RUN/hand_node.log" 2>&1 < /dev/null & echo $! > "$RUN/hand_node.pid"
for i in $(seq 1 20); do sleep 1; grep -q "hand_node: model" "$RUN/hand_node.log" && break; alive hand_node || break; done
alive hand_node && grep -q "hand_node: model" "$RUN/hand_node.log" \
  && echo "hand_node started (pid $(cat $RUN/hand_node.pid)), model $MODEL" \
  || { echo "FAILED:"; grep -vE "warn|Warn|WARNING|^I0000|^W0000" "$RUN/hand_node.log" | tail -8; rm -f "$RUN/hand_node.pid"; exit 1; }
