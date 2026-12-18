#!/bin/bash
# PC: LIVE hand trigger test with the local webcam. Safe: vision_face runs pose-only (never drives anything), no robot involved.
#   script/hand_live.sh [seconds=60] [/dev/videoN]
# Starts vision_face in HAND mode on the webcam + the hand classifier, prints every hand reading and the trigger.
# Show your paper (Kertas) palm for 0.7 s: "HAND TRIGGER" appears and vision_face changes to FACE. Frames are only processed, never saved.
cd "$(dirname "$0")/.." || exit 1
export PATH=/usr/bin:$PATH ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-93}
source /opt/ros/humble/setup.bash && source install/setup.bash
SECS=${1:-60}; DEV=${2:-/dev/video0}
HP=$HOME/Documents/project/handpose/venv/lib/python3.10/site-packages
LOG=$(mktemp -d)
ros2 run vision_face vision_face --ros-args --params-file src/vision_face/config/vision_config.yaml -p autonomous:=false \
  -p input_mode:=device -p input_source:=$DEV -p start_mode:=HAND -p enable_stream:=false -p show_window:=false > $LOG/vf.log 2>&1 & VF=$!
PYTHONPATH=$HP:$PYTHONPATH ros2 run vision_hand hand_node --ros-args --params-file src/vision_hand/config/hand.yaml > $LOG/hand.log 2>&1 & HN=$!
trap 'kill $VF $HN 2>/dev/null; wait 2>/dev/null' EXIT
sleep 6
echo "HAND mode for ${SECS}s. Show Kertas (paper / open palm) to the camera. Logs: $LOG"
timeout $SECS bash -c 'ros2 topic echo /vision_face/hand std_msgs/msg/String --csv 2>/dev/null | sed -u "s/^/hand: /"' &
timeout $SECS ros2 topic echo /vision_face/trigger std_msgs/msg/String --csv 2>/dev/null | sed -u 's/^/*** TRIGGER: /'
wait
grep -E "HAND TRIGGER|mode " $LOG/vf.log | cut -c1-150
