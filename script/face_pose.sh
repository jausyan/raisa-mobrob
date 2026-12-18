#!/bin/bash
# ROBOT: face detection + target lock -> /face_pose (Twist, domain 42) + optional GStreamer RTP/JPEG stream.
#   ./face_pose.sh [--host IP] [--port 5600] [--no-gst] [-- extra ros2 args]
source "$(dirname "$0")/env.sh"
export ROS_DOMAIN_ID=$ROBOT_DOMAIN
PORT=5600; HOST=""; NO_GST=0; EXTRA=()
while [ $# -gt 0 ]; do case $1 in
  --host) HOST=$2; shift 2;;
  --port) PORT=$2; shift 2;;
  --no-gst) NO_GST=1; shift;;
  --) shift; EXTRA+=("$@"); break;;
  *) EXTRA+=("$1"); shift;;
esac; done
if [ $NO_GST = 0 ]; then
  if [ -z "$HOST" ] && alive gst && [ -f "$RUN/gst.info" ]; then
    DEST_HP=$(sed -n 's/.*-> //p' "$RUN/gst.info")
    HOST="${DEST_HP%:*}"; PORT="${DEST_HP##*:}"
  fi
  [ -z "$HOST" ] && HOST="${SSH_CLIENT%% *}"
  if [ -n "$HOST" ] && alive gst && grep -q "-> $HOST:$PORT" "$RUN/gst.info" 2>/dev/null; then
    "$(dirname "$0")/start_gst.sh" --stop
  fi
else
  HOST=""
fi
exec "$WS/install/raisa_vision/lib/raisa_vision/face_pose_node" --ros-args -p gst_host:="$HOST" -p gst_port:="$PORT" "${EXTRA[@]}"
