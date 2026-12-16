#!/bin/bash
# ROBOT: start the vision_face node (Haar face tracking + solvePnP pose, config: vision_face/config/vision_config.yaml).
#   vision_face_start.sh                      pose only: publishes vision_face/pose, never moves the robot (safe default of this script)
#   vision_face_start.sh --autonomous --yes   also DRIVES the robot (cmd_vel through reeman_bridge) to keep face_dist from the face
#   vision_face_start.sh --stop | --status | --pause | --resume
# The config file itself defaults to autonomous: true; this script only starts autonomous mode when you say so.
source "$(dirname "$0")/env.sh"
export ROS_DOMAIN_ID=$ROBOT_DOMAIN
CFG="$WS/install/vision_face/share/vision_face/config/vision_config.yaml"
AUTO=false; YES=0; EXTRA=()
while [ $# -gt 0 ]; do case $1 in
  --autonomous) AUTO=true; shift;; --yes) YES=1; shift;;
  --params) CFG=$2; shift 2;;
  --stop) alive vision_face && kill "$(cat $RUN/vision_face.pid)" && echo "vision_face stopped"; rm -f "$RUN/vision_face.pid"; exit 0;;
  --status) alive vision_face && { echo "running (pid $(cat $RUN/vision_face.pid))"; tail -3 "$RUN/vision_face.log" | cut -c1-150; } || echo "not running"; exit 0;;
  --pause)  ros2 topic pub --once /vision_face/pause std_msgs/msg/Bool "{data: true}"  >/dev/null && echo "paused (velocity zeroed)"; exit 0;;
  --resume) ros2 topic pub --once /vision_face/pause std_msgs/msg/Bool "{data: false}" >/dev/null && echo "resumed"; exit 0;;
  *) EXTRA+=("$1"); shift;; esac; done
[ -f "$CFG" ] || { echo "vision_face not built: script/build.sh"; exit 1; }
if [ $AUTO = true ] && [ $YES != 1 ]; then
cat <<MSG
Autonomous mode: the REAL robot will turn towards a face and drive up to it (keeps face_dist from the config, forward only,
max 0.2 m/s, lidar guard on). Needs reeman_bridge running (script/zenoh_start.sh) and someone at the e-stop.
 * the cmd_vel path of the bridge (/cmd/speed) has not been verified on this base yet
 * stop at once:  script/vision_face_start.sh --pause   (or --stop)
Run again with --autonomous --yes to proceed.
MSG
exit 0; fi
if [ $AUTO = true ]; then alive reeman_bridge || { echo "reeman_bridge is not running: script/zenoh_start.sh first"; exit 1; }; fi
alive vision_face && { echo "already running (pid $(cat $RUN/vision_face.pid)); --stop first"; exit 0; }
BIN=$(ros2 pkg prefix vision_face)/lib/vision_face/vision_face
setsid nohup "$BIN" --ros-args --params-file "$CFG" -p autonomous:=$AUTO "${EXTRA[@]}" > "$RUN/vision_face.log" 2>&1 < /dev/null & echo $! > "$RUN/vision_face.pid"
sleep 4
alive vision_face && { echo "vision_face started (pid $(cat $RUN/vision_face.pid)), autonomous=$AUTO"; grep -E "vision_face:|state|face:" "$RUN/vision_face.log" | head -3 | sed 's/^\[[A-Z]*\] \[[0-9.]*\] //' | cut -c1-160; } \
  || { echo "FAILED:"; tail -8 "$RUN/vision_face.log"; rm -f "$RUN/vision_face.pid"; exit 1; }
