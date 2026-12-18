#!/bin/bash
# ROBOT: START the mission (the robot will move along config/config.yaml). Only runs with --yes.
source "$(dirname "$0")/env.sh"
export ROS_DOMAIN_ID=$ROBOT_DOMAIN
if [ "$1" != "--yes" ]; then
cat <<MSG
This starts the mission from config/config.yaml: the REAL robot will drive to the waypoints and turn/approach faces.
 * Someone must stand at the e-stop, and the map / waypoints in raisa_control config.yaml must be the ones of the current map.
 * The base must be in navigation mode and raisa-agent must not be driving.
 * Stop at any time:  script/mission_stop.sh   (cancels the goal)
Run again with --yes to proceed.
MSG
exit 0; fi
alive control || { echo "control is not running: script/control_start.sh first"; exit 1; }
ros2 topic pub --once /mission/start std_msgs/msg/Empty "{}" > /dev/null && echo "start sent"; sleep 1
grep -E "mission|step" "$RUN/control.log" | tail -4 | sed 's/^\[[A-Z]*\] \[[0-9.]*\] //'
