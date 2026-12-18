#!/bin/bash
# ROBOT: put the Reeman base into MAPPING mode (POST /cmd/set_mode {"mode":1}). Needs zenoh_start.sh running.
# This changes the state of the base, so it only runs with --yes.
source "$(dirname "$0")/env.sh"
export ROS_DOMAIN_ID=$ROBOT_DOMAIN
if [ "$1" != "--yes" ]; then
cat <<MSG
This will switch the Reeman base at $REEMAN_URL into MAPPING mode (a new map will be scanned).
 * Make sure nobody else is using the base, the e-stop is handled, and raisa-agent is not driving.
 * Then drive/push the robot SLOWLY around (script/teleop.sh) and watch /reeman/map in RViz.
 * Finish with script/mapping_save.sh --yes  (saves the map, switches back to navigation mode).
Run again with --yes to proceed.
MSG
exit 0; fi
alive reeman_bridge || { echo "reeman_bridge is not running: script/zenoh_start.sh first"; exit 1; }
ros2 service call /mapping/start std_srvs/srv/Trigger
sleep 2; echo "mode now: $(curl -s -m 3 $REEMAN_URL/reeman/get_mode)"
