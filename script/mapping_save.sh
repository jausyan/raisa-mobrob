#!/bin/bash
# ROBOT: save the scanned map and return to NAVIGATION mode (POST /cmd/save_map, then set_mode 2). Only with --yes.
source "$(dirname "$0")/env.sh"
export ROS_DOMAIN_ID=$ROBOT_DOMAIN
[ "$1" = "--yes" ] || { echo "Saves the current scan as a new map and switches the base to navigation mode. Run with --yes."; exit 0; }
alive reeman_bridge || { echo "reeman_bridge is not running"; exit 1; }
ros2 service call /mapping/save std_srvs/srv/Trigger
sleep 3; echo "mode now: $(curl -s -m 3 $REEMAN_URL/reeman/get_mode)"; echo "map: $(curl -s -m 3 $REEMAN_URL/reeman/current_map)"
echo "Now add waypoints in the Reeman web UI ($REEMAN_URL) on the new map."
