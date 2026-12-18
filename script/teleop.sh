#!/bin/bash
# ROBOT: keyboard drive for mapping. /cmd_vel -> bridge -> POST /cmd/speed (bridge clamps to 0.4 m/s, 0.6 rad/s).
# NOT yet verified on this firmware; keep the e-stop in reach.
source "$(dirname "$0")/env.sh"; export ROS_DOMAIN_ID=$ROBOT_DOMAIN
alive reeman_bridge || { echo "reeman_bridge is not running"; exit 1; }
exec ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.15 -p turn:=0.3
