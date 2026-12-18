#!/bin/bash
# ROBOT: stop the mission and cancel the Reeman goal (also zeroes cmd_vel). Safe to run any time.
source "$(dirname "$0")/env.sh"
export ROS_DOMAIN_ID=$ROBOT_DOMAIN
ros2 topic pub --once /mission/stop std_msgs/msg/Empty "{}" > /dev/null && echo "stop sent"
ros2 topic pub --once /cancel std_msgs/msg/Empty "{}" > /dev/null && echo "cancel sent"
