#!/bin/bash
# PC: local end-to-end test of the vision orders + the hand trigger (no robot, no camera, private ROS domain).
cd "$(dirname "$0")/.." || exit 1
export PATH=/usr/bin:$PATH
source /opt/ros/humble/setup.bash && source install/setup.bash
exec python3 -W ignore script/test_vision_modes.py "$@"
