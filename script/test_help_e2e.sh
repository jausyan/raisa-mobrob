#!/bin/bash
# PC: local end-to-end test of the help mission (fake bridge, real vision_face + mission_server + raisa_web, private ROS domain)
cd "$(dirname "$0")/.." || exit 1
export PATH=/usr/bin:$PATH
source /opt/ros/humble/setup.bash && source install/setup.bash
exec python3 -W ignore script/test_help_e2e.py "$@"
