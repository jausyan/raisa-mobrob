#!/bin/bash
# On YOUR PC: SSH tunnel -> zenoh bridge (domain 43) -> RViz. Ctrl-C / closing RViz tears everything down.
# Needs ~/zenoh-reeman/zenoh-bridge-ros2dds (v1.9.0) and the robot side running (zenoh/robot_up.sh on the NUC).
ROBOT=${ROBOT:-raisa@192.168.200.52}
export PATH=/usr/bin:$PATH
HERE="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/humble/setup.bash; source "$HERE/../install/setup.bash"
export ROS_DOMAIN_ID=43
ssh -f -N -o ExitOnForwardFailure=yes -o ServerAliveInterval=15 -L 7448:127.0.0.1:7447 "$ROBOT" || exit 1   # asks for the SSH password once
TUN=$(pgrep -f "[L] 7448:127.0.0.1:7447 $ROBOT" | head -1)
cd ~/zenoh-reeman && cp "$HERE/../zenoh/local.json5" .
./zenoh-bridge-ros2dds -c local.json5 > /tmp/zenoh_local.log 2>&1 & ZB=$!
trap 'kill $ZB $TUN 2>/dev/null' EXIT; sleep 3
rviz2 -d "$HERE/../install/reeman_bridge/share/reeman_bridge/rviz/reeman.rviz"
