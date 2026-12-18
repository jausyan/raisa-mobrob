#!/bin/bash
# Build the workspace.   script/build.sh
source "$(dirname "$0")/env.sh"; cd "$WS" && colcon build --packages-select reeman_bridge raisa_control vision_face vision_hand vision_person raisa_web "$@"
