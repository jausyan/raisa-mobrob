#!/bin/bash
# ROBOT: headless checkerboard camera calibration -> saves ~/.ros/raisa_c922_calib.yaml
#   ./calibrate_camera.sh [--cols 9] [--rows 6] [--square-m 0.025] [--samples 15]
source "$(dirname "$0")/env.sh"
exec "$WS/install/raisa_vision/lib/raisa_vision/calibrate_camera" "$@"
