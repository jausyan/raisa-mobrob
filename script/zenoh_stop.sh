#!/bin/bash
# ROBOT: stop what zenoh_start.sh started (by PID file).
source "$(dirname "$0")/env.sh"
for n in vision_face control rviz_waypoints reeman_bridge zenoh; do
  if alive $n; then kill "$(cat "$RUN/$n.pid")" && echo "stopped $n"; fi; rm -f "$RUN/$n.pid"
done
