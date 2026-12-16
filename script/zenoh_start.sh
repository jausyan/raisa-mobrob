#!/bin/bash
# ROBOT: start reeman_bridge (HTTP -> ROS topics) + rviz_waypoints + zenoh bridge, all in the background.
# Nothing here moves the robot; it only polls the base. Stop with script/zenoh_stop.sh.
source "$(dirname "$0")/env.sh"
[ -x "$ZENOH_DIR/zenoh-bridge-ros2dds" ] || { echo "zenoh bridge not found in $ZENOH_DIR"; exit 1; }
[ -f "$WS/install/setup.bash" ] || { echo "workspace not built: run script/build.sh"; exit 1; }
V=$(curl -s -m 3 "$REEMAN_URL/reeman/current_version") || true
[ -n "$V" ] && echo "base reachable: $V" || echo "WARNING: base $REEMAN_URL not reachable (bridge will keep retrying)"
PARAMS="$WS/install/reeman_bridge/share/reeman_bridge/config/params.yaml"
start() { # name, command...
  local n=$1; shift
  if alive $n; then echo "$n already running (pid $(cat $RUN/$n.pid))"; return; fi
  setsid nohup "$@" > "$RUN/$n.log" 2>&1 < /dev/null & echo $! > "$RUN/$n.pid"; echo "started $n"
}
# start the node binaries directly (not `ros2 run`): the PID file must hold the real process, or zenoh_stop.sh leaves it running
BIN=$(ros2 pkg prefix reeman_bridge)/lib/reeman_bridge
ROS_DOMAIN_ID=$ROBOT_DOMAIN start reeman_bridge "$BIN/reeman_bridge_node" --ros-args --params-file "$PARAMS" -p base_url:=$REEMAN_URL
ROS_DOMAIN_ID=$ROBOT_DOMAIN start rviz_waypoints "$BIN/rviz_waypoints_node" --ros-args --params-file "$PARAMS"
cp "$WS/zenoh/robot.json5" "$ZENOH_DIR/robot.json5"
cd "$ZENOH_DIR" && ROS_DOMAIN_ID=$ROBOT_DOMAIN start zenoh ./zenoh-bridge-ros2dds -c robot.json5
sleep 4; echo "logs: $RUN/*.log   (zenoh listens on 127.0.0.1:7447 -- reach it via SSH tunnel, see script/local_up.sh)"
