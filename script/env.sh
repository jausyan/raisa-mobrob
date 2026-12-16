# Common environment for all scripts. Source it:  source "$(dirname "$0")/env.sh"
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export PATH=/usr/bin:$PATH                       # system python first (a venv, e.g. PlatformIO, breaks colcon/ROS)
source /opt/ros/humble/setup.bash
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash"
export REEMAN_URL=${REEMAN_URL:-http://192.168.77.166}   # Reeman base (see /etc/raisa/robot.yaml)
export ROBOT_DOMAIN=${ROBOT_DOMAIN:-42}                   # ROS domain of the robot side
export ZENOH_DIR=${ZENOH_DIR:-$HOME/zenoh-reeman}         # zenoh-bridge-ros2dds v1.9.0 lives here
export RUN="$WS/run"; mkdir -p "$RUN"
alive() { [ -f "$RUN/$1.pid" ] && kill -0 "$(cat "$RUN/$1.pid")" 2>/dev/null; }
