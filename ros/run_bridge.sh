#!/usr/bin/env bash
# Run the RavenScope -> ROS 2 bridge with the system ROS 2 install.
# rclpy is not importable from the project's .venv, so this uses the Python
# that ROS was built for. Extra arguments go to ravenscope.ros_bridge, e.g.
#   ros/run_bridge.sh --url http://127.0.0.1:8731 --align auto
set -euo pipefail
ROS_DISTRO_DIR="${ROS_DISTRO_DIR:-/opt/ros/lyrical}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# setup.bash reads unset variables, so relax -u while sourcing it
set +u; source "$ROS_DISTRO_DIR/setup.bash"; set -u
# same middleware on both sides (system ROS here, pixi/robostack Nav2 in ~/ros_ws)
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export PYTHONPATH="$HERE${PYTHONPATH:+:$PYTHONPATH}"
exec /usr/bin/python3 -m ravenscope.ros_bridge "$@"
