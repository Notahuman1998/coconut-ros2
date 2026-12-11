#!/bin/bash
# Run a command inside the container with ROS 2 and this workspace loaded.
# Used by the Makefile, e.g.:  docker/ros.sh ros2 launch coconut_ros2 view.launch.py
set -e
source /opt/ros/jazzy/setup.bash
if [ -f /ws/install/setup.bash ]; then source /ws/install/setup.bash; fi
cd /ws
exec "$@"
