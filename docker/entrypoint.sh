#!/bin/bash
set -e

# ROS itself (ROS_DISTRO is set by the base image)
source "/opt/ros/${ROS_DISTRO}/setup.bash"

# Your workspace, if it has been built
if [ -f /ros2_ws/install/setup.bash ]; then
    source /ros2_ws/install/setup.bash
fi

exec "$@"