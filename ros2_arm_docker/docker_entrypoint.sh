#!/bin/bash
set -e

# Use the runtime ROS_DOMAIN_ID when provided; otherwise keep the project default.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"

# Source ROS2 setup
source /opt/ros/humble/setup.bash

# If a workspace exists, source it
if [ -f /ros2_ws/install/setup.bash ]; then
    source /ros2_ws/install/setup.bash
fi

# Execute the command passed to the container
exec "$@"
