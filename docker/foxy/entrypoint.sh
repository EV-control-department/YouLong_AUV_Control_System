#!/usr/bin/env bash
set -e

source /opt/ros/foxy/setup.bash

if [ -f /ws/workspace_auv/install_foxy/setup.bash ]; then
    source /ws/workspace_auv/install_foxy/setup.bash
fi
if [ -f /ws/workspace_sim/install_foxy/setup.bash ]; then
    source /ws/workspace_sim/install_foxy/setup.bash
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

# Keep colcon/ROS python output unbuffered for live debugging
export PYTHONUNBUFFERED=1

exec "$@"
