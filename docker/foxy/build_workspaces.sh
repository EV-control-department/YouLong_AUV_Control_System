#!/usr/bin/env bash
# Inside-container colcon build script for BOTH workspace_auv and workspace_sim
# Uses separate *_foxy directories so host Jazzy build/install/log stay untouched.
set -eo pipefail

source /opt/ros/foxy/setup.bash

echo "[1/2] Building /ws/workspace_auv (ROS 2 Foxy)..."
cd /ws/workspace_auv
colcon --log-base log_foxy build \
    --build-base build_foxy \
    --install-base install_foxy \
    --symlink-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release

source /ws/workspace_auv/install_foxy/setup.bash

echo "[2/2] Building /ws/workspace_sim (ROS 2 Foxy + Stonefish 1.6.0)..."
cd /ws/workspace_sim
colcon --log-base log_foxy build \
    --build-base build_foxy \
    --install-base install_foxy \
    --symlink-install \
    --cmake-args -DCMAKE_BUILD_TYPE=Release

echo "=== Both workspace_auv and workspace_sim built cleanly under ROS 2 Foxy! ==="
echo "Verify packages:"
source /ws/workspace_sim/install_foxy/setup.bash
ros2 pkg list | grep -E '^(uv_|zit6_|stonefish_)' | sort
