#!/bin/bash
set -e
here=$(cd "$(dirname "$0")" && pwd)
cd "$here/../.."
source /opt/ros/jazzy/setup.bash
source workspace_auv/install/local_setup.bash
source workspace_sim/install/local_setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=147
export __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
data=$PWD/workspace_sim/src/stonefish_ros2/Data
runtime=$(mktemp -d)
trap 'rm -f "$runtime"/*; rmdir "$runtime"' EXIT
for f in "$here"/Data/* "$data"/*; do
  [[ -L "$runtime/${f##*/}" ]] || ln -s "$f" "$runtime/"
done
workspace_sim/install/stonefish_ros2/lib/stonefish_ros2/stonefish_simulator "$runtime" "$runtime/sauvc_2027_${1:-finals}.scn" 240 1280 720 high
