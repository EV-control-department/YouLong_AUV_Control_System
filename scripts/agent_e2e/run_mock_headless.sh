#!/usr/bin/env bash
# Key-less MVP E2E: headless SIL + agent (mock backend) + basic_motion.
# Usage: scripts/agent_e2e/run_mock_headless.sh ["mission text"]
set -eo pipefail   # no -u: ROS setup.bash reads optional unbound vars
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$REPO/workspace_auv/install/setup.bash"
source "$REPO/workspace_sim/install/setup.bash"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-88}"
MISSION="${1:-MVP E2E mock mission}"
exec ros2 launch uv_sim_bringup sim_bringup.py \
  headless:=true scenario_desc:=canyon_vision_dvl_headless.scn \
  enable_ai:=false enable_task:=false \
  enable_llm_agent:=true llm_backend:=mock \
  llm_auto_start:=true llm_actuation_enabled:=true \
  llm_image_source:=none llm_mission:="$MISSION"
