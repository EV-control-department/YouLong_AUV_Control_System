#!/usr/bin/env bash
# Agent only: run sim_bringup and run_dashboard.sh in the same ROS domain first.
# Credentials must already be present in the environment; never print the key.
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$REPO"
source /opt/ros/jazzy/setup.bash
source workspace_sim/install/setup.bash
# Reassert this repository after the simulator's recorded external underlays.
source workspace_auv/install/local_setup.bash
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
test -n "${AGENT_LLM_API_KEY:-}" || { echo 'AGENT_LLM_API_KEY missing' >&2; exit 2; }
MISSION_FILE="${MISSION_FILE:-$REPO/workspace_auv/src/uv_agent/config/missions/sauvc_2026_finals.txt}"
MISSION_PROFILE="${MISSION_PROFILE:-$REPO/workspace_auv/src/uv_agent/config/sauvc_finals_profile.yaml}"
MISSION="$(cat "$MISSION_FILE")"
exec ros2 launch uv_agent agent_launch.py backend:=online online_timeout_s:=60.0 \
 mission:="$MISSION" auto_start:=true actuation_enabled:=true image_source:=ros \
 mission_profile:="$MISSION_PROFILE" \
 safety_config:="${SAFETY_CONFIG:-$REPO/workspace_auv/src/uv_agent/config/safety_limits_sauvc_finals.yaml}" \
 store_images:=true max_steps:="${MAX_STEPS:-80}" mission_timeout_s:="${MISSION_TIMEOUT_S:-900.0}"
