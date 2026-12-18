#!/usr/bin/env bash
# Isolated third-task test: the spawn is a debug setup, not mission completion evidence.
set -e
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export MISSION_PROFILE="$REPO/workspace_auv/src/uv_agent/config/flare_sequence_trial_profile.yaml"
export MISSION_FILE="$REPO/workspace_auv/src/uv_agent/config/missions/flare_sequence_trial_en.txt"
export YOULONG_SIM_START_POSITION='13.2 2.8 .72'
export YOULONG_SIM_START_ORIENTATION='0 0 -2.0943951024'
export MISSION_TIMEOUT_S="${MISSION_TIMEOUT_S:-1200}"
exec "$REPO/start.sh" "$@"
