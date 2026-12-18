#!/usr/bin/env bash
# Opt-in acceleration trial; start_flare_sequence.sh preserves the baseline.
set -e
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export MISSION_PROFILE="$REPO/workspace_auv/src/uv_agent/config/blue_drum_flare_sequence_fast_profile.yaml"
export SAFETY_CONFIG="$REPO/workspace_auv/src/uv_agent/config/safety_limits_full_sequence_fast.yaml"
export MISSION_FILE="$REPO/workspace_auv/src/uv_agent/config/missions/blue_drum_flare_sequence_en.txt"
export MISSION_TIMEOUT_S="${MISSION_TIMEOUT_S:-1800}"
exec "$REPO/start.sh" "$@"
