#!/usr/bin/env bash
set -e
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export MISSION_PROFILE="$REPO/workspace_auv/src/uv_agent/config/blue_drum_flare_sequence_profile.yaml"
export MISSION_FILE="$REPO/workspace_auv/src/uv_agent/config/missions/blue_drum_flare_sequence_en.txt"
export MISSION_TIMEOUT_S="${MISSION_TIMEOUT_S:-3600}"
exec "$REPO/start.sh" "$@"
