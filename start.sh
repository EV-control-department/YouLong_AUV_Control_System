#!/usr/bin/env bash
set -eo pipefail
exec bash "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/scripts/agent_e2e/start_system.sh" "$@"
