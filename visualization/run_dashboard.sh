#!/usr/bin/env bash
# 游龙 Agent 可视化面板：source ROS/两工作区后启动 HTTP 服务。
# 用法：ROS_DOMAIN_ID=42 visualization/run_dashboard.sh [--demo]
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/jazzy/setup.bash
source "$REPO/workspace_sim/install/setup.bash"
# Reassert this repository after the simulator's recorded external underlays.
source "$REPO/workspace_auv/install/local_setup.bash"
export DISPLAY="${DISPLAY:-:1}"
SCENE="${SCENE:-$REPO/workspace_sim/src/stonefish_ros2/Data/sauvc_2026_finals.scn}"
PORT="${PORT:-8099}"
exec python3 "$REPO/visualization/agent_dashboard.py" \
  --scene "$SCENE" \
  --episodes-root "$REPO/youlong/episodes" \
  --port "$PORT" "$@"
