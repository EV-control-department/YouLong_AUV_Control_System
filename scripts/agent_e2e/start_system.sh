#!/usr/bin/env bash
# One foreground owner for the simulation, dashboard and online agent.
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$REPO"
RESTART=false
STOP=false
case "${1:-}" in
  --help|-h)
    echo 'Usage: ./start.sh [--restart|--stop]'
    echo 'Starts the hard SAUVC simulation, perception, online agent and dashboard.'
    echo 'Ctrl+C stops every process from this run. --stop clears this project stack in the selected ROS domain; --restart replaces it.'
    echo 'Overrides: YOULONG_ROS_DOMAIN_ID (44), PORT (8099), DISPLAY (:1), SCENARIO, MODEL_PATH, MISSION_PROFILE, MISSION_FILE.'
    exit 0 ;;
  --restart) RESTART=true ;;
  --stop) STOP=true ;;
  '') ;;
  *) echo "Unknown argument: $1 (use --help)" >&2; exit 2 ;;
esac
# The user's .bashrc exports domain42; keep this entry isolated unless explicitly overridden.
export ROS_DOMAIN_ID="${YOULONG_ROS_DOMAIN_ID:-44}" PORT="${PORT:-8099}" DISPLAY="${DISPLAY:-:1}"
if [[ -z "${SCENARIO:-}" ]]; then
  export SCENARIO="$(python3 scripts/sauvc_dataset/prepare_runtime.py)"
fi
case "$SCENARIO" in
  /*) export SCENE="$SCENARIO" ;;
  *) export SCENE="$REPO/workspace_sim/src/stonefish_ros2/Data/$SCENARIO" ;;
esac
export MODEL_PATH="${MODEL_PATH:-$REPO/workspace_auv/src/datas/SAUVC_yolo11n_seg.pt}"
export MISSION_PROFILE="${MISSION_PROFILE:-$REPO/workspace_auv/src/uv_agent/config/blue_drum_cycle_detailed_profile.yaml}"
export MISSION_FILE="${MISSION_FILE:-$REPO/workspace_auv/src/uv_agent/config/missions/rescue_blue_drum_cycle_en.txt}"

if "$STOP"; then
  exec python3 scripts/agent_e2e/stop_processes.py --repo "$REPO" --domain "$ROS_DOMAIN_ID"
fi

if "$RESTART"; then
  test -n "${AGENT_LLM_API_KEY:-}" || { echo '缺少 AGENT_LLM_API_KEY，请从已加载系统密钥的终端启动。' >&2; exit 2; }
  for file in "$MODEL_PATH" "$SCENE" "$MISSION_PROFILE" "$MISSION_FILE"; do
    test -f "$file" || { echo "Missing: $file" >&2; exit 2; }
  done
  python3 scripts/agent_e2e/stop_processes.py --repo "$REPO" --domain "$ROS_DOMAIN_ID"
fi

if python3 - "$PORT" <<'PY'
import socket, sys
try:
    with socket.create_connection(('127.0.0.1', int(sys.argv[1])), timeout=.5):
        pass
except OSError:
    sys.exit(1)
PY
then
  echo "面板端口已在运行：http://127.0.0.1:$PORT/"
  echo '重新运行本项目的仿真任务：./start.sh --restart'
  exit 0
fi
test -n "${AGENT_LLM_API_KEY:-}" || { echo '缺少 AGENT_LLM_API_KEY，请从已加载系统密钥的终端启动。' >&2; exit 2; }
for file in "$MODEL_PATH" "$SCENE" "$MISSION_PROFILE" "$MISSION_FILE" /opt/ros/jazzy/setup.bash workspace_auv/install/setup.bash workspace_sim/install/setup.bash; do
  test -f "$file" || { echo "Missing: $file" >&2; exit 2; }
done
command -v setsid >/dev/null
RUN_DIR="$REPO/youlong/runs/$(date +%Y%m%d_%H%M%S)_$$"
mkdir -p "$RUN_DIR"
export ROS_LOG_DIR="$RUN_DIR/ros"
export YOULONG_RUN_ID="$(python3 -c 'import secrets; print(secrets.token_hex(16))')"
printf '%s\n' "$YOULONG_RUN_ID" >"$RUN_DIR/run_token.txt"
printf '%s\n' "$ROS_DOMAIN_ID" >"$RUN_DIR/ros_domain.txt"
export SAFETY_CONFIG="${SAFETY_CONFIG:-$REPO/workspace_auv/src/uv_agent/config/safety_limits_blue_drum_cycle_detailed.yaml}"
export MAX_STEPS="${MAX_STEPS:-400}" MISSION_TIMEOUT_S="${MISSION_TIMEOUT_S:-2400}"
PIDS=()
cleanup() {
  trap - EXIT
  trap '' INT TERM
  echo '正在关闭本次仿真、控制、感知、agent 和面板……'
  if python3 scripts/agent_e2e/stop_processes.py --token "$YOULONG_RUN_ID"; then
    for pid in "${PIDS[@]}"; do wait "$pid" 2>/dev/null || true; done
  else
    echo "清理未完成，请运行 ./start.sh --stop；日志：$RUN_DIR" >&2
  fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
setsid bash scripts/agent_e2e/run_sauvc_sim.sh >"$RUN_DIR/sim.log" 2>&1 &
PIDS+=("$!")
setsid bash visualization/run_dashboard.sh >"$RUN_DIR/dashboard.log" 2>&1 &
PIDS+=("$!")
echo "面板：http://127.0.0.1:$PORT/"
echo "日志：$RUN_DIR"
echo "ROS domain: $ROS_DOMAIN_ID；等待仿真就绪……"
READY=false
for _ in {1..90}; do
  for pid in "${PIDS[@]}"; do
    kill -0 "$pid" 2>/dev/null || { echo "启动失败，请查看 $RUN_DIR 中的日志。" >&2; exit 1; }
  done
  if grep -Fq 'Ready for running' "$RUN_DIR/sim.log"; then READY=true; break; fi
  sleep 1
done
"$READY" || { echo "仿真启动超时：$RUN_DIR/sim.log" >&2; exit 1; }
setsid bash scripts/agent_e2e/run_guarded_sauvc.sh >"$RUN_DIR/agent.log" 2>&1 &
PIDS+=("$!")
printf '%s\n' "${PIDS[@]}" >"$RUN_DIR/launch_pids.txt"
echo '仿真、感知、在线 agent 和面板已启动。Ctrl+C 关闭本次启动的整套系统。'
wait -n "${PIDS[@]}"
