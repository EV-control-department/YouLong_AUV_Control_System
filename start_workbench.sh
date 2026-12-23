#!/usr/bin/env bash
# One-click launcher for YouLong AUV SAUVC 2027 Simulation + Workbench UI
#
# Launches:
#   1. ROS 2 + Stonefish simulation stack (uv_sim_bringup/sim_bringup.py)
#      with logs captured into youlong/runs/workbench_<ts>/sim_launch.log
#   2. YouLong AUV Workbench Web UI (http://127.0.0.1:8098) with:
#      - Per-node isolated logs (single / 2-pane / 4-pane split)
#      - Interactive 2D SAUVC 2027 arena map & live telemetry
#      - Automatic session recording (session.jsonl + optional rosbag2)
#      - Built-in Replay mode for any previous run / rosbag2 / legacy log
#
# Usage:
#   ./start_workbench.sh                   # Full sim + workbench UI + auto-record
#   ./start_workbench.sh --debug           # Enable /task/exec debug mode
#   ./start_workbench.sh --rosbag          # Also record rosbag2 alongside session.jsonl
#   ./start_workbench.sh --ui-only         # Only open workbench UI (attach to running ROS stack)
#   ./start_workbench.sh --replay [latest] # Open workbench directly in Replay mode (no sim)
#   ./start_workbench.sh --demo            # Offline demo mode (no ROS/Stonefish needed)
#   ./start_workbench.sh --stop            # Stop any running workbench/sim processes

set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PID_FILE="$REPO_ROOT/youlong/runs/.workbench_pids"

SCENARIO="sauvc_2027_finals.scn"
SIM_RATE="240.0"
SIM_SPEED="${STONEFISH_REALTIME_FACTOR:-1.0}"
PORT="8098"
MJPEG_PORT="${YOULONG_MJPEG_PORT:-8090}"
ROS_DOMAIN="${YOULONG_ROS_DOMAIN_ID:-${ROS_DOMAIN_ID:-44}}"
MODEL_PATH=""
DEBUG_MODE="true"
ENABLE_TASK="true"
ENABLE_AI="true"
UI_ONLY="false"
DEMO_MODE="false"
REPLAY_TARGET=""
NO_BROWSER="false"
NO_RECORD="false"
WITH_ROSBAG="false"
STOP_ONLY="false"

usage() {
  cat <<'EOF'
YouLong AUV Workbench — One-Click Launcher

Usage:
  ./start_workbench.sh [OPTIONS]

Modes:
  (default)             Launch Stonefish sim + perception + task_runner + Workbench UI
  --ui-only             Only start Workbench UI (attach to an already-running ROS 2 stack)
  --replay [RUN|latest] Open Workbench directly in Replay Mode (no sim required)
  --demo                Offline demo simulation (no ROS 2 / Stonefish required)
  --stop                Cleanly stop background processes from a previous launch

Options:
  --auto-run            Start task_runner task list immediately (debug_mode:=false)
  --debug               Wait for clicking Run in Workbench UI (default; enables /task/exec)
  --no-task             Do not start task_runner (enable_task:=false)
  --no-ai               Do not start AI perception (enable_ai:=false)
  --rosbag              Also record rosbag2 (lightweight topics) into the run folder
  --no-record           Disable automatic session.jsonl recording on startup
  --scenario FILE       Stonefish .scn filename in Data/ (default: sauvc_2027_finals.scn)
  --model PATH          YOLO weights path (default: auto-pick newest SAUVC_2027_yolo11n*.pt)
  --rate HZ             Stonefish simulation_rate (default: 240.0)
  --port PORT           Workbench HTTP port (default: 8098)
  --domain ID           ROS_DOMAIN_ID (default: 44)
  --no-browser          Do not auto-open browser via xdg-open
  -h, --help            Show this help message
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --auto-run)    DEBUG_MODE="false"; shift ;;
    --debug)       DEBUG_MODE="true"; shift ;;
    --no-task)     ENABLE_TASK="false"; shift ;;
    --no-ai)       ENABLE_AI="false"; shift ;;
    --ui-only)     UI_ONLY="true"; shift ;;
    --demo)        DEMO_MODE="true"; UI_ONLY="true"; shift ;;
    --replay)
      UI_ONLY="true"
      if [[ $# -gt 1 && ! "$2" =~ ^- ]]; then
        REPLAY_TARGET="$2"; shift 2
      else
        REPLAY_TARGET="latest"; shift
      fi
      ;;
    --rosbag)      WITH_ROSBAG="true"; shift ;;
    --no-record)   NO_RECORD="true"; shift ;;
    --no-browser)  NO_BROWSER="true"; shift ;;
    --stop)        STOP_ONLY="true"; shift ;;
    --scenario)    SCENARIO="$2"; shift 2 ;;
    --model)       MODEL_PATH="$2"; shift 2 ;;
    --rate)        SIM_RATE="$2"; shift 2 ;;
    --speed)       SIM_SPEED="$2"; shift 2 ;;
    --port)        PORT="$2"; shift 2 ;;
    --domain)      ROS_DOMAIN="$2"; shift 2 ;;
    -h|--help)     usage; exit 0 ;;
    *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
  esac
done

stop_previous() {
  if [[ -f "$PID_FILE" ]]; then
    while read -r pid; do
      [[ -n "$pid" ]] && kill -TERM -- "-$pid" 2>/dev/null || kill -TERM "$pid" 2>/dev/null || true
    done < "$PID_FILE"
    sleep 1
    while read -r pid; do
      [[ -n "$pid" ]] && kill -KILL -- "-$pid" 2>/dev/null || kill -KILL "$pid" 2>/dev/null || true
    done < "$PID_FILE"
    rm -f "$PID_FILE"
    echo "[workbench] Stopped previous workbench processes."
  else
    echo "[workbench] No active PID file found at $PID_FILE."
  fi
  # Sweep any stray workspace ROS 2 / Stonefish nodes left behind on crash/cancel
  if pgrep -f "$REPO_ROOT/workspace_(sim|auv)/install/" >/dev/null 2>&1; then
    pkill -TERM -f "$REPO_ROOT/workspace_(sim|auv)/install/" 2>/dev/null || true
    sleep 1
    pkill -KILL -f "$REPO_ROOT/workspace_(sim|auv)/install/" 2>/dev/null || true
    echo "[workbench] Swept stray workspace ROS 2 processes."
  fi
}

if [[ "$STOP_ONLY" == "true" ]]; then
  stop_previous
  exit 0
fi

# Auto-pick best available SAUVC 2027 YOLO11n model if not specified
if [[ -z "$MODEL_PATH" ]]; then
  for cand in \
    "$REPO_ROOT/workspace_auv/src/datas/SAUVC_2027_yolo11n_v2.pt" \
    "$REPO_ROOT/workspace_auv/src/datas/SAUVC_2027_yolo11n_150ep.pt" \
    "$REPO_ROOT/workspace_auv/src/datas/SAUVC_2027_yolo11n.pt"
  do
    if [[ -f "$cand" ]]; then
      MODEL_PATH="$cand"
      break
    fi
  done
fi

SCENE_PATH="$REPO_ROOT/workspace_sim/src/stonefish_ros2/Data/$SCENARIO"
if [[ ! -f "$SCENE_PATH" ]]; then
  if [[ -f "$SCENARIO" ]]; then
    SCENE_PATH="$SCENARIO"
    SCENARIO="$(basename "$SCENARIO")"
  else
    echo "[workbench] WARNING: Scenario not found at $SCENE_PATH" >&2
  fi
fi

# Source ROS 2 workspaces unless running pure offline demo/replay
if [[ "$DEMO_MODE" != "true" && -z "$REPLAY_TARGET" ]]; then
  set +u
  [[ -f /opt/ros/jazzy/setup.bash ]] && source /opt/ros/jazzy/setup.bash
  [[ -f "$REPO_ROOT/workspace_auv/install/local_setup.bash" ]] && source "$REPO_ROOT/workspace_auv/install/local_setup.bash"
  [[ -f "$REPO_ROOT/workspace_sim/install/local_setup.bash" ]] && source "$REPO_ROOT/workspace_sim/install/local_setup.bash"
  set -u
fi

export ROS_DOMAIN_ID="$ROS_DOMAIN"
export STONEFISH_REALTIME_FACTOR="$SIM_SPEED"
export YOULONG_MJPEG_PORT="$MJPEG_PORT"
export PYTHONUNBUFFERED=1

STAMP="$(date +%Y%m%d_%H%M%S)"
RUN_DIR="$REPO_ROOT/youlong/runs/workbench_$STAMP"
mkdir -p "$REPO_ROOT/youlong/runs"

SIM_PID=""
WB_PID=""
CLEANED="false"

_wait_or_kill() {
  local target="$1"
  local max_ticks="$2" # 0.1s per tick
  local is_pgid="$3"
  local i=0
  while (( i < max_ticks )); do
    if [[ "$is_pgid" == "true" ]]; then
      kill -0 -- "-$target" 2>/dev/null || return 0
    else
      kill -0 "$target" 2>/dev/null || return 0
    fi
    sleep 0.1
    ((i++))
  done
  if [[ "$is_pgid" == "true" ]]; then
    kill -KILL -- "-$target" 2>/dev/null || true
    kill -KILL "$target" 2>/dev/null || true
  else
    kill -KILL "$target" 2>/dev/null || true
  fi
}

cleanup() {
  if [[ "$CLEANED" == "true" ]]; then
    # Second Ctrl+C -> immediate SIGKILL
    [[ -n "$WB_PID" ]] && kill -KILL "$WB_PID" 2>/dev/null || true
    [[ -n "$SIM_PID" ]] && kill -KILL -- "-$SIM_PID" 2>/dev/null || true
    rm -f "$PID_FILE"
    exit 130
  fi
  CLEANED="true"
  echo ""
  echo "[workbench] Shutting down fast (press Ctrl+C again to force kill)..."
  # 1) Stop workbench first (saves session.jsonl + meta.json cleanly within ~0.2s)
  if [[ -n "$WB_PID" ]]; then
    kill -TERM "$WB_PID" 2>/dev/null || true
    _wait_or_kill "$WB_PID" 8 "false"
  fi
  # 2) Terminate simulation process group (Stonefish + all ROS 2 nodes) within <=1.5s
  if [[ -n "$SIM_PID" ]]; then
    kill -INT -- "-$SIM_PID" 2>/dev/null || true
    kill -TERM -- "-$SIM_PID" 2>/dev/null || true
    _wait_or_kill "$SIM_PID" 15 "true"
  fi
  rm -f "$PID_FILE"
  echo "[workbench] Clean exit."
}
trap cleanup INT TERM EXIT

WB_ARGS=(
  "$REPO_ROOT/visualization/workbench.py"
  "--scene" "$SCENE_PATH"
  "--port" "$PORT"
  "--mjpeg-port" "$MJPEG_PORT"
)

if [[ -n "$REPLAY_TARGET" ]]; then
  WB_ARGS+=("--replay" "$REPLAY_TARGET")
elif [[ "$DEMO_MODE" == "true" ]]; then
  WB_ARGS+=("--demo")
  if [[ "$NO_RECORD" != "true" ]]; then
    mkdir -p "$RUN_DIR"
    WB_ARGS+=("--record-dir" "$RUN_DIR")
  fi
else
  if [[ "$UI_ONLY" != "true" ]]; then
    mkdir -p "$RUN_DIR"
    SIM_LOG="$RUN_DIR/sim_launch.log"
    echo "[workbench] Starting simulation stack..."
    echo "  Scenario   : $SCENARIO (rate=${SIM_RATE} Hz)"
    echo "  YOLO Model : ${MODEL_PATH:-<default>}"
    echo "  ROS_DOMAIN : $ROS_DOMAIN_ID"
    echo "  Run Dir    : $RUN_DIR"
    echo "  Launch Log : $SIM_LOG"

    LAUNCH_ARGS=(
      "scenario_desc:=$SCENARIO"
      "simulation_rate:=$SIM_RATE"
      "enable_ai:=$ENABLE_AI"
      "enable_task:=$ENABLE_TASK"
      "debug_mode:=$DEBUG_MODE"
    )
    if [[ -n "$MODEL_PATH" ]]; then
      LAUNCH_ARGS+=("perception_model_path:=$MODEL_PATH")
    fi

    # Start sim in its own process group so Ctrl+C tears down every child node cleanly
    setsid ros2 launch uv_sim_bringup sim_bringup.py "${LAUNCH_ARGS[@]}" \
      >"$SIM_LOG" 2>&1 &
    SIM_PID=$!
    echo "$SIM_PID" > "$PID_FILE"
    WB_ARGS+=("--launch-log" "$SIM_LOG")
  fi

  if [[ "$NO_RECORD" != "true" ]]; then
    mkdir -p "$RUN_DIR"
    WB_ARGS+=("--record-dir" "$RUN_DIR")
    if [[ "$WITH_ROSBAG" == "true" ]]; then
      WB_ARGS+=("--rosbag")
    fi
  fi
fi

python3 "${WB_ARGS[@]}" &
WB_PID=$!
echo "$WB_PID" >> "$PID_FILE"

URL="http://127.0.0.1:$PORT/"
# Wait briefly for HTTP server to bind
for _ in $(seq 1 25); do
  if curl --noproxy '*' -fsS "http://127.0.0.1:$PORT/api/state" >/dev/null 2>&1; then
    break
  fi
  sleep 0.2
done

echo ""
echo "=================================================================="
echo "  YouLong AUV Workbench is READY: $URL"
echo "  Press Ctrl+C in this terminal to stop everything cleanly."
echo "=================================================================="

if [[ "$NO_BROWSER" != "true" && -n "${DISPLAY:-}" ]] && command -v xdg-open >/dev/null 2>&1; then
  xdg-open "$URL" >/dev/null 2>&1 &
fi

wait "$WB_PID"
