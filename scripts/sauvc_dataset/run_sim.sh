#!/usr/bin/env bash
# Detailed arena + AUV + YOLO11n-seg, without starting the autonomous mission.
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$REPO"
source /opt/ros/jazzy/setup.bash
source workspace_sim/install/setup.bash
source workspace_auv/install/local_setup.bash
export DISPLAY="${DISPLAY:-:1}"
export XAUTHORITY="${XAUTHORITY:-/run/user/1000/gdm/Xauthority}"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/1000}"
export ROS_DOMAIN_ID="${YOULONG_SEG_ROS_DOMAIN_ID:-98}"
export YOULONG_MJPEG_PORT="${YOULONG_MJPEG_PORT:-8091}"
export YOULONG_GORTC_HTTP_PORT="${YOULONG_GORTC_HTTP_PORT:-1985}"
export ROS_LOG_DIR="${ROS_LOG_DIR:-$REPO/datasets/sauvc_segment_v1/runtime/ros}"
MODEL="${MODEL_PATH:-$REPO/workspace_auv/src/datas/SAUVC_yolo11n_seg.pt}"
test -f "$MODEL" || { echo "Model not trained yet: $MODEL" >&2; exit 1; }
SCENE="$(python3 scripts/sauvc_dataset/prepare_runtime.py)"
CLASSES="$(python3 - "$MODEL" <<'PY'
import json,sys
from ultralytics import YOLO
print(json.dumps(YOLO(sys.argv[1]).names))
PY
)"
export YOULONG_RUN_ID="$(python3 -c 'import secrets; print(secrets.token_hex(16))')"
cleanup() {
  trap - EXIT
  trap '' INT TERM
  python3 scripts/agent_e2e/stop_processes.py --token "$YOULONG_RUN_ID"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
ros2 launch uv_sim_bringup sim_bringup.py \
 headless:=false scenario_desc:="$SCENE" \
 simulation_rate:=240.0 window_res_x:=1280 window_res_y:=800 rendering_quality:=medium \
 enable_ai:=true enable_motion:=true enable_task:=false enable_llm_agent:=false \
 perception_down_camera_offset_z:=0.23 \
 perception_model_path:="$MODEL" perception_class_names_json:="$CLASSES" &
wait "$!"
