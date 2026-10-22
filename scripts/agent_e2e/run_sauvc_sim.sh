#!/usr/bin/env bash
# Rendered simulation + control + perception. Run the agent separately.
set -eo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$REPO"
source /opt/ros/jazzy/setup.bash
source workspace_sim/install/setup.bash
# Reassert this repository after the simulator's recorded external underlays.
source workspace_auv/install/local_setup.bash
export DISPLAY="${DISPLAY:-:1}" ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
SCENARIO="${SCENARIO:-sauvc_2026_finals_agent_test.scn}"
case "$SCENARIO" in
  sauvc_2026_finals_training_appearance_*|sauvc_blue_depth_probe.scn) DOWN_CAMERA_Z=0.23 ;;
  *) DOWN_CAMERA_Z=0.0645 ;;
esac
exec ros2 launch uv_sim_bringup sim_bringup.py \
 headless:=false scenario_desc:="$SCENARIO" \
 window_res_x:=1280 window_res_y:=720 rendering_quality:=low \
 enable_ai:=true enable_task:=false enable_llm_agent:=false \
 perception_down_camera_offset_z:="$DOWN_CAMERA_Z" \
 perception_model_path:="$REPO/workspace_auv/src/datas/SAUVC_sim52.pt" \
 perception_class_names_json:='{"0":"blue_drump","1":"blue_stick","2":"gate_green_stick","3":"gate_red_stick","4":"red_drump","5":"red_stick","6":"yellow_flag","7":"yellow_stick"}'
