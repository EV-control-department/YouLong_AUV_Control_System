# 游龙 Agent 可视化面板（2026-10-20）

一个**浏览器**面板，用来展示 SAUVC/仿真中的 agent 决策全过程；不依赖 rosbridge/websocket，
只用标准库 HTTP server + 浏览器轮询，适合演示和现场调试。

![游龙 Agent 可视化面板](dashboard_live.png)

## 面板内容

- **场景俯视图**：从 `scenario_desc` 的 `.scn` 自动解析泳池边界、导航门（红/绿柱）、橙色
  flare、红/黄/蓝通信 flare、鼓、target mat、起点区；AUV 实时 map 位姿、朝向、轨迹、
  当前运动目标、`/perception/objects` 感知目标。
- **Agent 提示词**：最新 episode `meta.json` 的 `mission.goal`（即传给 LLM 的 mission prompt），
  或 `/agent/status` 里的 `mission.goal`。
- **最新 Agent 输出**：thought / skill / params / final / 成功失败 / 延迟 / 模型名，以及
  原始 LLM 输出和 validation。
- **工具调用时间线**：读取最新 episode 的 `decisions.jsonl`，实时增量刷新；每行含
  seq、时间、thought、tool call、结果/code、延迟、odom 位姿。
- **运行状态**：source(ros/demo)、backend/model、mission phase/step/deadline、心跳年龄、使能门。

## 启动命令（三终端，ROS_DOMAIN_ID 必须一致）

```bash
# 终端 0：公共环境
cd ~/YouLong_AUV_Control_System
source /opt/ros/jazzy/setup.bash
source workspace_auv/install/setup.bash
source workspace_sim/install/setup.bash
export ROS_DOMAIN_ID=42
export DISPLAY=:1      # 有头 GPU 模式需要
```

### 终端 1：仿真 + 感知（GPU 有头，SAUVC finals）

先用 AUV2026 的 SAUVC 仿真权重（`uv_detect_demo.py` 默认的 `SAUVC_sim52.pt`），
显式传给 vision；`perception_class_names_json` 让 position 用 SAUVC 类别名而不是 WUURC
默认映射。测试场景 `sauvc_2026_finals_agent_test.scn` 把门移到 y=2.0，并把 flare 整套
底座+杆+球移到起点→门连线上。

```bash
ros2 launch uv_sim_bringup sim_bringup.py \
  headless:=false \
  scenario_desc:=sauvc_2026_finals_agent_test.scn \
  window_res_x:=1280 window_res_y:=720 rendering_quality:=low \
  enable_ai:=true \
  perception_model_path:="$PWD/workspace_auv/src/datas/SAUVC_sim52.pt" \
  perception_class_names_json:='{"0":"blue_drump","1":"blue_stick","2":"gate_green_stick","3":"gate_red_stick","4":"red_drump","5":"red_stick","6":"yellow_flag","7":"yellow_stick"}' \
  enable_task:=false enable_llm_agent:=false
```

> 源码里 `vision.py` 的 `DEFAULT_MODEL_FILENAME` 仍是 WUURC；**必须**像上面这样显式给
> `perception_model_path`，否则 `enable_ai:=true` 会用错权重。运行时核对：
> `ros2 param get /vision model_path` 和 `ros2 param get /position class_names_json`。

### 终端 2：Agent（真实 Qwen3.5-9B）

API key 已持久化到 `~/.bashrc` 的 `AGENT_LLM_API_KEY`（新开的交互终端自动生效；
旧的终端执行一次 `source ~/.bashrc`；可用 `test -n "$AGENT_LLM_API_KEY" && echo set` 验证）。
因此终端 2 不再需要 export key：

```bash
MISSION="$(cat workspace_auv/src/uv_agent/config/missions/sauvc_2026_finals.txt)"
ros2 launch uv_agent agent_launch.py \
  backend:=online online_timeout_s:=60.0 \
  mission:="$MISSION" auto_start:=true actuation_enabled:=true \
  mission_profile:="$PWD/workspace_auv/src/uv_agent/config/sauvc_finals_profile.yaml" \
  image_source:=ros \
  safety_config:="$PWD/workspace_auv/src/uv_agent/config/safety_limits_sauvc_finals.yaml" \
  store_images:=true max_steps:=80 mission_timeout_s:=900.0
```

无 key / 只验证面板时用 mock：

```bash
ros2 launch uv_agent agent_launch.py backend:=mock \
  mission:="dashboard demo" auto_start:=true actuation_enabled:=true \
  image_source:=none \
  safety_config:="$PWD/workspace_auv/src/uv_agent/config/safety_limits_sauvc_finals.yaml" \
  mock_script_file:="$PWD/youlong/tmp/dashboard_mock_script.json" \
  max_steps:=8 mission_timeout_s:=120
```

### 终端 3：面板

```bash
visualization/run_dashboard.sh
# 或显式：
# python3 visualization/agent_dashboard.py \
#   --scene workspace_sim/src/stonefish_ros2/Data/sauvc_2026_finals_agent_test.scn \
#   --episodes-root youlong/episodes --port 8099 --domain-id 42
```

浏览器打开 **<http://127.0.0.1:8099>**。

### 只检查 UI（不需要 ROS）

```bash
visualization/run_dashboard.sh --demo
# 浏览器打开 http://127.0.0.1:8099
```

## 参数

| 参数 | 默认 | 说明 |
|---|---|---|
| `--scene` | `workspace_sim/src/stonefish_ros2/Data/sauvc_2026_finals.scn` | 俯视图场景；换场景只换这个路径 |
| `--episodes-root` | `youlong/episodes` | 自动取 mtime 最新的 episode |
| `--host` / `--port` | `127.0.0.1` / `8099` | HTTP 监听地址/端口 |
| `--domain-id` | `$ROS_DOMAIN_ID` | 启动 rclpy 前设置 ROS_DOMAIN_ID |
| `--demo` | 关 | 无 ROS，生成动画演示 |

## 数据来源

- `/basic_motion/pose_info`（30 Hz）：AUV odom/map 位姿、origin、当前 target；
- `/agent/status`（1 Hz JSON）：mission phase/step/deadline/last_skill/backend；
- `/agent/heartbeat`、`/supervisor/status`：心跳与 supervisor 失效状态；
- `/perception/objects`：`uv_perception/position` 的 3D 目标（如果启动）；
- `youlong/episodes/<latest>/meta.json` + `decisions.jsonl`：提示词、thought、工具调用、结果。

## 已验证

- `visualization/test_visualization.py`：3 个离线测试（场景解析、忽略 robot include、
  odom→map 旋转）通过；
- 与 GPU 有头 SAUVC 仿真 + mock agent 联调：pose 30 Hz 实时刷新、prompt 1568 字符、
  decisions 增量出现、map/tool timeline/最新输出均正常（截图见上）；
- 真实 Qwen3.5-9B 的 episode 可直接用同一面板回放/监控（`decisions.jsonl` 格式相同）。

阶段约束与目测先验说明：[sauvc_stage_constraints.md](sauvc_stage_constraints.md)。当前profile仅适用于agent_test场景。
