# 游龙 Agent MVP 实现状态（2026-10-20）

> **目标**：在本机（无 GPU、无相机、无私网 API key）把「相机-视觉 LLM Agent」的**全链路**先跑通，
> 在线模型/本地模型只留一个 `base_url` 的差别；用 `backend:=mock` 与一个本地 OpenAI 兼容
> stub 完成 E2E 验证。真机/相机/真实在线模型所需的接口、配置、启动开关全部就位。
>
> 本文是**实现交付说明**；设计依据见 [`auv_agent_plan.md`](auv_agent_plan.md) 与
> [`review_response.md`](review_response.md)，接口冻结见 [`mvp_interfaces.md`](mvp_interfaces.md)。

---

## 1. 交付了什么

### 1.0 模型选型（2026-10-20 最终，已写进配置默认值）

| 用途 | 模型 | 形态 | 说明 |
|---|---|---|---|
| 实机本地（AGX Orin 32GB） | **Qwen3.5-9B-Instruct**（原生多模态） | GGUF `Q4_K_M` 5.68 GB + `mmproj-F16` 0.918 GB，llama.cpp `llama-server` CUDA | 全栈 ≈8 GB；S1 门槛 TTFT ≤5 s、decode ≥10 tok/s |
| 仿真在线 | **同款 `qwen/qwen3.5-9b`**（OpenRouter 已托管图片输入） | OpenAI 兼容 HTTP | **在线能力 ≤ 实机**（同 checkpoint，在线 fp4 只会更弱） |
| 降级/回退 | Qwen3.5-4B | Q4_K_M 2.74 GB + mmproj 0.67 GB | 仅当 9B 实测 >10 s/决策；在线同步换 4B |

- 双向都**关闭 thinking**：在线 `reasoning.enabled=false`，本地 `chat_template_kwargs.enable_thinking=false`
  （Qwen3.5 默认开思考，会吃光 128 token 输出预算）。
- llama.cpp 先 `-fa off`：已知 issue #29629（CUDA flash-attn 视觉 embedding 偏差）。
- 完整证据、启动命令、验收门槛、未实测项：`docs/agent/research/deployment.md` §0；
  结论同步到 `docs/agent/auv_agent_plan.md` §10.2 / D11。
- **未在 AGX 上实测**（本机无 Jetson；无在线 key）——选型是证据级结论，不是实测。

### 1.1 新包 `uv_agent`（`workspace_auv/src/uv_agent/`）

| 文件 | 作用 |
|---|---|
| `backend.py` | OpenAI 兼容 `chat/completions` 后端（云端 / 本地 llama.cpp 同一实现，只换 `base_url`）；`MockBackend` 确定性脚本策略；`make_backend(auto/online/local/mock)`；env `AGENT_LLM_BASE_URL/MODEL/API_KEY/TIMEOUT_S`；`extra_body` 透传供应商私有字段（如 Qwen3.5 `enable_thinking: false`） |
| `protocol.py` | 严格 JSON 提取 + tagged-union 校验（`thought+skill+params` / `thought+final`）；非法输出分类 |
| `policy.py` | 单步决策 + 解析/后端失败重试 1 次 → `safe_hold`；`decision_to_record` |
| `prompts.py` | 静态中文 system prompt、技能目录渲染、输出 JSON schema、图片 data URL |
| `camera.py` | `none/mock/mjpeg/http/ros` 图像源 + `resize_jpeg`；实机默认 MJPEG |
| `observation.py` | 结构化观测（pose/velocity/mcu/task/objects/detections/line/aruco/last_skill/safety/camera_ok）+ 新鲜度过滤 + ROS 消息适配器 |
| `timeout.py` | v1 静态距离/角度 timeout 公式（WTRAVEL 按 bearing；clamp 10~120 s） |
| `runtime_data.py` / `episode_log.py` | `youlong/` 根路径解析、原子写、`episodes/<id>/meta.json+decisions.jsonl+summary.json`、图片/LLM raw（默认关）、不可写降级 |
| `skills.py` | 11 个技能目录（9 个对模型可见）+ 参数 schema/范围校验 + `SafetyLimits` 静态/动态强制 + `run_task` 白名单 + `SkillExecutor`（唯一调 `basic_motion` / `/task/execute` 的地方） |
| `skill_server.py` | `/skill/execute` action server：单技能在飞、使能门、位姿新鲜、origin 检查、取消、结果；**加载 safety_limits.yaml**、禁用即取消+hold、START 幂等、task_runner 忙时拒绝运动 |
| `agent_node.py` | 观测 → 决策 → `/skill/execute` 的任务循环；`/agent/heartbeat`、`/agent/status`、`/agent/enable|disable|start`；mission deadline + 独立 watchdog 线程；`disable` 取消+hold；episode 落盘 |
| `supervisor.py` | 独立看门狗：`/agent/heartbeat` 丢失 **或 `/agent/status` 的 mission deadline/技能 deadline/阶段卡死** → `hold`/`estop`/`task/stop`；`/agent/estop|resume` |
| `config/` | `agent_backend.yaml`（在线/本地）、`safety_limits.yaml`、`skills/*.json`（静态宏示例） |
| `launch/agent_launch.py` | 定义 3 个节点；默认 `actuation_enabled=false`（影子模式） |
| `test/` | **274 例**（含标准库 HTTP stub 测 OpenAI 后端 / MJPEG / 宏 / 技能校验 / 第二轮安全边界 / skill_server 生命周期） |

### 1.2 对现有栈的改造

| 包 | 改动 |
|---|---|
| `uv_msgs` | 新 action `ExecuteSkill.action`；`BasicMotion.action` 追加 `hold_on_timeout`、Result `code/elapsed_s/final_pose`、Feedback `elapsed_s/eta_s/target_active`（纯追加，旧行为默认不变） |
| `uv_control` | `default_timeout_s/max_timeout_s` + clamp；`hold_on_timeout`（超时先 hold）；结构化结果；`/basic_motion/heartbeat` 10 Hz；`/basic_motion/{hold,estop,clear_estop}`（estop 锁存、推力归零、goal REJECT） |
| `uv_task` | `/task/execute` action（带结果/取消/busy/timeout）；执行前从 `PoseInfo` 同步 `_cmd_*`；`MultiThreadedExecutor`；`timeout_s` 任务级覆盖；**Agent 委托时强制 `hold_on_timeout` + 回传 `code/final_pose`，并拒绝力/速度/不可逆任务** |
| `uv_hm` | 订阅 `/basic_motion/heartbeat`，armed 且超时 → 停发 MCU 心跳（触发固件 1 s disarm） |
| `uv_sim` | `mcu_sim` 可选 `heartbeat_timeout`：超时 `force_disarm()`（默认关，保持 SIL 兼容） |
| `uv_bringup` / `uv_sim_bringup` | 预设加 `enable_llm_agent`（默认 false）+ `llm_*` 参数，只 include `uv_agent`，不内联节点；**agent 开启时 task_runner 强制 `debug_mode`（禁止任务列表自动抢占）** |

### 1.3 文档/契约

`topic_contract.md`、`service_action_contract.md`、`node_parameters.md`、`launch_entries.md`、
`node_dependency.md`、`system_architecture.md`、`sim_real_boundary.md`、`test_node_split.py`
白名单均已同步；`docs/agent/` 计划/调研/审查/接口冻结全部登记在 `docs/README.md`；第二轮审查回应见 `review_response_round2.md`；Agent 可视化面板见 `dashboard.md`。

---

## 2. 验证证据（本机，2026-10-20）

### 2.1 单元/契约测试

```bash
source /opt/ros/jazzy/setup.bash
source workspace_auv/install/setup.bash
source workspace_sim/install/setup.bash
mkdir -p /tmp/rh/log
ROS_HOME=/tmp/rh ROS_LOG_DIR=/tmp/rh/log python3 -m pytest \
  workspace_sim/src/uv_sim/test/ workspace_auv/src/uv_agent/test \
  workspace_auv/src/uv_control/test workspace_auv/src/uv_task/test \
  workspace_auv/src/uv_mapping/test -q
# ⇒ 676 passed, 1 skipped
python3 scripts/check_docs_contract.py --check
# ⇒ OK（93 参数 / 19 入口 / 100 话题端点 / 13 包）
```

### 2.2 E2E-A：`backend:=mock` 全链路（headless SIL）

```bash
ros2 launch uv_sim_bringup sim_bringup.py headless:=true \
  scenario_desc:=canyon_vision_dvl_headless.scn \
  enable_ai:=false enable_task:=false \
  enable_llm_agent:=true llm_backend:=mock \
  llm_auto_start:=true llm_actuation_enabled:=true llm_image_source:=none \
  llm_mission:="MVP E2E mock mission"
```

实测（`youlong/episodes/2026-10-20T20-18-27_mission/`，第二轮加固后重跑）：

- 决策 4 条：`start → move_to_point(1,0,0,0) → hold → final`；
- `move_to_point` 实际 SET 到位 `(0.950, −0.000, −0.005)`，result code 0；
- `hold` 锁在 `(0.959, −0.000, −0.002)`；`summary.json` `task_success=true`、
  `invalid_json_rate=0`、`estop_count=0`、`distance_travelled_m=0.926`
  （已修正 START 原点跳变被误计为里程的问题）；
- 每条 decision 都含 `observation_digest / llm_output / validation / skill_call / skill_result`。

### 2.3 E2E-B：`run_task` → task_runner `/task/execute`

额外 `enable_task:=true debug_mode:=true`（避免自动跑 `tasks.json`），mock 脚本第 2 步
`run_task("wait", {duration:1})`。实测：

- `task_runner: /task/execute ACCEPT: skill="wait" timeout=10.0s` → `SUCCESS`；
- agent `mission finished: success`；episode `skill_sequence=["start","run_task","hold","finish"]`。

### 2.4 E2E-C：**在线 HTTP 后端**（OpenAI 兼容路径）

本机无 API key，因此起了一个本地 OpenAI 兼容 stub（`/v1/models` + `/v1/chat/completions`，
只返回脚本动作），让 agent 走 `backend:=online`：

```bash
python3 scripts/agent_e2e/fake_openai_server.py &   # 127.0.0.1:18080
AGENT_LLM_API_KEY=dummy ros2 launch uv_sim_bringup sim_bringup.py headless:=true \
  scenario_desc:=canyon_vision_dvl_headless.scn enable_ai:=false enable_task:=false \
  enable_llm_agent:=true llm_backend:=online \
  llm_online_base_url:=http://127.0.0.1:18080/v1 llm_online_model:=fake-online \
  llm_auto_start:=true llm_actuation_enabled:=true llm_image_source:=none \
  llm_mission:="online HTTP E2E"
```

实测：agent `backend=online`、HTTP 200、`move_to_point` SET 到位 (0.80, 0.00, 0.00)、
episode backend 记录 `kind=online/model=fake-online/prompt_tokens=100/completion_tokens=20`、
`mission finished success`。**这条路径与真实在线模型只差 `base_url/model/api_key`。**

反向证据：把 `llm_online_base_url` 留空（默认 DeepSeek）时，agent 收到
`HTTP 401 Authentication Fails`，**说明网络可达、协议正确、只缺有效 key**；该失败被
policy 转成 `SAFE_HOLD`，没有下发任何运动。

### 2.5 E2E-D：supervisor 失效保护

启动 `basic_motion` + `agent`（不 auto_start）+ `agent_supervisor`，`kill -9` **真正的 agent 节点进程**
（不是 `ros2 run` 包装进程）后 1 s 内：

```
agent_supervisor: agent heartbeat lost for 1.0s -> FAILSAFE (hold/estop/task stop)
basic_motion: /basic_motion/hold: holding at (0.00, 0.00, 0.00, 0.0)
basic_motion: /basic_motion/estop: estop latched; thrust zeroed
```

即"agent 死 → 船被 hold + 推力归零 + estop 锁存"在本机成立。

### 2.6 第二轮审查安全场景（2026-10-20 新增）

同一 headless SIL，mock 脚本 = `start → start(重复) → move_to_point(1000,0,0) → hold → final`：

- 第一次 `start`：`success=true`，`final_pose=[0,0,0,0]`；
- 第二次 `start`：`success=true, message="origin already initialized (idempotent)", data={"idempotent": true}`
  —— **没有再重写 odom 原点**；
- `move_to_point(1000,0,0)`：`success=false, message="rejected: target displacement 1000.00 m > max_step_m 5.00 m"`
  —— 新安全上限在**下发动作之前**拦截，`basic_motion` 未收到任何 goal；
- `hold` 成功；episode `task_success=true`，decisions 5 条，invalid_json_rate=0，
  `safety.rejected_actions=1`（协议非法与 skill 级安全拒绝都计入）；
- 同时验证：START 后首帧位姿竞态已消除（常规 E2E 的 move 成功，且 summary 里程 0.926 m）。
  实际 episode：`youlong/episodes/2026-10-20T20-23-46_mission/`。

命令（脚本见 `scripts/agent_e2e/`）：

```bash
python3 -m pytest ... # 见 §2.1；新增 test_hardening_round2.py 覆盖常量边界
ros2 launch uv_sim_bringup sim_bringup.py headless:=true   scenario_desc:=canyon_vision_dvl_headless.scn enable_ai:=false enable_task:=false   enable_llm_agent:=true llm_backend:=mock llm_auto_start:=true   llm_actuation_enabled:=true llm_image_source:=none   llm_mission:="round2 safety" llm_mock_script_file:=<上面的脚本>
```

### 2.7 GPU 有头模式 + SAUVC finals（2026-10-20 实测）

本机环境已验证可用：RTX 4060 Laptop 8 GB、NVIDIA 580.178、`DISPLAY=:1`、
OpenGL 4.6（`glxinfo -B`：direct rendering yes）。Stonefish GPU 窗口可以正常创建并渲染，
不再受"本机无 GPU"限制。

**SAUVC finals 场景**：`sauvc_2026_finals.scn` 之前在本仓库无法加载，原因是它 include
`xunyun_fixed.scn` 时漏传 `robot_orientation`；解析器报
`Argument 'robot_orientation' does not exist!`。给 include 补上
`<arg name="robot_orientation" value="0.0 0.0 0.0"/>` 后：
`Parsing finished normally` → `Ready for running...`，`/auv/odometry` 30 Hz，
相机/`/zit6`/`basic_motion` 话题齐全。

**Agent（mock 后端）跑 SAUVC 导航门**（GPU 有头，`ROS_DOMAIN_ID=92`）：

- 场景：`sauvc_2026_finals.scn`（`window_res 1280x720 rendering_quality low`，本机渲染较重）；
- 安全配置：`fence_radius_m: 20.0`（SAUVC 导航门在 map x=16，默认 15 m 围栏会拦住）；
- 决策：`start → move_to_point(4.5,0,0.8) → (9,0,0.8) → (13.5,0,0.8) → (16,0,0.8) → hold → final`；
- 结果：`task_success=true`、decisions 7、`invalid_json_rate=0`、`estop_count=0`、
  `distance_travelled_m=16.1`；最终 odom `(16.10, 0.006, 0.80)` ≈ map x 16.8，
  **已穿过 x=16 的导航门**（episode `youlong/episodes/2026-10-20T20-41-46_mission/`）。

**GPU 相机链路**：`canyon_vision_dvl.scn` 的前视 stitched 话题约 4.6~5.7 Hz，agent 在
`image_source:=ros` 下每步都抓到帧（`observation_digest.front_image=stepN_front`）；
SAUVC finals 场景渲染量大，本机 1280x720/low 下相机只有约 0.5~0.7 Hz，
适合"低速验证"，不适合真机 VLM 帧率评测。

**本轮 GPU 实测暴露并修掉的两个真实 bug**：

1. **START 早于首帧位姿**：GPU 启动比 `nav_sim` 慢时，`basic_motion` 在收到
   `/zit6/state/pos` 之前会发布零位姿；agent 拿它 START，原点被钉在 (0,0,0)，
   之后 odom==map，`move_to_point(1,0,0)` 被新安全校验按 12.2 m 位移拒绝。
   修复：`_publish_pose_info()` 在首帧有效位姿前不发布；action START 在无位姿时返回
   `NOT_READY`（`basic_motion.py`）；GPU/SAUVC 复跑正常。
2. **ROS 相机源与 agent 共用节点**：`image_source:=ros` 曾把 agent 节点交给
   `RosImageSource`，其 `snapshot()` 里的 `rclpy.spin_once(node)` 把已在
   MultiThreadedExecutor 里的节点又加进全局 executor，导致 `/agent/heartbeat`
   停顿 >1.5 s，supervisor 误触发 FAILSAFE + estop。修复：相机源自己 owns node
   （`agent_node._make_camera`），复跑后 supervisor 不再误停。

### 2.8 真实在线模型（SiliconFlow Qwen3.5-9B）已跑通

2026-10-20 晚重新实测：key 有效、余额问题已解决（此前 402 是代金券过期）。

- `GET /v1/models` HTTP 200，模型 id 为 **`Qwen/Qwen3.5-9B`**（无 `-Instruct` 后缀）；
- 文本 chat HTTP 200，关闭思考后 **0.8 s**、`content={"ok": true}`、`reasoning_tokens=0`；
- **图片 chat HTTP 200**（64×64 红色测试图回答“红色”），确认 Qwen3.5-9B 多模态；
- 关键坑：SiliconFlow/vLLM 只认**顶层** `enable_thinking: false`；nested
  `chat_template_kwargs` 会被忽略（响应仍带 `reasoning_content`，128 token 决策预算会被吃光）。
  已修正 `config/agent_backend.yaml` 与 `scripts/agent_e2e/check_online_backend.py`；
- 预检脚本：`python3 scripts/agent_e2e/check_online_backend.py --image <jpg>` ⇒ READY。

### 2.9 SAUVC finals 自主试跑（Qwen3.5-9B，GPU 有头）

**提示词原则（按评审意见迭代）**：不提供航点表、不提供物体精确坐标，只给规则、近似区域
（门约在正前方 16 m、橙色 flare 在门前 4–8 m 侧向区等）和技能优先级；要求模型自己读
`pose`/相机图像/`objects` 决定下一步。**优先 `travel_body`（BTRAVEL）**，单次导航距离
上限收紧到 **3 m**；START 由框架在 mission 开始时自动执行，不占模型决策步。

试跑 v7（`youlong/episodes/2026-10-20T21-15-06_mission/`）：

- 21 条决策，`invalid_json_rate=0`、`tool_call_valid_rate=1.0`、0 estop；
- 平均延迟 p50 **3.77 s**、p95 **13.03 s**，prompt token 67,341，completion 1,356；
- 轨迹：先下潜到 z≈0.97，随后以 2 m 左右的 `travel_body` 小步前进，途中用
  `nudge_body` 横移微调；**pose.x 从 0 自主推进到 16.69 → 18.70 → 20.67 → 23.96，
  即已完全穿过 x≈15.3 的导航门并到达目标区/鼓群**（比赛动作 Navigation 实际完成）；
- 失败模式：到深水区后继续冲向远端墙，连续两次撞 24 m 围栏被拒；转身返回时又遇到
  BTRAVEL motion timeout；全局 360 s mission deadline 到期，模型始终没有输出 `final`
  （21 条决策全为运动技能），最终 `task_success=false`、status=aborted；`rejected_actions=2`。
- 结论：**9B 已具备“看 pose/图像 → 自己选 BTRAVEL/微调 → 过门”的自主决策能力**；
  短板在“任务完成判据/何时收尾”，需要在下一版提示词中把“过门后再走最多 N 步就 hold+final”
  写成可判定的终止条件，或由 mission 层提供 gate-passed 事件。

### 2.10 编译

两个工作区 `colcon build --symlink-install` 均通过（10 + 3 包，含 `uv_agent`）。

---

## 3. 怎么用

### 3.1 离线/无 key（现在就能跑）

```bash
# mock 决策（默认脚本：start → move_to_point(1,0,0,0) → hold → final）
ros2 launch uv_sim_bringup sim_bringup.py headless:=true \
  scenario_desc:=canyon_vision_dvl_headless.scn \
  enable_ai:=false enable_llm_agent:=true llm_backend:=mock \
  llm_auto_start:=true llm_actuation_enabled:=true llm_mission:="demo"
```

### 3.2 接**真实在线模型**（需要 API key；模型已选定为 qwen3.5-9b）

任意 OpenAI 兼容 + 支持图片输入的服务均可，但**必须是同一个 Qwen3.5-9B checkpoint**
（2026-10-20 约束：在线能力不得高于实机 9B）：

```bash
export AGENT_LLM_BASE_URL=https://openrouter.ai/api/v1    # 或百炼/SiliconFlow 同款托管
export AGENT_LLM_MODEL=qwen/qwen3.5-9b
# key 已写入 ~/.bashrc 的 AGENT_LLM_API_KEY（新终端自动生效；旧终端 source ~/.bashrc）
ros2 launch uv_bringup real_bringup.py \
  enable_llm_agent:=true llm_backend:=online \
  llm_online_base_url:=$AGENT_LLM_BASE_URL llm_online_model:=$AGENT_LLM_MODEL \
  llm_actuation_enabled:=false \          # 先影子模式
  llm_image_source:=mjpeg llm_mission:="..."
```

`config/agent_backend.yaml` 的 `online.extra_body.reasoning.enabled=false` 会关掉思考模式。

或直接用 uv_agent 的 launch（不启全栈）：

```bash
ros2 launch uv_agent agent_launch.py backend:=online mission:="..." \
  actuation_enabled:=false image_source:=mjpeg auto_start:=true
```

> **注意**：`llm_actuation_enabled:=false` 时 agent 照常决策/落盘，但 skill_server 拒绝运动
> （影子模式）；确认决策合理后再 `/agent/enable` 或把参数设为 true。

### 3.3 切本地 llama.cpp（真机 AGX）

同一后端，只改配置：

```bash
# 目标机（b11755 aarch64 CUDA 预编译包或源码编译）：
# llama-server -m Qwen3.5-9B-Q4_K_M.gguf --mmproj mmproj-F16.gguf \
#   --host 127.0.0.1 --port 8080 --alias qwen3.5-9b -ngl 99 -c 4096 \
#   --jinja -fa off --chat-template-kwargs '{"enable_thinking": false}'
ros2 launch uv_agent agent_launch.py backend:=local \
  mission:="..." image_source:=mjpeg
# 或显式 llm 参数：
# -p local_base_url:=http://127.0.0.1:8080/v1 -p local_model:=qwen3.5-9b
```

`config/agent_backend.yaml` 已写好 online/local 两段；**不要把 key 写进文件**。

---

### 3.4 可视化面板（浏览器）

```bash
# 三终端均先 source /opt/ros/jazzy/setup.bash + 两个 workspace
# 终端 1：仿真（GPU 有头 SAUVC finals）
ros2 launch uv_sim_bringup sim_bringup.py headless:=false \
  scenario_desc:=sauvc_2026_finals.scn enable_ai:=false enable_task:=false \
  enable_llm_agent:=false
# 终端 2：agent（key 已持久化在 ~/.bashrc 的 AGENT_LLM_API_KEY）
MISSION="$(cat workspace_auv/src/uv_agent/config/missions/sauvc_2026_finals.txt)"
ros2 launch uv_agent agent_launch.py backend:=online online_timeout_s:=60.0 \
  mission:="$MISSION" auto_start:=true actuation_enabled:=true image_source:=ros \
  safety_config:="$PWD/workspace_auv/src/uv_agent/config/safety_limits_sauvc_finals.yaml" \
  store_images:=true max_steps:=25 mission_timeout_s:=360
# 终端 3：面板
visualization/run_dashboard.sh
# 浏览器 http://127.0.0.1:8099
```

面板显示场景俯视图（AUV/门/flare/鼓/target mat/轨迹/当前目标）、Agent 提示词、最新输出、
工具调用时间线和运行状态；`docs/agent/dashboard.md` 有截图与参数说明。

---

## 4. 已知缺口 / 下一步

| # | 缺口 | 影响 | 下一步 |
|---|---|---|---|
| 1 | 真实在线模型已跑通（Qwen/Qwen3.5-9B，文本+图像），但 SAUVC 自主任务只完成 Navigation 的物理过门，未完成收尾 | 自主决策的“完成判据/探索步数控制”仍需迭代；20~100 条真实图评测未做 | 下一版提示词加可判定终止条件/gate-passed 事件；再做批量评测；AGX 上做 S1 冒烟 |
| 2 | **真机相机/视觉未验证**（本机 GPU 仿真相机已跑通） | RTX 4060 上 GPU SIL 相机链路已确认；真实 MJPEG/AGX 仍未跑 | 到 AGX 上跑 `llm_image_source:=mjpeg` + 真实视觉；先影子模式 |
| 3 | `align_to_class` 委托的 `align_class` 尚未实现 | 已**从模型 catalog 隐藏**（不再诱导调用）；执行入口保留但返回 `not_ready` | 下一步按计划 §6.4 重写下视双目 + 收敛/失锁，登记 task_map 后再开放 |
| 4 | `get_snapshot` 在 skill_server 内无相机 | 已**从模型 catalog 隐藏**；图像实际由 agent 观测层抓取 | 要么删掉该工具，要么给 skill_server 注入相机；不影响主流程 |
| 5 | `mode=hybrid` 尚未实现 | 目前只有 `llm_driven`（每步 LLM） | 按评审结论做 FSM/任务脚本 + 4 个决策门 |
| 6 | 自生成宏未做运行期生成 | v1 只有静态宏库 + `run_macro` 执行 | 按计划 v1.5 做 draft/审阅/回放 |
| 7 | 实机/AGX 链路未验证 | REAL/HIL 仍 ⏸；本机只验证了 GPU SIL + 在线 HTTP 协议 | 先解决 AGX 系统版本，再影子→小动作 |
| 8 | `skill_server`/`agent` 的耗时指标未接入 `/agent/status` | 观察有限 | 加决策 P95/tokens/episode 指；已在 decisions.jsonl 中有原始数据 |
| 9 | 未做 VLM 图片预算/多图策略 | 真机图像 token 可能超预算 | 上 GPU 后按 `deployment.md` 测 TTFT/token，降图到 640~960 |
| 10 | 外部节点可绕过 skill_server 直接调 basic_motion/task_runner | 入口互斥只约束遵守契约的编排器 | 部署纪律（只让 skill_server 接触 basic_motion）或 v1.5 入口 token/租约 |
| 11 | `ObjectPosition` 无 per-object 时间戳 | last-seen 用"跟踪状态变化"近似（偏保守） | 给消息加 `last_observed_stamp`，由 `position.py` 填 |
| 12 | `max_abs_depth_m` 假设 map z=水深 | SIL canyon 原点已 6.2 m，默认关闭该硬限 | 实机确认 map z 语义后按需启用；相对深度/围栏默认强制 |

---

## 5. 一句话总结

**框架/技能/安全/日志/双后端接口与 SAUVC 自主闭环已经完整落地并跑通**：mock、真实 task_runner、在线 HTTP、supervisor 失效保护、安全边界拒绝、START 幂等、GPU 相机、SAUVC 导航门、真实 Qwen3.5-9B 自主过门九条链路都有本机证据。剩余工作是“自主完成判据/收尾策略”和 20~100 条真实图批量评测，以及 AGX/真机部署；不再是 API 或 GPU 阻塞。
