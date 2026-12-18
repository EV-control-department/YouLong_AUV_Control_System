# MVP 接口冻结（实现用，2026-10-20）

> 这是实现阶段的**接口契约单**：所有并行开发都以本文为准。计划书/评审回应是设计依据，
> 本文件是**这次要写的代码的精确字段与行为**。实现完后再同步 `docs/interfaces/*`。
>
> 目标：在本机（无 GPU、无相机）用 **在线 OpenAI 兼容后端 + mock 后端**跑通
> `headless SIL → agent 决策 → skill_server → basic_motion/task_runner` 闭环；
> 本地 llama.cpp 作为同一后端接口的另一实现（本机不部署，留接口/配置）。

## 1. 新增 action `uv_msgs/action/ExecuteSkill.action`

```text
# Goal
string skill_name        # skill 名 或 task_runner 的 task_map 名（snake_case）
string params_json       # JSON 对象字符串；"" = {}
float32 timeout          # 秒；<=0 = 技能默认/按距离计算

---
# Result
bool success
string message           # ""=成功 | "timeout" | "cancelled" | "not_ready"
                         # | "rejected" | "busy" | "failed:<原因>"
string data_json         # JSON 对象字符串（可空 ""）

---
# Feedback
float32 progress         # 0..1；未知 -1
string state             # planning|moving|aligning|acting|holding|idle
string detail_json       # 可选 JSON
```

- 加入 `uv_msgs/CMakeLists.txt`；`action_msgs` 已在依赖里。
- 两个 server 复用同一类型：`/skill/execute`（uv_agent/skill_server）与 `/task/execute`
  （uv_task/task_runner）。

## 2. `uv_msgs/action/BasicMotion.action` 追加字段（不改旧字段语义）

```text
# Goal 末尾追加
bool hold_on_timeout     # true: 超时先原地 hold 再 abort；false=现行为

# Result 末尾追加
uint8 OK=0
uint8 TIMEOUT=1
uint8 CANCELLED=2
uint8 SUPERSEDED=3
uint8 NOT_READY=4
uint8 REJECTED=5
uint8 INVALID=6
uint8 INTERNAL=7
uint8 code
float32 elapsed_s
float32[] final_pose     # [x,y,z,yaw] odom；未知给空数组

# Feedback 末尾追加
float32 elapsed_s
float32 eta_s            # <0 = 未知
float32[] target_active  # [x,y,z,yaw]（axes 融合后的实际目标）
```

**行为要求（uv_control）**：

- 新 ROS 参数 `default_timeout_s=60.0`、`max_timeout_s=180.0`；
  生效值 = `clamp(req.timeout if >0 else default_timeout_s, 1.0, max_timeout_s)`。
- Result 的 `code` 必须按上表填全：成功=OK；motion timeout=TIMEOUT；cancel=CANCELLED；
  superseded=SUPERSEDED；未 START=NOT_READY；target<4/未知 cmd=INVALID；节点 latching estop=REJECTED。
- `hold_on_timeout=true` 且超时：先 `_hold_current_position()`，再 abort；message 保持
  `"motion timeout"`（兼容旧测试），code=TIMEOUT。
- `elapsed_s`：从 execute 开始到结束的墙钟秒；`final_pose`：结束瞬间的 odom `[x,y,z,yaw]`。
- Feedback 的 `elapsed_s/eta_s/target_active` 每 0.5 Hz 发；`eta_s` 用 `distance_remaining /
  实测合速度` 估，速度 <0.01 给 -1。
- **新增** `/basic_motion/heartbeat`：`std_msgs/UInt32`，10 Hz，basic_motion 发布（seq 自增）。
- **新增服务**（`std_srvs/Trigger`）：
  - `/basic_motion/hold`：抢一次 generation（让当前 goal 收尾）→ 等 `_exec_lock` ≤2 s →
    发"目标=当前位姿" setpoint；成功 true。
  - `/basic_motion/estop`：置锁存 estop；generation+1 让当前命令让位；发 `CK_FORCE_BODY` 全 0
    （同 `emergency_stop`，多打几次）；锁存期间 `goal_callback` 返回 `REJECT`；成功 true。
  - `/basic_motion/clear_estop`：清锁存；成功 true。
  - 三个服务都要幂等；日志清晰。

## 3. task_runner：`/task/execute` action + 状态同步

- 新增 ActionServer：类型 `uv_msgs/ExecuteSkill`，topic `/task/execute`。
  - `skill_name` = task_map 名；`params_json` = 参数字典；`timeout` >0 时覆盖该任务内所有
    `_send_action_goal` 的 timeout（同现有 `_debug_timeout` 机制）。
  - goal_callback：若 `self.running`（任务列表在跑）或已有 action 在执行 → `REJECT`；否则 ACCEPT。
  - cancel_callback：置 `stopped=True` + `_cancel_goal`，`ACCEPT`。
  - execute_callback：**在 MultiThreadedExecutor 下阻塞执行**（main 改用
    `MultiThreadedExecutor(num_threads=4)`；确保 `_send_action_goal` 的 future 轮询正常）。
    返回 result：`success/message=""/"failed:<原因>"/"cancelled"/"not_ready"`；
    `data_json={"task":name,"elapsed_s":...}`。
  - 执行前：`_sync_cmd_from_pose()`。用 `_pose_buffer` 最新条目（stamp 与 node clock 差 ≤0.5 s）
    覆盖 `_cmd_x/_cmd_y/_cmd_z/_cmd_yaw`；无新鲜位姿 → result false `not_ready`。
  - 执行时置 `_action_executing=True`，结束清理；与 `/task/exec` 的 `_debug_executing` 互斥。
- 所有 handler 的 timeout：新增 `self._task_timeout_override`（来自 `/task/execute` goal.timeout
  或 params 里的 `timeout_s`），`_send_action_goal` 有 override 时优先用它；否则保持原逻辑。
- 只改 `main()` 的 executor，不改节点类内部线程模式；确保现有 48 例测试仍绿。

## 4. 安全链：basic_motion 心跳 → hw_manager → MCU

- `uv_hm/hw_manager.py`：
  - 订阅 `/basic_motion/heartbeat`（`std_msgs/UInt32`）；新参数 `motion_heartbeat_timeout=1.0`。
  - 在 8 Hz 心跳回调里：若 `armed` 且（收到过心跳）且 age > timeout → **停止发
    `/zit6/cmd/agxhbt`**（只打一次 ERROR），MCU 1 s 后自动 disarm；心跳恢复 2 s 后恢复发送
    （打 WARN 说明恢复）。
  - 不要用 `/zit6/cmd/setpoint` 活跃度（basic_motion 非周期发 setpoint）。
- `workspace_sim/src/uv_sim/uv_sim/mcu_sim.py`（+ `mcu_control.py` 如需）：
  - 新增参数 `heartbeat_timeout=0.0`（**默认 0=关闭，保持 SIL 兼容**）。
  - >0 时：收到过 `/zit6/cmd/agxhbt` 后开始计时；超过 timeout 未再收到 → `controller` disarm
    （control_level=NONE、推力 0），日志 ERROR；未收到过心跳时保持原行为（永远 armed）。
  - 补一个单元测试（无 ROS 或 mock）证明超时 disarm；若 `mcu_control` 无 arm API，按最小改动加
    `force_disarm()`。
- `uv_agent/agent_supervisor` 是第二道防线（实现由 Lead 做，不在本任务范围）。

## 5. uv_agent 包（Lead + agent-core-dev 分工，文件级 write scope 严格）

- `workspace_auv/src/uv_agent/uv_agent/backend.py`：`LLMBackend` 抽象 + `OpenAIBackend`
  （OpenAI 兼容 `/chat/completions`，支持 text+image_url、tools 可选、超时/重试/健康检查）+
  `MockBackend`（确定性脚本策略，用于无 key E2E）。env：
  `AGENT_LLM_BASE_URL`、`AGENT_LLM_MODEL`、`AGENT_LLM_API_KEY`、`AGENT_LLM_TIMEOUT_S`。
  YAML 可用 `online.extra_body` / `local.extra_body` 原样透传供应商私有请求字段
  （如 Qwen3.5 的 `enable_thinking: false`、llama.cpp 的 `chat_template_kwargs`）；
  `model`/`messages`/`stream` 为结构性字段，不会被 `extra_body` 覆盖。
  **留好本地 llama.cpp 接口**：`backend=local` 时同一 `OpenAIBackend` 指到
  `http://127.0.0.1:8080/v1`（实现上不区分 cloud/local）。
  **模型一致性约束（2026-10-20）**：本地 AGX 用 Qwen3.5-9B（Q4_K_M + mmproj-F16），
  仿真在线必须用**同款 9B**（能力不得高于实机）；默认配置见 `config/agent_backend.yaml` 与
  `docs/agent/research/deployment.md` §0。
- `protocol.py`：解析 LLM 输出 JSON、tagged union 校验（`thought`+`skill`+`params` 或 `final`），
  返回 `Action`/`Final`/`Invalid(reason)`；禁止未知 skill/非 dict params。
- `timeout.py`：§6.6.3 静态公式（v1 不做在线自校准），参数可配置。
- `runtime_data.py` / `episode_log.py`：`youlong/` 路径解析、episode 目录、decisions.jsonl、
  summary.json（schema 见 `youlong/README.md`）。
- `camera.py`：`MockSource`（生成 JPEG/或读本地图）+ `MjpegSource`（urllib 解析 multipart 取一帧）
  + `RosImageSource`（订阅 stitched，可选；无 cv_bridge 时报错降级）。
- `observation.py`：从 ROS 状态 + 相机帧构建 observation JSON（pose/velocity/mcu/task/objects/
  detections/line/aruco/last_skill/safety/camera_ok），按 §7.3 新鲜度过滤。
- `prompts.py`：静态 system prompt + 技能目录渲染 + 输出 schema（hybrid：默认任务脚本由
  `mission` 参数给出，VLM 只在需要时决策；MVP 可先 llm_driven 单步决策）。
- `policy.py`：决策循环（取 obs → 调 backend → 校验 → 返回动作；失败重试 1 次→SAFE_HOLD）。
- 以上模块的纯函数单测放 `uv_agent/test/`（backend 用本地 mock HTTP server / MockBackend；
  protocol/timeout/runtime_data 不依赖 ROS）。
- Lead 负责：`package.xml`/`setup.py`/`setup.cfg`/`resource/`、`skills.py`、`skill_server.py`、
  `agent_node.py`、`supervisor.py`、`launch/agent_launch.py`、`config/*`、集成测试、文档/预设。

## 6. 新增 ROS 接口（文档与白名单要同步，Lead 负责）

| 接口 | 类型 | 所有者 | 备注 |
|---|---|---|---|
| `/skill/execute` | `uv_msgs/action/ExecuteSkill` | `skill_server` | 技能执行 |
| `/task/execute` | `uv_msgs/action/ExecuteSkill` | `task_runner` | 任务执行（带结果） |
| `/agent/heartbeat` | `std_msgs/UInt32` | `agent` | 2 Hz |
| `/agent/status` | `std_msgs/String` (JSON) | `agent` | 1 Hz（可选，MVP 加） |
| `/agent/estop`, `/agent/resume` | `std_srvs/Trigger` | `agent_supervisor` | 锁存急停/恢复 |
| `/agent/enable`, `/agent/disable` | `std_srvs/Trigger` | `agent` | 显式使能/关闭运动（enable 同时发布 latched Bool） |
| `/agent/start` | `std_srvs/Trigger` | `agent` | 手动启动 mission（需先 enable） |
| `/agent/actuation_enabled` | `std_msgs/Bool` (transient local) | `agent` | 使能门；skill_server 订阅 |
| `/skill/heartbeat` | `std_msgs/UInt32` | `skill_server` | 0.5 Hz，调试/看门狗 |
| `/skill/enable`, `/skill/disable` | `std_srvs/Trigger` | `skill_server` | 手动开/关执行门 |
| `/supervisor/status` | `std_msgs/String` (JSON) | `agent_supervisor` | 失效状态 |
| `/basic_motion/heartbeat` | `std_msgs/UInt32` | `basic_motion` | 10 Hz |
| `/basic_motion/hold` | `std_srvs/Trigger` | `basic_motion` | 取消+保持 |
| `/basic_motion/estop` | `std_srvs/Trigger` | `basic_motion` | 推力 0 + 锁存 |
| `/basic_motion/clear_estop` | `std_srvs/Trigger` | `basic_motion` | 清锁存 |

节点/可执行：`agent`、`skill_server`、`agent_supervisor`（包 `uv_agent`）。
预设开关：`enable_llm_agent`（默认 false）；agent 参数 `actuation_enabled`（默认 false）、
`backend`（auto/online/local/mock）、`mission`、`auto_start`。

## 7. 并行分工与边界

| 角色 | 写范围（只改这些） | 交付 |
|---|---|---|
| motion-dev | `workspace_auv/src/uv_msgs/**`、`workspace_auv/src/uv_control/**` | action 字段+服务+心跳+测试 |
| task-dev | `workspace_auv/src/uv_task/**`、`workspace_auv/src/uv_hm/**`、`workspace_sim/src/uv_sim/**` | `/task/execute`+同步+心跳看门狗+测试 |
| agent-core-dev | `workspace_auv/src/uv_agent/uv_agent/{backend,protocol,timeout,runtime_data,episode_log,camera,observation,observation,prompts,policy}.py`、`uv_agent/test/`（仅这些模块的测试） | 纯函数/后端/观测模块+单测 |
| lead | `uv_agent` 其余文件、`docs/**`、presets、`test_node_split` 白名单、E2E/build | 集成/验收 |

**规则**：不要改别人的 write scope；不要跑全量 `check_docs_contract`（Lead 最后统一修）；
先 `source /opt/ros/jazzy/setup.bash`，可 `colcon build --packages-select uv_msgs uv_control`
（motion-dev）或 `uv_msgs uv_task`（task-dev）；遇到 action 字段刚加、其他包未 rebuild 导致的
import/接口错误属正常，先编译 `uv_msgs` 再编译自己的包。

## 8. 第二轮审查加固（2026-10-20，已实现）

> 依据：`docs/agent/review_response_round2.md`。本节是**追加契约**，不改变 §1~§7 的旧字段语义。

### 8.1 安全上限（`skills.py` / `skill_server.py`）

- `skill_server` 新增/实际使用参数 `safety_config`（launch 传 `config/safety_limits.yaml`）；
  加载为 `SafetyLimits` 并传给 `SkillExecutor`。
- 静态校验（所有运动技能 + `run_task` 的预测目标）：
  - 所有数值参数 `finite`（NaN/Inf 直接 `rejected`）；
  - 单步位移（仅 `axes` 生效轴）≤ `max_step_m`；
  - odom `z ∈ [min_relative_z, max_depth_m]`；
  - `hypot(x,y) ≤ fence_radius_m`；
  - `max_abs_depth_m > 0` 时校验 `origin_z + odom_z`（默认 0=关闭，SIL 关闭）。
- 动态校验：BasicMotion goal 在飞时每 0.1 s 查位姿；越界/位姿丢失 → 取消 goal → 等终态 →
  `/basic_motion/hold`，Result `message="safety: <原因>"`、`data_json.code="SAFETY_ABORT"`。
- `pose_max_age_s` 由 `SafetyLimits` 统一（参数仍可覆盖）。

### 8.2 `run_task` 白名单（`skills.py` + `task_runner.py`）

- `skills.py::TASK_DEFS` 只允许位置/机体系/`navigate`/`stay`/`wait`（33 个）；参数按
  fence/depth/yaw/step/duration/timeout 种类套用 `SafetyLimits`；`predict_task_target()`
  在转发前做静态校验。
- `task_runner::AGENT_DENIED_TASKS`（`start`、`bforce/wforce/bvelocity/wvelocity`、
  `follow_line/arrow_surface/drop_beacon/take_water_sample/get_sample/release_sampler`）
  在 `/task/execute` 直接 `rejected`；`/task/exec`（人工调试）不受限。
- `/task/execute` 执行期间置 `_task_hold_on_timeout=True`，`_send_action_goal` 设置
  `hold_on_timeout=True`；`data_json` 追加 `code` 与 `final_pose`。

### 8.3 禁用/中止语义

- `/skill/disable`：关执行门 → cancel 当前 goal → 等 busy 释放（≤3 s）→ `/basic_motion/hold`；
  `success = hold 成功`。
- `/agent/disable`：关使能门 + 发布 latched false → 置 mission abort → 调 `/skill/disable`
  → 再调 `/basic_motion/hold`（失败才 `/basic_motion/estop`）→ 等 mission 线程退出（≤3 s）。
- `/agent/start`：task_runner RUNNING/PAUSED 时拒绝。
- 两个预设：`enable_llm_agent:=true` ⇒ task_runner `debug_mode:=true`（禁止任务列表自动启动）。

### 8.4 超时/看门狗

- `agent_node.compute_skill_budget(limits, timeout_s, timeout_override, remaining_s)`：
  `override > timeout_s > remaining_mission > max_goal_timeout_s`，clamp 到
  `[1, max_goal_timeout_s]` 且不超过 remaining；其值作为 `/skill/execute` 的 `goal.timeout`。
- 客户端等待 = `budget + 15 s`（且 ≤ remaining+5 s）；取消/超时后**等终态**再 hold。
- agent 独立 watchdog 线程：mission deadline、active skill 客户端 deadline+5 s、
  `thinking`/`acting`/`preparing` 阶段停滞 → trip（abort + cancel + hold + `/task/stop`）。
- `/agent/status` 字段：`mission.{running, phase, phase_age_s, deadline_in_s, active_skill}`
  （每次发布重算）；supervisor 据此 FAILSAFE，纯函数
  `uv_agent.supervisor.evaluate_agent_status()`。

### 8.5 START 生命周期

- `skill_server` 每进程只发一次真正的 START；重复调用返回
  `success=true, message="origin already initialized (idempotent)", data_json={"idempotent": true}`。
- START 需新鲜位姿；记录 `_origin_set_at`，忽略 START 前收到的 PoseInfo；运动技能下发前
  最多等 1.5 s post-origin 位姿。

### 8.6 观测新鲜度 / 能力目录

- `observation._age_from()` 时间戳优先：`recv_epoch` / `last_seen_epoch` / `stamp` 每次
  按 `now - stamp` 重算；显式 `age_s` 仅作无时间戳旧数据的 fallback。
- 物体按 `(class_id, instance)` 跟踪 last-seen：`num_observations` 增长或世界坐标变化
  >5 cm 才刷新；`observation_digest` 带 `origin`，episode 里程在 origin 变化时不累计跳变。
- `build_catalog(available_only=True)` 隐藏 `align_to_class` / `get_snapshot`
  （`SkillSpec.available=false` + `unavailable_reason`）；`run_task.name` enum 只列白名单。
- `/agent/status` 的 `mission.phase_age_s/deadline_in_s` 每次发布重算（不冻结）。


## 连续位置目标更新（2026-10-22）

`BasicMotion.Goal` 在现有字段之后追加 `bool update_only`，默认 `false`，
旧 SET 仍等待到位。仅 `cmd_type=SET` 可设为 `true`：按 `axes` 融合目标，调用
同一 `set_world` / ZIT6 单写者出口后立即成功返回，成功含义是“目标已更新”，
不是“位置已到达”。新的视觉目标可在机器人仍追踪上一目标时继续写入。
其它运动类型使用该字段会返回 INVALID。急停、原点检查和命令抢占仍生效。
`align_to_class` 用该接口完成200次更新，并由自身结果向阶段协调器报告对准完成。
