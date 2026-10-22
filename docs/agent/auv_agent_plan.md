# AUV 相机-视觉大模型 Agent 计划书（V1）

> **文档定位**：这是「给 AUV 加一个会看摄像头、会调用技能、会自己组合基础任务的 Agent」的
> **workstream 级计划书**，只定义目标、边界、架构、接口契约、里程碑、验收与风险；
> 文件级实现细节在进入各里程碑时再展开成小计划。
>
> **事实来源**：2026-10-20 的四份只读调研（见 §16 调研索引），每一条关键事实都带
> `path:symbol` 锚点（仓库规范：证据不用行号）。文档说法与代码冲突时**以代码为准**，
> 调研文件里已把冲突单列出来。
>
> **当前阶段限定**：仓库主分支**只做 SIL（软件在环）**，HIL/REAL 在册但 ⏸（`docs/architecture/sim_real_boundary.md`）。
> 本计划书对真机（REAL）给出完整设计，但真机验收单列为 M6，且它前面有一个**必须先解决的
> 环境阻塞项**（§10.1）。
>
> **用户原话映射**：看摄像头图 → §7；很多 skill（定航点 / basic motion / task_runner 基础任务 /
> 对准物体 `_align_to_class` / 自规划自生成可复用基础任务）→ §6、§8；
> 仿真接 API、真机本地小模型（AGX Orin 32G，3B/7B 千问）→ §10。

---

## 0. 一句话总览

在现有控制栈**之上**新增第 7 层 `uv_agent`：**LLM 只做低频（≤0.5 Hz）的任务级决策与技能选择，
确定性控制、视觉伺服、安全收尾全部留在下层**；Agent 永远不写 `/zit6/cmd/setpoint`、
不进入实时控制环。技能层用统一的 `ExecuteSkill` action 把「现有 BasicMotion 11 命令 +
task_runner 44 个任务 + 新增的对准/接近/快照」包成**有类型、有前置检查、有超时、可取消**的
工具；「自己生成可复用基础任务」在 v1 收敛为**受限宏（macro）组合**而非生成代码。

**三条硬约束**（贯穿全文）：

1. **单一运动写者**：`/zit6/cmd/setpoint` 只由 `basic_motion` 写（`docs/interfaces/topic_contract.md` §3）；
   Agent 只能通过 skill action 间接运动。
2. **LLM 不进实时环**：本地 4B VLM 单次决策约 3~6 s（§10.2），而底层控制是 10~200 Hz；
   在 0.3~1 m/s 的艇速下，一次决策期间船会走 1~6 m —— 决策必须**事件驱动 + 单技能在飞 + 有界超时**。
3. **安全回路必须独立**：Agent 崩了、卡了、断网了，船必须能在 ≤1 s 内进入保持/停推状态；
   现状是「Agent 崩溃后任务和动作继续跑」（`docs/agent/research/skills.md` §5.5）。

> **2026-10-20 外部评审后修订（详见 `docs/agent/review_response.md`）**：默认改为
> **混合模式**（FSM/任务脚本为主 + VLM 在 4 个决策门接管），而非全程 LLM；`align_to_class`
> 改用**瞬时下视双目**（不依赖 `/perception/objects` 做细对准）；安全链路打通
> `basic_motion → hw_manager → MCU`；v1 **砍掉在线速度自校准与 Agent 自动生成宏**（宏推迟到 v1.5）；
> 部署改为 JetPack 版本决策树（容器/原生/刷机）。MVP 约 **16~25 人日**（Phase 1~4）。
>
> **实现状态（2026-10-20）**：MVP 已在本机落地并跑通（无 GPU/相机/真实 key）：新包 `uv_agent`、
> `ExecuteSkill`、BasicMotion timeout/hold/estop/heartbeat、`/task/execute`、supervisor、
> `youlong/` episode 落盘；mock / run_task / 在线 HTTP stub / supervisor 失效保护四条 E2E 通过。
> 交付清单、证据命令与缺口见 [`mvp_status.md`](mvp_status.md)。真实在线模型只缺 API key。

---

## 1. 需求与边界

### 1.1 需求条目（来自用户想法）

| # | 用户想要 | 本计划的对应 | 优先级 |
|---|---|---|---|
| R1 | Agent 读取摄像头图像 | 统一图像接入层（仿真 ROS Image / 实机 MJPEG 快照）+ 给 VLM 的降采样/标注 | P0 |
| R2 | 定航点 | `move_to_point` skill（包 BasicMotion SET/WTRAVEL），后续可选 A* 执行器 | P0 |
| R3 | 执行 basic motion | `move_body` / `travel_body` / `hold` / `wait` / 限时速度 skill | P0 |
| R4 | 执行 task_runner 里的基础任务 | `run_task` / `run_macro` skill（包 task_runner 44 任务 + 新增带结果的 action） | P0 |
| R5 | 对准某个物体（`_align_to_class`） | `align_to_class` skill（**重写**为收敛式、基于 `/perception/objects` 的新实现，见 §6.4） | P0 |
| R6 | 自己规划、生成可复用的基础任务 | 受限宏 DSL + 技能库（组合既有技能，不生成可执行代码）+ 任务级规划/重规划 | P1 |
| R7 | 仿真调试接 API | 双后端抽象：仿真/桌面默认云端 OpenAI 兼容 API（带视觉） | P0 |
| R8 | 真机本地模型（AGX Orin 32G） | llama.cpp + **Qwen3.5-9B-Instruct Q4_K_M + mmproj-F16**（2026-10-20 最终，见 §10.2 修订）；4B 仅延迟回退 | P1 |
| R9 | 先出计划书 | 本文档 | ✅ |

### 1.2 非目标（明确不做，防止范围膨胀）

- **不替换** `basic_motion` / `task_runner` / `vision` / `position` 的职责分工；
  不新增第二个 setpoint 写者，不改 PID/混控。
- **不做逐帧 VLM 控制**：不把图像流按 20/30 Hz 灌给模型，不把模型输出直接映射成推力/速度。
- **不做无监督全自主比赛**：v1 默认影子模式 + 显式使能；真机分阶段放权。
- **不在 v1 生成 Python 代码**：自生成技能只允许组合既有技能（§8.3 给出 L2 的门槛）。
- **不在本计划里承诺** `_align_to_class` 现状可用：它没有收敛判据、下视内参过期（§6.4），
  必须先重写再作为技能承诺。

---

## 2. 现状基线（能力盘点）

> 证据都在四份调研里；这里只给结论与"能不能直接用"。

### 2.1 已有能力（可直接复用）

| 能力 | 现状 | 证据 | 对 Agent 的意义 |
|---|---|---|---|
| 运动入口 | `/basic_motion` action，11 种 `cmd_type`，有契约测试 | `workspace_auv/src/uv_control/uv_control/basic_motion.py:BasicMotionNode`；`uv_control/test/test_basic_motion_contract.py` | 技能层的运动原语 |
| 任务层 | task_runner `task_map` **44 个任务** + JSON 列表 + 3 个服务 | `workspace_auv/src/uv_task/uv_task/task_runner.py:TaskRunnerNode.task_map` | 技能层的长流程/竞赛脚本 |
| 感知 | YOLO 4 通道 + `/perception/objects`（10 Hz，odom 系 3D） | `uv_perception/vision.py`、`position.py` | 结构化观测 + 对准目标源 |
| 图像 | 仿真：`/auv/*_cam/stitched`；实机：`vision` 本地 MJPEG `:8090` | `vision.py:VisionNode`、`_MjpegHandler` | **实机没有 ROS 图像话题**（关键） |
| 导航 | `navigator` 只做 A* 规划、只发 `/nav/path`，**无执行器** | `uv_nav/navigator.py:NavigatorNode.navigate_to` | v1 用 SET 直连；A* 执行器列为 P1 |
| 状态 | `/basic_motion/pose_info`、`/zit6/state/*`、`/task/status` | `docs/interfaces/topic_contract.md` §4/§5 | Observation 的文本部分 |
| 测试 | 4 套 347 例全绿；`check_docs_contract.py --check` OK | `workspace_sim/src/uv_sim/test`、`uv_control/test`、`uv_task/test`、`uv_mapping/test` | Agent 加入后只增不减 |

### 2.2 现状缺口（必须先处理，否则 Agent 建立在不牢的地基上）

| # | 缺口 | 影响 | 本计划中的处理 |
|---|---|---|---|
| G1 | **类别表四套不一致**：默认 `.pt` 是 detect 模型且类别顺序与 `position.CLASS_NAMES` 完全不同 | LLM 按 `class_name` 会选错目标；`LineState` 默认恒 false | **P0 前置**：`vision` 发布权威 `model.names`（或统一配置），Agent 不硬编码 class_id（§7.4） |
| G2 | **`_align_to_class` 无收敛判据**：固定 200 轮、每轮 `SET timeout=0.02`、跑满无条件返回 True；单目退化为"位置+0.1 m"假点；下视内参锁死 1280×960（实际 1920×1080） | "对准物体"目前**不可验收** | **P0**：新写 `align_to_class` 技能，基于 `/perception/objects` + 显式收敛/超时（§6.4） |
| G3 | **无上层安全回路**：Agent 崩溃后 task/动作继续跑；唯一自动保护是固件心跳 1 s disarm（SIL 还没有） | 真机上 Agent 死 = 船继续跑 | **P0**：独立 `agent_supervisor` + `basic_motion` hold/estop 服务（§9） |
| G4 | **task 执行无结果**：`/task/exec`、`/task/run` 异步 fire-and-forget；`/task/status` 无逐任务成败 | Agent 无法知道技能成功/失败 | **P0**：task_runner 新增 `/task/execute` action（goal=任务名+params，result=成败）（§11.2） |
| G5 | **实机无 ROS 图像**；`/perception/annotated/*` 无发布者（B5） | 若按"订阅 Image"设计，实机直接落空 | 统一走 MJPEG 快照（§7.1），不填 B5 也能工作 |
| G6 | **无评测集/回放工具**：`uv_recordings/` 空、`datasets/` 不入库 | 无法选模型/回归 | 建 50~200 条真实图像评测集 + mcap bag 回放（§13） |
| G7 | `/perception/objects` 只增不删、重发 START 后旧坐标失效；`PoseInfo` 实测 ~15.6 Hz（B20） | LLM 可能把历史目标当当前目标 | Agent 侧做新鲜度过滤（§7.3），后续加 `age`/清空策略 |
| G8 | `/nav/navigate_to` 只规划不执行 | "让船自己去某点"没有现成实现 | v1 用 `move_to_point`（SET/WTRAVEL）；A* 执行器 P1 |
| G9 | **AGX 环境未知**：仓库无任何 Orin/JetPack 记载，git 有 Foxy/Python 3.8 痕迹，与主分支 Jazzy/24.04 冲突 | 真机可能无法直接 `colcon build` | **P0 阻塞项**，现场确认（§10.1） |
| G10 | 无 LLM 运行时/依赖；`data` 只有仿真训练权重 | 真机部署要从零装 llama.cpp/模型 | 独立二进制/venv，不进系统 Python（§10.4） |
| G11 | **timeout 不可调**：`timeout<=0` 硬编码回退 60 s、无上限；task_runner 仅 `wtravelxy` 暴露；位置类超时**不 hold** | Agent 无法按距离设失败边界；"超时"不等于"停船" | §6.6 timeout 四层改造（参数/距离函数/`hold_on_timeout`/Result code），P0 |

### 2.3 必须记住的语义坑（写进 skill 层，不交给 LLM）

1. **`START` 重写 odom 原点（含 z）**：`SET(x,y,3,0)` = 比 START 时再深 3 m，不是绝对深度；
   重复 START 会移动深度基准（`service_action_contract.md` §2）。
2. **位置类超时不会 hold**：超时后船仍走向最后一条 setpoint —— Agent 的"超时"必须转成
   **cancel**（cancel 会先原地保持再返回）。
3. **`WMOVE`/`WTRAVEL` 的 target 是 odom 绝对目标**，不是偏移；`BMOVE`/`BTRAVEL` 才是机体系偏移。
4. **`axes` 真生效**：只更新列出的轴，其余沿用上一目标；对 BMOVE/BTRAVEL 不参与。
5. **`/task/exec` 只在 `debug_mode:=true` 可用**；非 debug 的 task_runner 启动会**自动跑 tasks.json**。
6. **`/task/run` 的 `task_name` 只有绝对路径生效**，相对路径会被忽略并替换成默认任务文件。
7. `STAY` 也要求 `target` 长度 ≥4（填 4 个 0），否则 abort。
8. `/task/status` 代码实际是 **2 Hz**（文档写 1 Hz），且只有 IDLE/RUNNING/PAUSED，**没有 DONE/ERROR**。

---

## 3. 总体架构

### 3.1 分层与数据流

```
 ┌────────────────────────────── uv_agent（新增，workspace_auv） ─────────────────────────────┐
 │                                                                                            │
 │  agent_node（LLM 决策，≤0.5 Hz）                                                           │
 │    ├─ 双后端：云端 OpenAI 兼容 API ／ 本地 llama-server（只换 base_url/model）              │
 │    ├─ observation 构建：图像（MJPEG 快照）+ 结构化 JSON（位姿/状态/检测/物体/任务进度）     │
 │    ├─ 决策协议：严格 JSON → 校验 → 单技能在飞 → 等结果 → 再决策                            │
 │    └─ 决策日志：decisions.jsonl（可复盘）                                                  │
 │                                                                                            │
 │  skill_server（技能执行，Action Server /skill/execute）                                    │
 │    ├─ 原语：move_to_point / move_body / nudge_body / hold / wait（速度命令不对 LLM 暴露）     │
 │    ├─ 复用：run_task（→ task_runner 新 action）、run_macro（宏引擎）                       │
 │    ├─ 新增视觉：align_to_class / approach_object / get_snapshot                            │
 │    └─ 前置检查、参数上限、单一在飞、超时→cancel、结果/反馈                                 │
 │                                                                                            │
 │  agent_supervisor（独立进程，看门狗）                                                       │
 │    └─ agent 心跳丢失 >1.5 s → 取消技能 + basic_motion hold/estop + 锁存急停                │
 └───────────────┬────────────────────────────────────────────────────────────────────────────┘
                 │ /skill/execute (uv_msgs/action/ExecuteSkill)
                 ▼
 ┌───────────────┴───────────────┐        ┌─────────────────────────────────────────────┐
 │ /basic_motion (existing)      │        │ task_runner（existing + 新增 /task/execute）│
 │ 唯一 setpoint 写者、11 命令   │        │ 44 任务、JSON 列表、竞赛脚本                │
 └───────────────┬───────────────┘        └───────────────────┬─────────────────────────┘
                 │ /zit6/cmd/setpoint                          │（内部仍用 BasicMotion）
                 ▼                                            ▼
           MCU（SIL: mcu_sim / REAL: STM32 固件）
```

**两类部署形态**（同一套代码，只换参数/launch）：

| 形态 | 图像来源 | LLM 后端 | 运动使能 | 入口 |
|---|---|---|---|---|
| 仿真调试 | 仿真 ROS Image（或同一 MJPEG） | 云端 OpenAI 兼容 API | `actuation_enabled:=true` | `sim_bringup.py` + `enable_llm_agent:=true` |
| 真机 | **只有 MJPEG `:8090`** | 本地 llama-server | 默认 false，显式使能 | `real_bringup.py` + `enable_llm_agent:=true` |

> 预设接入遵守仓库硬规则「**节点定义归各包，系统预设只做编排**」：
> `uv_agent/launch/agent_launch.py` 定义 3 个节点；`sim_bringup.py`/`real_bringup.py`
> 只加 `arg('enable_llm_agent', ...)` + `include(..., when=...)`。
> **不要复用 `enable_agent`**（那是 micro-ROS agent，见 `real_bringup.py`），
> 用 `enable_llm_agent` 避免同名歧义。

### 3.2 为什么是「LLM 当任务层，不当控制器」

- 本地 4B VLM 单次决策 3~6 s（§10.2），底层 BasicMotion/视觉伺服是 10~200 Hz；
  **让 LLM 进控制环等于用 0.2 Hz 的脑子开 10 Hz 的船**。
- 现有栈已经把确定性闭环做完了：BasicMotion 负责到位/保持在 0.1 m/5°，task_runner 负责长流程，
  `position` 负责 3D 定位，`follow_line` 负责巡线。Agent 的增量价值在**语义级判断**
  （现在该干什么、选哪个类别/扇区、失败后怎么换策略），而不是替代它们。
- 因此本计划的 Agent 是 **mission executive / supervisor**：看图像与状态 → 选技能 → 传有界参数 →
  等结果 → 复盘/重规划。
- **评审后修订（默认 `mode=hybrid`）**：比赛主流程用确定性任务脚本/FSM（阶段序列、超时、重试），
  VLM 只在 4 个决策门被唤醒：状态转移判决、目标选择、视觉失锁恢复、动作失败/异常判断。
  `mode=llm_driven`（每步问 LLM）保留给调试/研究。理由：SAUVC 流程 80% 固定，4B 每步推理既慢
  又引入幻觉；混合模式把成功率下限锁在传统控制栈之上。

---

## 4. 关键设计决策（D1~D12）

> 每条给出「决定 / 理由 / 替代方案与代价」。后续实现若偏离，必须改本节。

**D1 LLM 不进实时环，采用事件驱动主循环（≤0.5 Hz）。**
理由：VLM 延迟与艇速的乘积（§0 约束 2）。替代：流式每帧 VLM —— 延迟与算力都不可行。

**D2 唯一运动写者不变；Agent 只调 skill action。**
理由：`/zit6/cmd/setpoint` 的单写者/收尾/抢占语义是控制栈的核心保障（`basic_motion.py:request_shutdown`）。
替代：Agent 直发 BasicMotion 原语 —— 会把"绝对/相对/axes/START"语义直接暴露给 LLM，出错概率高
（`docs/agent/research/skills.md` §2）。v1 统一由 `skill_server` 持有 BasicMotion 客户端与参数校验。

**D3 技能层用统一 `ExecuteSkill` action（goal=技能名+JSON 参数，result=成败+data_json，feedback=状态/进度）。**
理由：`/task/exec` 是异步无结果（G4），不能作为 Agent 的"手"；action 支持 cancel/feedback，
且一个 server 串行执行天然满足"单技能在飞"。
替代：service + 轮询状态 —— 结果不可判定；直接 topic —— 无请求/响应语义。

**D4 复用优先：v1 技能 = BasicMotion 原语 + task_runner 任务包装 + 3 个新视觉技能。**
理由：44 个任务里已经沉淀了竞赛流程与参数；重写是双份维护。
新增：`align_to_class`、`approach_object`、`get_snapshot`（观测默认自动，此技能用于"主动多看一眼"）。

**D5 跨模式统一图像接口 = MJPEG 快照（`http://127.0.0.1:8090/front[_annotated]`）。**
理由：实机**没有任何 ROS 图像话题**，MJPEG 是唯一两条路都能用的路径；
仿真下 `vision` 同样起 MJPEG（`enable_gortc` 默认 true），同一代码路径。
替代：给 `vision` 加节流 Image publisher（新接口 + DDS 大图成本）；v1 不做，列为 P2。

**D6 双后端 = OpenAI Chat Completions 抽象，只换 `base_url/model/api_key`。**
理由：云端（DeepSeek/DashScope/OpenAI）与本地（llama-server/Ollama/vLLM）都兼容
（`docs/agent/research/deployment.md` §6.3/§10）。不发明私有协议。
**不依赖原生 function calling 作为唯一路径**：3B/4B 的 tool call 不稳定；主路径是
"严格 JSON + 语法约束（本地 GBNF/JSON schema）+ 解析失败修复一次 + 白名单校验"。

**D7 决策协议：每步一个 JSON 动作，单技能在飞，结果回到下一轮 observation。**
理由：小模型长上下文/多步规划能力弱；把"决策"缩小成"选一个技能 + 填有界参数"最稳。
禁止开环连续发多步（每一步都要看到最新姿态与技能结果）。

**D8 自生成技能 v1 = 受限宏（JSON），不生成代码。**
理由：安全、可校验、可回放、可人工审批；LLM 只组合已验证过的技能（§8）。
替代：LLM 写 Python 技能插件 —— 可执行代码 + ROS 写权限 + 无测试，风险不可接受（v2 再议）。

**D9 安全：独立 supervisor + basic_motion hold/estop + 默认影子模式/显式使能。**
理由：Agent 崩溃后船会继续跑（G3）；固件心跳保护只覆盖 `hw_manager` 死，不覆盖 Agent 死。
**Supervisor 不写 setpoint**：它调 `basic_motion` 新增的 hold/estop 服务，保持单写者。

**D10 包边界：`uv_agent` 放 `workspace_auv/src/`，不依赖任何仿真包（不变式 I6）。**
理由：Agent 是上层应用，SIL/REAL 共用；`workspace_sim` 只是 overlay。
`test_launch_contract.py` 用 AST 扫 `workspace_auv/src/**/*.py` 禁止 `import uv_sim`，
新包必须通过。图像源差异用 `camera_source`/`sim_mode` 参数表达，不 import 仿真包。

**D11 模型：真机首发 Qwen3.5-9B-Instruct Q4_K_M + mmproj-F16（llama.cpp）；仿真在线用同款 9B。**
（2026-10-20 晚修订，取代原「Qwen3-VL-4B 首发」；理由与证据见 §10.2 修订块与
`docs/agent/research/deployment.md` §0。）
理由：32 GB 统一内存对 9B Q4 全栈（≈8 GB）仍宽裕；当前可核实的在线 Qwen3.5 最小托管就是 9B，
本地也选 9B 才能满足「在线智能程度 ≤ 实机」并做到同款同规模。4B 仅作延迟回退（回退时在线同步换 4B）；
35B-A3B/27B 不进入仿真闭环（在线更强，违反约束；32 GB 上也只剩很小余量）。
**用户约束「在线不能比实机聪明」优先于「在线越强越好」。**

**D12 当前阶段 SIL-only：REAL 只做设计与静态核查，验收分阶段在 SIL 完成后单列。**
理由：仓库当前范围决定（`sim_real_boundary.md` §4）；AGX 环境冲突未解决（G9）。
本计划的 M0~M5 可在 SIL 验收；M6 真机验收需硬件与场地。

---

## 5. Agent 主循环与决策协议

### 5.1 状态机

```
INIT ──(等 basic_motion / pose / 图像 / action server)──▶ READY
READY ──(收到 mission / /agent/start)──▶ OBSERVE
OBSERVE ──(构建 observation)──▶ DECIDE
DECIDE ──(LLM 输出合法动作)──▶ EXECUTE ──(技能结束/超时/取消)──▶ OBSERVE
DECIDE ──(输出 finish / mission 完成)──▶ DONE
任意状态 ──(/agent/estop 或看门狗)──▶ ESTOP（锁存；仅 /agent/resume 恢复）
任意状态 ──(后端超时/连续非法输出/前置检查失败)──▶ SAFE_HOLD（保持 + 告警，等人工/重试）
```

- `READY` 之前**不发任何运动**；首次 `START` 只由 mission 开头的 `start` skill 发一次，
  Agent 自己记录 `origin_*`。
- `OBSERVE` 只在"需要决策"时执行：技能结束后、技能失败后、mission 开始时、外部事件
  （检测到目标、`/task/status` 变化）时；**不做固定高频轮询**。
- 每轮决策与执行全过程落 `decisions.jsonl`（§9.4）。

### 5.2 Observation（给 LLM 的输入）

**文本部分**（JSON，字段名稳定，便于小模型学习）：

```jsonc
{
  "t": 1712345678.123,
  "mission": {"id": "sauvc_run1", "step": 3, "goal": "把船带到门后并巡线", "plan": ["...", "..."]},
  "pose": {"x": 1.2, "y": -0.4, "z": 1.0, "roll": 0.0, "pitch": 0.0, "yaw": -12.0,
           "origin": [10.0, 20.0, 6.9, 15.0], "stamp_age_s": 0.12, "valid": true},
  "velocity": {"vx": 0.12, "vy": 0.01, "vz": 0.0, "vyaw": 2.0},
  "mcu": {"armed": true, "control_level": 1, "navigation_ready": true,
          "battery_v": 16.2, "error_flags": 0},
  "task": {"status": 1, "index": 3, "total": 9, "name": "follow_line"},
  "objects": [{"class": "triangle", "class_id": 7, "instance": 0,
               "world": [2.1, -1.4, 2.0], "confidence": 0.83, "num_obs": 14, "age_s": 0.4}],
  "detections_summary": {"front_left": [{"class": "start", "conf": 0.91, "bbox": [0.4,0.3,0.6,0.7]}],
                          "down_left": []},
  "line": {"down_left": {"detected": false, "center_error": 0.0}},
  "aruco_ids": [3],
  "last_skill": {"name": "move_to_point", "ok": true, "message": "", "elapsed_s": 6.4},
  "safety": {"estop": false, "actuation_enabled": true, "limits": {"max_depth_m": 5.0}}
}
```

**图像部分**（多模态，最多 2 张）：

- 主图：前视 `front_annotated`（带 YOLO 框 + 类别 ID）；辅助图：下视 `down`（需要精确对准/巡线时）。
- 预处理：缩小到长边 640~960、JPEG q85、base64；**不把原图 BGR 塞进 DDS**（RELIABLE 大图会积压）。
- 决策频率 ≤0.5 Hz；只在需要时取最新一帧（MJPEG 是"取当前帧"语义，不是流式）。

### 5.3 动作（LLM 输出）协议

**输出格式（严格，模型只允许两种之一）**：

```jsonc
// 1) 调用技能
{"thought": "≤40 字理由", "skill": "move_to_point", "params": {"x": 3.0, "y": 0.5, "z": 1.0, "yaw": 0.0}}
// 2) 结束 mission
{"thought": "已完成", "final": {"status": "success", "report": "到达门后并完成巡线"}}
```

**校验四层**（任何一层失败都**不发运动**）：

1. **JSON 解析**：只取第一个平衡的 JSON 对象；失败 → 带错误信息重试 1 次 → 仍失败 → `SAFE_HOLD`。
2. **Schema**：字段名/类型/必填；`skill` 必须在技能目录白名单内；`params` 必须匹配该技能的 schema。
3. **参数语义**：数值范围、单位（米/度）、坐标系（odom 绝对 vs 机体系偏移）、时长上限、
   深度/围栏约束（§9.2）。
4. **运行前置**：位姿新鲜、已 START、`armed`（真机）、无 error_flags、无其他技能在飞。

**失败与重试策略**（Agent 层，不交给 LLM 自由发挥）：

| 情况 | 策略 |
|---|---|
| 技能返回 `success=false`（timeout/cancelled/failed） | 结果进下一轮 observation；同类失败连续 ≤2 次则换策略或 `finish` 失败 |
| 后端超时/不可用 | 单次重试（本地不重试）；仍失败 → `SAFE_HOLD` |
| 连续 3 轮非法输出 | `SAFE_HOLD` + 告警，等 `/agent/resume` |
| 前置检查失败 | 立即返回结构化错误，**不发运动** |
| `/agent/estop` / 看门狗 | 锁存，心跳/日志记录；人工 `/agent/resume` 后才能继续 |

### 5.4 时间预算（决定"多久看一次"）

| 项 | 目标 | 依据 |
|---|---|---|
| Agent 决策周期 | 2~6 s（本地 4B） | `deployment.md` §5.5 |
| 单技能超时 | 由技能定义（30~180 s），**LLM 不得自定义超时** | 技能表 §6.3 |
| 决策期间允许位移 | ≤ 2 m（约 0.3~1 m/s × 2~6 s） | `deployment.md` §5.6（艇速未量化，先按此假设） |
| 图像 token | 300~1200（640~960 长边） | `deployment.md` §5.1 |
| 输出 token | ≤128 | 同上 |

---

## 6. 技能层设计

### 6.1 统一 Skill Action（新增 `uv_msgs/action/ExecuteSkill.action`）

```text
# Goal
string skill_name        # 见 §6.3；snake_case
string params_json       # 该技能的参数 JSON（schema 由技能注册表给出）
float32 timeout          # 秒；<=0 用技能默认上限；LLM 不可覆盖

---
# Result
bool success
string message           # ""=成功 | "timeout" | "cancelled" | "not_ready"
                         # | "rejected" | "failed:<原因>"
string data_json         # 技能返回（最终位姿/物体坐标/耗时/macro 步骤结果…）

---
# Feedback
float32 progress         # 0..1；未知 -1
string state             # planning | moving | aligning | acting | holding
string detail_json       # 调试/观测（可选）
```

**服务端语义（`/skill/execute`）**：

- **串行**：一个 server 同一时刻只执行一个技能；新 goal 在旧技能未结束时被 **reject**（`"busy"`），
  不做抢占（抢占是 BasicMotion 层的能力，不在技能层制造第二套语义）。
- **可取消**：goal cancel → 取消底层 BasicMotion goal（触发 hold）→ 清理状态 → 返回 `cancelled`。
- **超时即 cancel**：到 timeouts 后先 cancel 底层 goal，再返回 `timeout`（**不依赖** BasicMotion 的
  `motion timeout`，因为位置类超时不停船）。
- **前置检查**：见 §6.5；失败返回 `not_ready`/`rejected`，不执行任何运动。
- **单技能在飞**：技能层互斥 + Agent 层 1 个动作/轮，两层都保证。

> 为什么不用"一个技能一个 action type"：数量会膨胀到十几个，且 LLM 侧仍要 schema；
> 统一 action + JSON params + 服务端 schema 校验，新增技能不需要新 msg。
> `task_runner` 的新 `/task/execute` **复用同一个 action 类型**（`skill_name` 解释为 task_map 名），
> 与仓库已有的「同一 `RunTask` srv 被两个服务端复用」是同一模式（`service_action_contract.md` §1）。

### 6.2 技能实现分层

| 层 | 技能 | 实现 |
|---|---|---|
| 原语（直接 BasicMotion） | `move_to_point`、`move_body`、`nudge_body`、`hold`、`wait`（`go_to/travel_to/travel_body/velocity_timed` 仅保留为内部/人工接口） | `skill_server` 内 ActionClient + 参数归一化 |
| 复用（task_runner） | `run_task`、`run_macro` | 新 `/task/execute` action（带结果）；宏由技能层展开 |
| 视觉闭环（新增） | `align_to_class`、`approach_object`、`get_snapshot` | 新实现（§6.4），基于 `/perception/objects` + 下视检测 |
| 竞赛脚本（整段调用） | `follow_line`、`arrow_surface`、`release_sampler` | `run_task` 包装；参数表以 `task_runner.py:task_map` 为准 |
| 执行器 | `drop_beacon`、`take_water_sample`、`get_sample` | `run_task` 包装；标注"动作已下发，无物理回执" |

### 6.3 v1 技能清单（给 LLM 的工具目录）

| skill | params（有界） | 底层 | 默认超时 | 可中断 | 现状 |
|---|---|---|---|---|---|
| `start` | `{}` | BasicMotion START | 10 s | — | 复用 |
| `move_to_point` | `{x,y,z,yaw?,mode:"auto"/"direct"/"straight"}`（odom 绝对；auto: <1.5 m 走 SET，否则 WTRAVEL） | SET 或 WTRAVEL | 60 s（按距离算） | ✅ | 复用（由 go_to/travel_to 合并，减少 4B 选择负担） |
| `move_body` | `{dx,dy,dz,dyaw}`（机体系偏移，米/度） | BMOVE | 60 s | ✅ | 复用 |
| `nudge_body` | `{dx,dy,dz,dyaw}`，单次位移 ≤0.5 m、转角 ≤30°（替代原 `velocity_timed` 暴露） | BMOVE（闭环到位） | 20 s | ✅ | 复用（限制） |
| `hold` | `{}` | STAY | 即回 | — | 复用 |
| `wait` | `{duration_s}`（≤30） | task `wait`/本地 | duration+2 s | ❌ | 复用 |
| `run_task` | `{name, params}`（仅 task_map 名；白名单） | task_runner `/task/execute` | 由任务给 | 部分 | **需新增 action** |
| `run_macro` | `{name, args}` | 宏引擎 → `run_task`/原语 | 由宏给 | ✅ | **需新增** |
| `align_to_class` | `{class, instance?, target_distance_m?}` | 新实现（§6.4） | 30 s | ✅ | **需新增** |
| `approach_object` | `{class, target_distance_m?}` | 新实现（`/perception/objects` + SET） | 30 s | ✅ | **需新增** |
| `get_snapshot` | `{camera:"front"/"down", annotated?}` | MJPEG 快照 | 3 s | — | 供"主动多看一眼" |
| `follow_line` | `{timeout, triangle_class_id, square_class_id, forward_step, ...}` | task_runner | ≤180 s | 部分 | 复用（竞赛） |
| `arrow_surface` | `{view_yaw, sector_x, sector_y, ...}` | task_runner | ≤120 s | 部分 | 复用（竞赛） |
| `release_sampler` | `{align_yaw, start_class_id, approach_z, ...}` | task_runner | ≤120 s | 部分 | 复用（竞赛） |
| `drop_beacon` / `take_water_sample` / `get_sample` | 对应参数 | task_runner | 5 s | — | 复用（无回执） |

> 表中「默认超时」是**起始值/上限**，不是硬编码：运行时由 `uv_agent/timeout.py:estimate_timeout()`
> 按当前位姿、目标距离/角度与配置中的**保守速度常数**计算（§6.6.3；v1 不做在线自校准），LLM 不参与 timeout 选择。
>
> **不直接暴露给 LLM 的**：`WFORCE`/`BFORCE`（绕过位置环，危险）、`START`（只在 mission 开头，
> 由 Agent 框架调用而非 LLM 决策）、`/nav/navigate_to`（只规划不执行）、`/zit6/cmd/*` 任何直发；
> **原 `velocity_timed`（速度命令）也不暴露给 LLM**——模型对水阻/惯性没有直觉，改用定长闭环
> `nudge_body`；速度命令仅保留为人工/调试接口。
>
> **评审后调整**：LLM 工具目录收敛为 `start / move_to_point / move_body / nudge_body / hold / wait /
> run_task / run_macro / align_to_class / approach_object / get_snapshot` + 竞赛脚本；
> `go_to/travel_to/travel_body` 作为内部/人工接口保留。LLM 侧用 **tagged union + Pydantic**
> 按 `skill_name` 做二次类型/范围校验（不允许自由拼 params 字符串）。

### 6.4 `align_to_class` 的重写（P0）

**为什么不直接用 `_align_to_class`**（`task_runner.py:_align_to_class`）：

- 只看下视检测，自己用 2-ray 交会（不读 `/perception/objects`），单目时用"机器人位置 + 0.1 m"假点；
- **固定 200 轮、无收敛判据**，跑满无条件返回 True；每轮 `SET timeout=0.02` 会触发大量
  `motion timeout`（不 hold），耗时约 10~25 s，日志刷屏；
- 下视内参锁死 1280×960（`arrow_surfacer.py:_DOWN_*`），实际下视单目是 1920×1080
  （`position.py:CAM_PARAMS`）→ 三角化几何没有依据；
- 不支持指定同类多实例中的哪一个。

**评审后修订（2026-10-20）**：原方案「从 `/perception/objects` 取目标坐标再 SET」被否——
该话题是多帧单目射线交会 + odom 系 + 无 TTL，**悬停微调时没有视差、odom 会漂**，把"视觉伺服对准"
做成"向历史 odom 坐标打点"，对不准真实物体。改为**瞬时下视双目 2-ray 交会**（与
`task_runner._triangulate` 同思路），并修三件事：

1. **修内参单一事实源**：下视单目实际是 **1920×1080, hfov 87.19°**（`position.CAM_PARAMS`：
   fx=fy≈1008.4, cx=960, cy=540），而 `task_runner` 从 `arrow_surfacer` 导入的常量仍是
   1280×960（fx≈672）。修法：把下视几何收敛到**一处**（`position.CAM_PARAMS` 或共享
   `camera_geometry` 模块），`align` 与 `arrow_surfacer`/`line_follower` 引用同一份；
   加测试对拍，禁止再出现第二份硬编码。
2. **用同一时刻的左右目帧 + 时间戳对齐位姿**建两条射线，取公垂线中点/最小二乘；
   不做"单目 + 0.1 m 假点"的退化（单目时直接返回失败，让步给搜索/接近技能）。
3. **闭环 + 收敛/失锁退出**（5~10 Hz，最多 20 s）：

```
align_to_class(class, instance?, target_distance_m?):
  每 tick (≈5~10 Hz):
    1. 取最新 down_left/down_right 检测（age ≤0.3 s）与位姿（age ≤0.5 s）
    2. 双目都有该类 → 瞬时 2-ray 交会得到物体 (x,y,z)_odom
       只有单目 → 失败退出（不编造位置）
    3. 计算相对偏移 (dx,dy) = 物体 xy − 当前 xy（可扣 target_distance 提前量）
       body 偏移 = R(-yaw) · (dx,dy)，限幅 ≤0.1 m/step
    4. 发一次小幅 SET(axes=xy)（或 BMOVE 小步），timeout=0.2~0.3 s
    5. 收敛判据（满足任一）：
         · 物体中心像素距图像中心 < 8% 画幅宽
         · 水平偏移 < 0.15 m 且连续 3 tick 稳定（变化 <0.03 m）
         · target_distance 模式：|深度 − target_distance| < 0.15 m
       连续丢失目标 >1.5 s → cancel + 返回失败，绝不盲跑
  返回 {final_offset_m, final_distance_m, iterations, reason}
```

- `/perception/objects` 仍可用于**粗接近**（`approach_object`）与全局搜索，不用于细对准。
- 实现位置：**新 `align_class` task_runner handler**（复用现有 `_stereo_pair`/`_triangulate` 的
  数据通路，修内参 + 重写控制/收敛），经 `/task/execute` 暴露；skill_server 只做参数归一化
  与前置检查。这样避免在 uv_agent 里复制相机几何。
- 验收（GPU SIL）：对准后与物体真实 odom 距离 ≤0.3 m（场景真值可解析 `.scn` 或人工标注），
  失败率可统计；全部失败必须可解释（无双目/失锁/超时/收敛）；**不允许返回假成功**。
- 竞赛旧流程继续用旧 `_align_to_class` 直到新任务在 GPU SIL 验收，二者并存、不互相改。

### 6.5 技能前置检查（统一在 skill_server）

1. 位姿有效且 `PoseInfo`/`/zit6/state/pos` 新鲜（≤0.5 s；B20 下 ~15.6 Hz 也满足）。
2. `basic_motion` 已 START（由 Agent 在 mission 开始记录 `origin_valid`）。
3. 真机：`/zit6/state/status.is_armed == true`、`navigation_ready == true`、`error_flags == 0`。
4. 无其他运动技能在飞（`skill_server` 互斥）；`task_runner` 不在跑任务列表（`/task/status != RUNNING`）。
5. `actuation_enabled == true`（影子模式下只允许 `get_snapshot`/`hold` 之类的无运动动作）。

### 6.6 面向 Agent 的 BasicMotion / task_runner 改造建议

> 用户明确要求：**把 timeout 彻底暴露出来**，并给出「移动任务 timeout = 距离的函数」这类设定建议。
> 本节是完整设计；实现按 §6.6.5 的顺序拆进 M1/M2。

#### 6.6.1 现状：timeout 在哪一层、超时后发生什么

代码事实：`basic_motion.py:_execute_command`、`_wait_reached`、`_step_move_world`、`_travel_world`；
`task_runner.py:_send_action_goal` 与各 `_task_*` handler。

| 命令族 | 执行路径 | `timeout` 的用途 | 超时后行为 | 备注 |
|---|---|---|---|---|
| `SET` | `set_world` + `_wait_reached` | 整体到位等待上限 | abort，**不 hold**；MCU 继续走最后 setpoint | 容差 0.1 m / 5°；轮询 0.1 s |
| `WMOVE`/`BMOVE` | `_step_move_world`（步进） | 整条步进命令总预算 | abort，**不 hold**；船停在"最后一步"的目标附近 | 步长 `STEP_X=0.6`/`STEP_Y=0.4`/`STEP_PERIOD=0.2` |
| `WTRAVEL`/`BTRAVEL` | `_travel_world`：转向 + 前进 | **两阶段共用同一个 timeout** | 同 WMOVE；若第一段用光预算，第二段立即失败 | 计算 timeout 时必须把转向时间算进去 |
| `WVELOCITY`/`BVELOCITY`/`W/BFORCE` | `duration` 保持 | 仅作 `duration` 的回退（`duration>timeout>10s`） | 到时/取消/抢占 → 自动 hold | 不建议把 force 暴露给 LLM |
| `START`/`STAY` | 立即返回 | 无意义 | — | STAY 也要 4 元 target |

其它事实：

- `timeout <= 0` 时硬编码回退 **60 s**（`_execute_command`），没有 ROS 参数、没有上限钳制；
- `STEP_*`/`TOL_*`/`DEFAULT_DURATION` 都是模块常量，**改要重编译**，不能按任务调；
- `task_runner` 只有 `wtravelxy` 暴露 timeout（兼容旧名 `time_out`），其余 handler 用硬编码
  （15/60/120 s，见 `docs/agent/research/skills.md` §3.4）；调用方无法按距离/海况调整；
- **位置类超时不停船**：Agent 若把"等待超时"当停船，会在超时后继续漂/走（§2.3）；
- 客户端的"超时"和 BasicMotion 的 `timeout` 不是一回事：前者是 Agent 自己的 deadline，
  后者是服务端的到位等待上限。

#### 6.6.2 「彻底暴露 timeout」的四层设计

1. **BasicMotion（服务端语义层）**
   - 新增 ROS 参数 `default_timeout_s`（默认 60）、`max_timeout_s`（默认 180）；
     有效值 = `clamp(req.timeout > 0 ? req.timeout : default_timeout_s, 1.0, max_timeout_s)`，
     并在日志里打印原始值/生效值（现在只有硬编码 60）。
   - 新增 Goal 字段 `hold_on_timeout`（追加字段，默认 `false` = 现行为；需全量重建 `uv_msgs`）：
     `true` 时超时先 `_hold_current_position()` 再 abort，result.message = `"motion timeout (held)"`。
     这是 Agent 最需要的语义（超时即停），同时不破坏现有 task_runner 行为。
   - 新增 Result 字段：`uint8 code`（OK/TIMEOUT/CANCELLED/SUPERSEDED/NOT_READY/REJECTED/INVALID/INTERNAL）、
     `float32 elapsed_s`、`float32[] final_pose`（`[x,y,z,yaw]`，成功=目标，失败=当前位置）。
     Agent 不再解析字符串 message。
   - Feedback 增加 `elapsed_s`、`eta_s`（按最近实测速度估，未知 -1）、`target_active[4]`
     （`axes` 融合后的实际目标），便于 Agent 判断"还有多久/在追什么"。
   - `PoseInfo` 增加 `bool origin_valid`（或 START 的 result 返回 origin），Agent 不再靠猜。
2. **task_runner（任务层）**
   - 所有运动 handler 统一接受参数 `timeout_s`（兼容 `timeout`/旧 `time_out`），转发给
     `_send_action_goal`；缺省时由下面的估值函数算，而不是硬编码。
   - `run_task` 的任务级 timeout 也走同一套（作为总上限），并校验 `timeout_s` 范围。
   - 任务参数做 schema 校验（必填/类型/范围），生成式任务在 `/task/execute` 之前先 dry-run 校验
     （P1，见 §11.2）。
3. **skill_server（唯一计算点）**
   - 根据"当前位姿 + 目标 + 命令 + 配置速度常数"算 timeout（§6.6.3），写进 goal；
     **LLM 不填 timeout**（prompt 里没有这个参数，也不能覆盖）。
   - goal 结束后把 `estimate/actual/结果码` 落进 `decisions.jsonl`，用于离线分析与复盘。
4. **Agent/监控层**
   - 客户端 watchdog deadline = `T + margin`（1~2 s）；到期先 `cancel`（触发 BasicMotion 的 hold），
     在 `hold_on_timeout` 落地前再补一条 `STAY`/hold 服务，确保"超时即停"。
   - 超时**不盲目重试**：结果码/原因进下一轮 observation，由 Agent 决定重试（最多 1 次，timeout×1.5
     且不超过 `max_timeout_s`）或换策略。

#### 6.6.3 timeout 的距离函数（推荐公式）

**原则**：timeout 是**失败边界**，不是调度目标。宁松勿紧——松了只是恢复慢，紧了会在中途
abort + 原地保持（位置类超时甚至不停），对任务更糟。

```text
# uv_agent/timeout.py:estimate_timeout()  —— v1 静态公式，不做在线自校准
输入：cmd_type, 当前 odom 位姿 p, 目标 t, axes, 配置 cfg

active = active_axes(cmd_type, axes)                  # BMOVE/BTRAVEL 全轴生效
d_xy  = hypot(t.x-p.x, t.y-p.y)  if x/y 在 active 中 else 0
d_z   = abs(t.z-p.z)             if z   在 active 中 else 0
d_yaw = |wrap_deg(t.yaw-p.yaw)|  if rz  在 active 中 else 0

t_lin  = max(d_xy / v_xy, d_z / v_z)                  # 位置环同时收敛，取大者
t_step = ceil(d_xy / step_eff_m) * step_period_s      # 仅步进类；只是时间下界

if cmd in (WTRAVEL, BTRAVEL):
    # 代码事实：dist>0.01 m 时 WTRAVEL 忽略 target yaw，
    # 第一阶段转向 bearing = atan2(Δy, Δx)，第二阶段沿 body-x 走；
    # 只有 dist≤0.01 m 才应用目标 yaw。这里按真实语义算，别算成"转过去再转回来"。
    bearing = atan2(t.y-p.y, t.x-p.x)
    if d_xy > 0.01:
        t_turn = |wrap_deg(bearing - p.yaw)| / omega_yaw
    else:
        t_turn = |wrap_deg(t.yaw - p.yaw)| / omega_yaw
    t_motion = t_turn + max(t_lin, t_step)
else:
    t_motion = max(t_lin, d_yaw / omega_yaw, t_step)

T = clamp(ceil(overhead_s + k_safety * t_motion) * timeout_scale,
          min_timeout_s, max_timeout_s)
```

**默认参数**（写在 `uv_agent/config/safety_limits.yaml`，允许按现场改；默认值偏保守）：

| 参数 | 默认 | 依据 / 说明 |
|---|---|---|
| `v_xy_mps` | 0.20 | 仓库无艇速实测；调研按 0.3~1 m/s 假设。取更慢的 0.2 让 timeout 偏松；**v1 不自动收紧**，现场按需调 `timeout_scale` |
| `v_z_mps` | 0.12 | 垂向通常更慢；同样待实测 |
| `omega_yaw_dps` | 12.0 | 仿真 yaw 内环限幅 ±45°/s（`sim_pid.yaml`），取 1/3 作保守估计 |
| `step_eff_m` / `step_period_s` | 0.4 / 0.2 | 与 `STEP_X=0.6`/`STEP_Y=0.4`/`STEP_PERIOD=0.2` 对齐；只影响步进时间下界（注意 3 m/s 只是 setpoint 调度上限，不是物理速度） |
| `overhead_s` | **4.5** | 评审后上调：action 往返 + 初始加速 + **最后 0.1 m/5° 静差收敛** + 收尾 |
| `k_safety` | 1.8 | 给水流/负载/定位漂移留余量 |
| `timeout_scale` | 1.0 | v1 唯一的人工调节旋钮（水池有流调 1.2~1.3）；**不做在线 p20 自校准** |
| `min_timeout_s` / `max_timeout_s` | 10 / 120（硬上限 180） | 太短会误杀，太长会拖慢 Agent 恢复 |

**示例**（按上表默认值算；`SET` 类，`ceil` 后 clamp）：

| 场景 | 估算（overhead=4.5、k=1.8） | 建议 timeout |
|---|---|---|
| 平移 0.5 m | 2.5 s → 4.5+4.5=9 s | **10 s**（下限） |
| 平移 1 m | 5 s → 13.5 s | **14 s** |
| 平移 2 m | 10 s → 22.5 s | **23 s** |
| 平移 5 m | 25 s → 49.5 s | **50 s** |
| 平移 10 m | 50 s → 94.5 s | **95 s** |
| 平移 20 m | 100 s → 184.5 s | **120 s**（上限；先检查围栏） |
| 下潜 1 m | 8.3 s → 19.5 s | **20 s** |
| 原地转 90° | 7.5 s → 18 s | **18 s** |
| 原地转 180° | 15 s → 31.5 s | **32 s** |
| 前进 2 m 且目标在背后（WTRAVEL 转向到 bearing 180°） | 15+10 s → 49.5 s | **50 s** |
| `nudge_body` 0.3 m | 1.5 s → 4.5+2.7=7.2 s | **10 s**（下限） |
| `wait` / `STAY` / `START` | 立即 | **10 s**（只覆盖 action 往返） |

> `SET` 若带 yaw（`axes` 含 `rz`），`t_motion` 取 `max(t_lin, t_yaw)`（位置环同时收敛）。
> `WTRAVEL` 的最终 yaw = bearing（代码事实），若任务要求保持指定 yaw，应在技能层补一步 SET。

**v1 不做在线自校准（评审后修订）**：

- 原方案用 p20 实测速度回写 timeout，评审指出两个漏洞：① 短距离运动的耗时主要由
  加减速/容差收敛震荡构成，表观速度极低，会污染长距离分布；② 只允许向"更慢"修正，
  几次逆流/卡顿就会让后续 timeout 全面膨胀，掩盖真正的推进器故障。**采纳，v1 删除**。
- v1 只保留：静态分段公式 + 配置文件 `timeout_scale`（默认 1.0，人工按水池流速调 1.2~1.3）。
- 仍把 `(d_xy,d_z,d_yaw,elapsed,result)` 记录到 `youlong/memory/speed_model.json`，但**只用于
  离线分析/复盘**，不自动反馈到 timeout；v2 若要自校准，必须按距离分段、用鲁棒分位、并加
  "超时率/推进器故障"判别，不能简单 p20。

**长任务/复合任务**：`run_task` 的 timeout 用任务默认表（`wait`: duration+5；`setz`: 60；
`follow_line`: 180；`arrow_surface`: 120；`release_sampler`: 120；`get_sample`/`drop_beacon`: 10），
若任务 params 里显式给了 `timeout_s` 就以它为准；宏的 timeout = 各步估计之和 × 1.1 + 5 s。
**skill_server 发出的所有运动 goal 强制 `hold_on_timeout=true`**；客户端 watchdog = 服务端
timeout + 2 s，仅在服务端未按时返回时兜底 cancel（避免两端同毫秒抢发 hold）。

#### 6.6.4 其它适配 Agent 习惯的接口改动

| # | 改动 | 为什么对 Agent 重要 | 兼容性 | 优先级 |
|---|---|---|---|---|
| 1 | Result 增加 `code/elapsed_s/final_pose` | 结构化判错、知道停在哪、不用解析字符串 | 追加字段；需全量重建，行为默认兼容 | P0 |
| 2 | Goal 增加 `hold_on_timeout` | 位置类超时不停船是 Agent 最大坑 | 新字段默认 false = 旧行为 | P0 |
| 3 | `default_timeout_s` / `max_timeout_s` 参数 + 钳制 | 去掉硬编码，防止 LLM/任务传入离谱超时 | 纯新增 | P0 |
| 4 | Feedback 增加 `elapsed_s/eta_s/target_active` | Agent 判断进度、避免重复/反向命令 | 追加字段；需全量重建 | P1 |
| 5 | `PoseInfo.origin_valid`（或 START 返回 origin） | 没有它 Agent 无法确定 odom 是否有效 | 追加字段；需全量重建 | P1 |
| 6 | task_runner 全 movement handler 暴露 `timeout_s` | 按距离调超时，而不是 60 s 拍脑袋 | 参数可选 | P0 |
| 7 | task_runner 参数 schema 校验 + dry-run | 生成式任务在跑之前就发现参数错误 | 新服务/新校验 | P1 |
| 8 | `_travel_world` 两阶段各自的预算/可配 | 避免转向吃光预算导致前进段直接失败 | 内部改动 + 新参数 | P2 |
| 9 | `goal_callback` 对结构性非法 goal 快速拒绝 | 错误更早返回，不等 execute | 语义小变（需改测试） | P2 |
| 10 | `TOL_*`/`STEP_*` 参数化（带范围校验） | 不同任务调容差/步长；**禁止 LLM 直接改** | 纯新增 | P2 |
| 11 | ~~把位置类超时默认改成 hold~~ | — | ❌ 会破坏现有 task_runner 语义，**不要做**；用新字段 `hold_on_timeout` 代替 | — |

#### 6.6.5 实施顺序与验收

1. 先做 1/2/3/6（P0）：Result 字段 + `hold_on_timeout` + timeout 参数/钳制 + task_runner 转发；
2. 再做 4/5/7（P1）：feedback、origin_valid、schema 校验；
3. 最后做 8/9/10（P2）；
4. 每一层都加测试（§13.2），特别是「超时 → hold」与「timeout 估值的单调性/上下界」。

**兼容性注意**：给 action 追加字段需要**全量重建 `uv_msgs` 及所有依赖包**（`colcon build`），
并同步 `docs/interfaces/service_action_contract.md` 的字段表与契约测试；新字段默认值保证"行为兼容"，
但**二进制跨版本兼容取决于 RMW，不要指望新旧版本节点混跑**——部署时全栈同版本。
`"motion timeout"` 字符串保留作兼容。

---

## 7. 感知/图像接入

### 7.1 统一图像源（`camera.py`）

| 源 | 模式 | 实现 | 备注 |
|---|---|---|---|
| `MjpegSource` | sim + real | `GET http://127.0.0.1:8090/{front,down}[_annotated]`，从 multipart 取最新一帧 | **推荐统一路径**；`enable_gortc:=false` 会连 MJPEG 一起关（`vision.py:_start_mjpeg_server` 在 `if self._enable_gortc` 内） |
| `RosImageSource` | sim only | 订阅 `/auv/{front,down}_cam/stitched`，按 `mid=w//2` 拆 | 仅调试/对比用；大图 RELIABLE，注意积压 |
| `MockSource` | 无 GPU 开发 | 本地图片/录制帧循环 | 用于 L0/L1/L2a（当前沙箱可跑） |

- 统一 `CameraSource.snapshot(camera, annotated=False, timeout=1.0) -> jpeg_bytes`。
- 抓帧失败/超时 → observation 标记 `image_unavailable`，Agent 仍可用结构化状态决策
  （例如只看 YOLO JSON 决定 `hold`/`move_to_point`），不阻塞运动安全。
- 图像缩放/压缩在 Agent 侧做（`max_side_px=960`，JPEG q85）；只缩不重编两次。

### 7.2 给 VLM 的图像策略

- 默认 1 张：**前视图 + Set-of-Mark 编号框**（只画细框 + `[1]/[2]` 编号；类别名/置信度/像素/
  世界坐标全在 observation JSON 里按编号对应）。**不要**给 VLM 传画满 `class_id:conf` 文字的
  annotated 图——缩放到 640 宽后文字糊成马赛克，反而遮挡小目标（评审后修订）。
- 需要精确操作（对准/巡线/投放）时，第二轮加 **下视**（`down` 或 `down_som`）。
- 不允许每轮都传 2 张大图：Qwen3-VL 的 KV 是 144 KB/token，8K 上下文会到 1.18 GB
  （`deployment.md` §4.2），历史里**不保留旧图**，只保留文本摘要。
- **图像新鲜度**：优先用新增的 `vision` 单帧接口 `/snapshot/{front,down}.jpg`
  （响应头带 `X-Frame-Timestamp`，<5 ms），避免 MJPEG 长连接/缓冲导致的旧帧与同步问题；
  MJPEG 作为 fallback。
- **相机冻结 watchdog**：帧时间戳超过 1 s 不更新 → 判相机掉线，中止视觉类技能并上报
  （水下 EMI/掉压导致 USB 相机掉线是已知风险）。
- **颜色/类别冲突规则**：水下红光衰减严重，VLM 对颜色的判断可能失准；prompt 硬规则——当画面
  颜色与 YOLO 的 `class_name` 冲突时，**以 YOLO 为准**（前提：已修权威类别表 §7.4）。
- **VLM 与视觉伺服时间互斥**：`DECIDE`（VLM 推理）时不得有视觉闭环技能在飞；执行
  `follow_line`/`align_to_class` 时不做 VLM 推理，避免 GPU/带宽争抢导致 YOLO 掉帧。

### 7.3 结构化观测与新鲜度

- 物体列表做**新鲜度过滤**：只保留最近一次检测/交会 ≤2 s 的条目（`/perception/objects` 无 `age`
  字段，Agent 侧用订阅时间自维护；后续给 msg 加 `age_s`，P1）。
- `PoseInfo` 无 `frame_id`/`origin_valid`：Agent 自己维护 `origin_valid`（首次 START 成功后置位），
  并检查 `stamp_age_s`。
- 类别名以**权威类别表**为准（§7.4），不读 `position.CLASS_NAMES` 硬编码。
- **START 幂等**：单个 episode 只允许执行一次 START；若强制重发，必须同步清空
  `/perception/objects`、`object_registry.json` 与围栏基准（否则 odom 坐标、记忆和围栏一起偏）。
- 观察里带 `camera_ok`/`pose_age_s`/`objects_age_s`/`mcu_armed`/`pressure_depth_m`；
  任一关键项失效 → LLM 只允许 `hold`/`get_snapshot`，不允许运动技能。

### 7.4 权威类别表（P0 前置）

现状：仓库内 4 套 class_id 语义互不一致（默认 `.pt` detect、`position.CLASS_NAMES`、任务默认值、
`tasks.json`），LLM 按 `class_name` 会张冠李戴（`docs/agent/research/perception.md` §2.3）。

方案（M2 落地）：

1. `vision` 启动时从 `model.names` 生成 `class_id -> name`，发布 `/perception/class_map`
   （`std_msgs/String` JSON 或新 msg），或写一个 `perception_config.yaml` 由 Agent 读取；
   两者选其一，以「单一事实源 + 契约登记」为准。
2. Agent prompt/工具参数只用**该映射**；找不到映射时只用 `class_id`，不猜名字。
3. 部署清单里显式传 `model_path`，并在启动日志/`/perception/class_map` 里可核对。
4. 该接口改动必须同步 `docs/interfaces/topic_contract.md` + `test_node_split.py:EXPECTED_ADDED_ENDPOINTS`。

---

## 8. 自生成可复用基础任务（宏）

> **评审后修订（2026-10-20）**：v1 不在运行期自动生成/持久化宏。分三阶段：
> **v1**：运行时规划 + **静态宏库**（人工编写、参数化、入库到 `config/skills/`；LLM 只能选择/填参）；
> **v1.5**：LLM 可生成 MacroSpec **draft** 到 `youlong/memory/skills/_drafts/`，经 schema 校验 +
> sim 回放 + 人工审阅后，才进入 approved 库（真机只读 approved）；
> **v2**：若线性宏不够，升级为受限 BT（`Sequence/Fallback/RetryUntilSuccessful/Condition`），
> 不自造图灵完备 DSL。理由：线性宏本质≈tasks.json，v1 自动生成+审批工具链对核心任务增益小；
> 但用户"自己规划/复用"的目标保留（运行时规划 + v1.5 持久化）。

### 8.1 设计（v1 = 宏，不是代码）

**MacroSpec（JSON，入库到 `uv_agent/config/skills/*.json`）**：

```jsonc
{
  "name": "align_pipe_then_surface",
  "version": 1,
  "description": "巡线后对准管道并上浮 1 m",
  "params_schema": {"target_class": {"type": "string", "default": "pipe"}},
  "steps": [
    {"skill": "align_to_class", "params": {"class": "$target_class"}, "timeout_s": 25},
    {"skill": "move_body", "params": {"dz": -1.0}, "timeout_s": 30}
  ],
  "provenance": "agent",              // agent | human
  "created_by": "run-2026-10-20-01",
  "tests": ["sim:wuurc_murc_2026_auv#align_pipe"]
}
```

**约束（由校验器强制）**：

- 只允许技能目录中**非破坏性、非 `start`、非速度/推力**的技能（`move_to_point/move_body/nudge_body/
  hold/wait/run_task/align/approach/get_snapshot`；竞赛脚本需显式 allowlist）。
- 最大步数 20、最大嵌套深度 2、禁止循环/递归、禁止重复 `start`、参数必须是有界数值/枚举。
- 每步必须带 `timeout_s`；总超时 ≤180 s。
- 变量只允许 `$param` 替换，不允许表达式/脚本。

**生命周期（按 §8 前言的三阶段）**：

1. v1：宏由人编写/审阅，`provenance="human"`，入 `uv_agent/config/skills/`；LLM 只选择/填参；
2. v1.5：Agent（或人）先成功执行一次序列 → 命中"值得复用"判定 → 生成 MacroSpec **draft**
   （`provenance="agent-draft"`）→ 校验器检查 schema/白名单/参数（离线单测）→ sim 试跑
   （L2a 回放或 L1 无头）→ **人工审阅** → 提升为 approved（`provenance="agent-approved"`）；
3. 真机上 Agent 不得自动创建/启用宏；运行结果写回 `decisions.jsonl`。

### 8.2 任务级规划

- mission 输入：自然语言任务 + 规则/阶段；Agent 可先产出 **plan**（有序技能/宏列表，≥1 步），
  存进 mission 状态；执行时每一步都**重新观察再决策**（可偏离/重规划）。
- 小模型（3B/4B）不建议一次生成长 plan：v1 采用"每步决策 + 3~5 步短期计划"渐进；
  plan 只作为上下文，不作为硬执行序列。
- 失败处理：技能失败 → 下一轮 observation 含失败原因 → LLM 选择重试（≤2）/换技能/finish 失败。

### 8.3 L2（v2+，暂不做）：生成代码型技能

门槛（写在计划里，防止有人"顺手"实现）：

- 生成物必须是**独立进程/沙箱**，只能通过 skill action 调既有能力（不得 import ROS 写接口）；
- 必须过静态检查 + 单测 + SIL 回放；真机需人工逐条审阅；
- 必须有回滚/禁用开关；不得自动进入比赛流程。
- 结论：v1 不实现；没有上述基础设施时，LLM 生成代码 = 直接给船写执行器，风险不可接受。

---

## 9. 安全与失效保护

### 9.1 失效场景（现状，来自调研）

| 场景 | 现状后果 | 危险度 |
|---|---|---|
| Agent 崩溃/卡死，最后动作是 `/task/run` 列表 | task_runner 继续跑完整列表，无人监督 | 高 |
| Agent 崩溃，最后动作是单条 `/task/exec` 或 BasicMotion goal | 该任务/动作执行完；位置类超时**不 hold**，船继续走 | 中~高 |
| Agent 卡但进程在（LLM 超时） | 无任何机制收船 | 高 |
| `basic_motion` 崩溃 | MCU 保持 armed 并执行最后 setpoint（位置继续走/速度无限走） | 高 |
| `hw_manager` 崩溃（REAL） | 1 s 后 MCU disarm + 推力清零（漂航/上浮） | 中 |
| SIL：`basic_motion` 崩溃 | `mcu_sim` 永远 armed，无保护 | 高（仅调试） |

### 9.2 安全设计（必须实现，评审后重排为"四道防线"）

**第一道：底盘级断链保护（评审后新增，最关键）**

- `basic_motion` 新增 `/basic_motion/heartbeat`（10 Hz，`std_msgs/UInt32` 或 liveliness QoS）。
- `hw_manager` 在 armed 状态监控该心跳：**超过 0.5~1.0 s 收不到 → 停发 `/zit6/cmd/agxhbt`**
  （让 MCU 的 1 s 心跳超时自动 disarm + 推力清零），或直接下发 disarm。
- SIL 的 `mcu_sim` 必须实现同样的 1 s 心跳超时 disarm——现在它"永远 armed"，导致 SIL 安全测试
  全是假阳性；没有这个，kill `basic_motion` 的测试没有意义。
- **不能用 `/zit6/cmd/setpoint` 的活跃度当心跳**：`basic_motion` 只在命令时发 setpoint，悬停期间
  完全静默，会把"正常保持"误判为"节点已死"。

**第二道：`agent_supervisor`（ROS 层看门狗）**

- 订阅 `/agent/heartbeat`（2~5 Hz）；丢失 >1.5 s → ① 取消在飞技能；② `/basic_motion/hold`；
  ③ 若位姿失联/超时 → `/basic_motion/estop`；④ 灯/日志标红。
- 提供 `/agent/estop`（锁存）与 `/agent/resume`（显式恢复）；estop 后所有运动技能被拒。
- **不写 `/zit6/cmd/setpoint`**（保持单写者；hold/estop 由 `basic_motion` 实现）。

**第三道：`basic_motion` 服务端收船能力**

- 新增服务（`std_srvs/Trigger`）：`/basic_motion/hold`（取消当前 goal + 发当前位姿 setpoint）、
  `/basic_motion/estop`（推力清零 + 锁存拒绝新 goal）、`/basic_motion/clear_estop`。
- 把"停船"从"客户端 cancel"提升为服务端能力，任何上层崩溃都能被兜底。

**第四道：物理/操作安全（真机 ConOps，评审后新增）**

- **系留绳 + 浮球**：真机调试必须挂凯夫拉安全绳 + 浮球；配**水面物理急停**（拔销断电/断脐带缆），
  不能指望无线遥控——入水 20 cm 即失联。
- **延时启动**：收到 `/agent/enable` 后倒计时 15 s 再 START，供蛙人解缆/游开。
- **mission hard timeout**：全局总倒计时（如 5 min），到时无论状态如何强制 estop + 上浮。
- **绝对深度硬限**：直接用压力计换算深度（不信任 odom），超过 `max_abs_depth`（如 3.5 m）
  立即 `/basic_motion/estop`。
- **EMI/掉压/相机掉线**：相机帧时间戳 watchdog（>1 s 冻结 → 中止视觉技能）；电压/欠压监控；
  电源与电容设计列入硬件检查清单。

**参数与围栏限制（skill_server 强制，LLM 无法绕过）**

- 位移上限：单次 `move_body`/`move_to_point` 距离 ≤ 5 m；`nudge_body` ≤0.5 m/≤30°；
- 深度：相对 START 的 z ∈ [−1, max_depth_m]（默认 5 m），并按 `origin_z` 算绝对深度上限；
  另外独立检查压力计绝对深度；
- 围栏：odom 平面矩形（默认 ±15 m，由任务配置覆盖）；越界目标直接被拒；
- 角度/时长上限；不允许 `WFORCE`/`BFORCE`。

**其它硬规则**

1. **使能门**：`actuation_enabled` 默认 false；真机需 `/agent/enable` 才允许运动技能；
   启动默认影子模式（只决策、只日志、不动船）。
2. **START 幂等**：单个 episode 只允许一次 START；强制重发必须同步清空 `/perception/objects`、
   `object_registry.json`、围栏基准。
3. **运动所有权**：skill_server 与 task_runner 同一时刻只能有一个运动生产者（见 §6.6/§11.2）。
4. **守则**：单技能在飞、超时即 cancel、每步看最新 observation、不做开环连发。
5. **真机重布防**：MCU 重新 arm 会把当前位姿设为 home offset（固件 `SafetyMonitor.cpp`），
   odom 假设失效 → supervisor/agent 检测 `is_armed` 0→1 跳变，中止技能并重新 START/重规划。

### 9.3 安全验收（SIL 可测，评审后补充）

- `kill -9 agent` → ≤1 s 内到达 hold（位姿不再变化）/estop；位姿/日志可证。
- Agent 卡在 LLM 请求（模拟 30 s 无响应）→ 同上。
- **`kill -9 basic_motion`** → 1 s 内 `mcu_sim` 因心跳超时 disarm、推力归零（需先补 SIL 逻辑）。
- **`kill -9 hw_manager`** → MCU/MCU-sim 心跳超时 disarm。
- skill 超时 → 底层 BasicMotion goal 被 cancel（日志有 `cancelled`）且 `hold_on_timeout` 生效。
- 越界/超深（含压力计绝对深度）/超速参数 → 被拒绝且无运动。
- 连续非法 JSON → `SAFE_HOLD`，不运动。
- **混合控制**：Agent 直连 BasicMotion 移动后，再调 task_runner 任务 → `_cmd_*` 已同步，无回跳。

### 9.4 可观测性（黑匣子）

- `decisions.jsonl`：每轮 `{ts, mission_id, step, backend, model, prompt_tokens, image_tokens,
  latency_ms, observation_digest, llm_output, parsed_action, validation_result, skill_result}`。
- `episode/summary.json`：任务成败、技能序列、总决策数、P95 延迟、非法率、人工干预次数。
- 关键话题录 bag（可选）：`/basic_motion/pose_info`、`/zit6/state/*`、`/perception/*`、
  `/task/status`、`/auv/*_cam/stitched`（GPU 机、降采样）。
- 这些文件与 `uv_mapping` 的 `metrics.json` 先例一致（机器可读、可对比历史 run）。
- 指示灯：Agent 运行状态可经 task_runner 的 `set_indicator`/`set_light` 体现（P2）。

---

## 10. 真机部署与双后端

### 10.1 最大阻塞项：AGX 环境版本（P0，必须先确认）

- 仓库主分支：**ROS 2 Jazzy / Ubuntu 24.04 / Python 3.12**（`docs/roadmap.md` B9）。
- 仓库内**没有任何 Jetson Orin / JetPack 版本记载**；git 历史里有实机 Foxy/Python 3.8-3.9 痕迹
  （`robotcup` 分支「适配 foxy」、主分支 commit 「Python3.8 兼容」）。
- **评审后改为"按 JetPack 版本决策"，不默认刷机**（刷机可能丢失相机驱动/udev/GPIO/CAN 配置，
  恢复成本高）：

| 宿主 JetPack（需现场确认） | 宿主系统 / CUDA | 推荐路线 |
|---|---|---|
| **JP 7.2+**（Orin） | Ubuntu 24.04 / CUDA 13.x | **原生 ROS 2 Jazzy**，与仓库对齐（首选） |
| **JP 6.x**（Orin，22.04） | Ubuntu 22.04 / CUDA 12.6 | **Docker 优先**：`ubuntu:24.04 + ros:jazzy` 容器，`--runtime nvidia --network host --ipc host`，字符设备/串口按需 `--device`；宿主驱动保留 |
| **JP 5.x**（Orin，20.04） | Ubuntu 20.04 / CUDA 11.4 | 容器只能跑非 GPU 部分（CUDA 12 用户态与 11.4 驱动不兼容）；选项：维持 Humble/Foxy 分支（仓库已有痕迹），或评估刷 JP6+ 后再容器化 |
| 未知 | — | 先跑现场确认命令，再决策 |

- 容器路线的前提：宿主已装 NVIDIA Container Runtime；`--network host` 保证 DDS 发现；串口/相机
  设备映射与 udev 规则要写进部署脚本；容器内 torch/llama.cpp 的 CUDA 版本必须匹配宿主驱动。
- 无论哪条路线，**先确认再动手**；真机 M6 在确认前不排期。
- **现场确认命令**：`cat /etc/nv_tegra_release`、`cat /etc/os-release`、`python3 -V`、
  `echo $ROS_DISTRO`、`ls /opt/ros`、`nvidia-smi` 或 `cat /sys/devices/platform/gpu.0/load`、
  `sudo nvpmodel -q`、`free -g`、`df -h /`。
- **在确认前，真机 M6 不排期**；SIL 侧不受影响。

### 10.2 模型选型（2026-10-20 晚最终修订）

> **最终选型（取代本节旧表）**：实机 **Qwen3.5-9B-Instruct**（原生多模态）GGUF `Q4_K_M`
> 5.68 GB + `mmproj-F16` 0.918 GB，llama.cpp `llama-server` CUDA sm_87；仿真在线用**同款**
> `qwen/qwen3.5-9b`（OpenRouter 已托管图片输入）。两侧都关 thinking。
> 完整证据/命令/验收门槛见 `docs/agent/research/deployment.md` §0。

**你的新约束（2026-10-20）**：仿真在线模型「智能程度不能高于实机模型」。因此：

- 本地 9B → 在线也只能 ≤9B，首选**同 checkpoint** 的 9B（量化差异只会让在线更弱）；
- **禁止**本地 9B、在线 35B-A3B/27B —— 那会让仿真决策偏乐观，真机复现不了；
- 若因延迟把本地降到 4B，在线必须同步找 4B 托管（或自建），不能只降本地。

| 档位 | 本地（AGX 32GB） | 在线（仿真） | 备注 |
|---|---|---|---|
| **主用** | Qwen3.5-9B Q4_K_M + mmproj-F16（≈8 GB 全栈） | qwen/qwen3.5-9b（fp4 托管） | 同款同规模；单次决策 ≈3~7 s（估算） |
| 延迟回退 | Qwen3.5-4B Q4_K_M + mmproj-F16（≈4.5 GB） | 同款 4B 托管/自建 | 本地/在线必须一起换 |
| ❌ 不用 | 35B-A3B（Q4 ≈20 GB+） | 35B-A3B | 违反「在线 ≤ 实机」，32 GB 余量也小 |

- 关键数字：AGX Orin 32GB 峰值带宽 204.8 GB/s；9B Q4 权重 5.68 GB → decode 上限约 36 tok/s，
  估 12~20 tok/s；960 图 TTFT 估 2~4 s。S1 门槛：TTFT ≤5 s、decode ≥10 tok/s、常驻 ≤10 GB。
- 32 GB **不是瓶颈**（9B 全栈 ≈8 GB）；瓶颈是 prefill 延迟、视觉编码器与 YOLO 抢 GPU/CPU、热降频。
- **推荐**：`llama.cpp` `llama-server`（CUDA sm_87）+ Qwen3.5-9B Q4_K_M + mmproj-F16，
  ctx 4096、`max_tokens≤128`、图长边 640~960（≈300~900 img tokens）、事件驱动；**先 `-fa off`**
  （llama.cpp #29629：CUDA flash-attn 下视觉 embedding 有偏差）。
- **评审后新增的推理端要求**：
  1. **System Prompt 完全静态** + 开 prompt cache/slot 复用，Observation 放 user message 末尾，
     避免每轮重算系统提示；
  2. 启用 **JSON Schema/GBNF 语法采样**（或严格 JSON 提取+校验），把 JSON 合法率锁到近 100%，
     省掉格式错误重试；
  3. 开发期**用同款 9B 在线**，不要用旗舰模型调 prompt，否则会拟合出 9B 达不到的行为。
- 仿真/桌面期：`qwen/qwen3.5-9b`（OpenRouter；或百炼/SiliconFlow 同款）OpenAI 兼容 API，
  单次约 $0.0002；同一套 prompt/schema，只换 base_url/model/api_key。
- **比赛现场不可依赖外网**：本地后端是默认，云端只用于仿真/回放/难例兜底（`backend: auto`
  探测失败即本地；本地超时→SAFE_HOLD）。

> 以下为旧版（2026-10-20 上午，基于 Qwen3-VL；已被上方取代，保留作证据链）。

用户原判断：「3B 或 7B 千问大约可行」。调研结论（`docs/agent/research/deployment.md` §0.5/§11）：

| 候选 | 4bit 权重+视觉 | AGX 32G 内存 | 单次决策（1 图 640~960） | 结论 |
|---|---|---|---|---|
| Qwen3-VL-4B-Instruct | ≈3.3 GB 包 | 全栈 ≈9~12 GB | **≈3~6 s** | 旧首选（已被 9B 取代，见 §10.2 修订） |
| Qwen2.5-VL-3B | 1.93+0.85 GB | 全栈 ≈4.6 GB | ≈3~6 s | 极限低延迟备选；tool call 弱 |
| Qwen2.5-VL-7B | 4.68+0.85 GB | 全栈 ≈11~14 GB | 3.5~5.5 s（TTFT 更高） | 备选；成熟、KV 小 |
| Qwen3-VL-8B | ≈6.2 GB 包 | 全栈 ≈12~15 GB | **≈7~11 s** | 仅当 4B 评测不过（tool-call 合法率 <95% 或决策准确率 <90%） |
| Qwen3-VL-30B/32B | 20 GB+ | 很紧 | 不可接受 | 不建议上机 |

- 关键数字（旧版，Qwen3-VL 参考）：AGX Orin 32GB 峰值带宽 204.8 GB/s；Qwen3-VL-4B Q8_0 第三方实测
  720p TTFT 1.83 s / 23.2 tok/s，8B Q4 TTFT 4.0 s / 18.6 tok/s；仓库真实分辨率 1280×960 对应
  1200 img tokens（Qwen3-VL 约 32 px/token），降到 640×480 只有 300 token —— **最便宜的优化是降图**。
- 32 GB **不是瓶颈**；瓶颈是 prefill 延迟、视觉编码器与 YOLO 抢 GPU/CPU、热降频。
- **旧版推荐（已过时）**：`llama.cpp` `llama-server`（CUDA sm_87）+ Qwen3-VL-4B-Instruct GGUF
  Q4_K_M + mmproj Q8，ctx 4096~6144、`max_tokens≤128`、图长边 640~960、事件驱动。
- **评审后新增的推理端要求**：
  1. **System Prompt 完全静态** + 开 prompt cache/slot 复用，Observation 放 user message 末尾，
     避免每轮重算 ~1500 token 系统提示；
  2. 启用 **JSON Schema/GBNF 语法采样**（`response_format: {"type":"json_schema",...}` 或等价约束），
     把 JSON 合法率锁到近 100%，省掉格式错误重试的 3~6 s；
  3. 开发期**用同款小模型**（云端 Qwen 小模型 API 或本地 4B GGUF），不要用旗舰模型调 prompt，
     否则会拟合出 4B 达不到的行为。
- 仿真/桌面期：**同款 Qwen3.5-9B 在线**（OpenRouter `qwen/qwen3.5-9b`；或百炼/SiliconFlow/自建），
  单次约 $0.0002；同一套 prompt/schema，只换 base_url/model/api_key；**在线能力不得超过实机**。
- **比赛现场不可依赖外网**：本地后端是默认，云端只用于仿真/回放/难例兜底（`backend: auto`
  探测失败即本地；本地超时→SAFE_HOLD）。

### 10.3 双后端抽象（`backend.py`）

```yaml
# uv_agent/config/agent_backend.yaml（示意；2026-10-20 最终选型）
backend: auto            # auto | online | local | mock
online:
  base_url: https://openrouter.ai/api/v1   # 或百炼/SiliconFlow 同款托管
  model: qwen/qwen3.5-9b
  api_key_env: AGENT_LLM_API_KEY
  timeout_s: 30
  extra_body:
    reasoning: {enabled: false}            # 关思考模式
local:
  base_url: http://127.0.0.1:8080/v1       # llama-server
  model: qwen3.5-9b
  timeout_s: 30
  extra_body:
    chat_template_kwargs: {enable_thinking: false}
image:
  max_side_px: 960
  jpeg_quality: 85
output:
  max_tokens: 128
  temperature: 0.1
```

- 统一接口：`LLMBackend.chat(messages, tools/json_schema) -> ChatResult`，只换 base_url/model；
  请求/响应归一化（`arguments` 可能是 str 或 dict）。
- 主路径：**严格 JSON**（提示词约束 + 本地 grammar/JSON schema 可选）；原生 tools 作为增强，
  不作为唯一依赖。
- 日志记录 backend/延迟/token/回退原因；云端调用有预算熔断（`max_requests_per_episode`）。
- 健康检查：启动时 `GET /health`（llama-server）与模型名核对；未就绪 → READY 失败、不动船。

### 10.4 真机部署清单（按 §10.1 决策树执行）

1. 现场确认 JetPack/系统/ROS/GPU 状态 → 按决策树选原生/容器/分支；安装 ROS 2 Jazzy +
   本仓库两工作区 + `colcon build`（容器路线把串口/相机/udev 映射写进脚本）。
2. 编译 llama.cpp（aarch64 + 对应 CUDA arch；或直接用 b11755 的 aarch64 CUDA 预编译包），
   下载 Qwen3.5-9B Q4_K_M GGUF + mmproj-F16；`systemd` 或 launch 预启动
   `llama-server`（`--host 127.0.0.1 --port 8080 --alias qwen3.5-9b --jinja -fa off`，
   ctx 4K，关思考，开 prompt cache）。
3. 验证：`/health`、`/v1/models`、最小图文请求能返回**合法 JSON**（不是空串/思考截断）；
   `tegrastats` 看内存/温度；确认 9B 的 TTFT/TPS 与预期量级一致（§10.2）。
4. 起 `real_bringup.py enable_ai:=true enable_motion:=true enable_llm_agent:=true`；
   先 `actuation_enabled:=false` 影子模式跑 10 分钟决策（含 VLM 与 YOLO 同时跑的帧率观测）。
5. 系留 + 浮球 + 水面物理急停就位；延时启动倒计时；mission hard timeout 置好；
   使能小动作（`hold`/`nudge_body`）→ 任务片段 → 全流程；全程有人可 `/task/stop`。
6. 故障演练（§9.3）：kill agent / basic_motion / hw_manager、拔网线、相机冻结、越压/超深；
   记录 TTFT/TPS/内存/温度/相机掉线/欠压事件。
7. 数据：开 `vision save_dataset` 采真实帧（注意 5 fps q95 JPEG 约数 GB/小时），
   建 50~200 条"图 + 正确动作"评测集（水下颜色衰减/浑浊画面要覆盖）。

### 10.5 风险提示（部署侧，摘要）

- 静默 CPU 回退（统一内存下模型加载失败不报错，吞吐掉 ~100×）——启动自检 GPU 路径。
- 热降频（AGX 32GB 15~40W；MAXN 长跑）——建议 30/40W 档 + 事件驱动 VLM + 记录温度。
- `vision` 每帧 4K JPEG 是固定 CPU 负载——Agent 复用 MJPEG 帧、只缩不重编。
- 模型文件/数据集占盘——独立分区、定期清理。
- CUDA/torch/llama.cpp 版本冲突——固定 JetPack，不进系统 Python。
- 云端不可用/断网——本地默认；`auto` 只探测；超时降级。
- API 费用失控——`max_tokens` 硬限、预算熔断、用量日志。

---

## 11. 代码结构与接口改动清单

### 11.1 新包 `workspace_auv/src/uv_agent/`

```
uv_agent/
  package.xml, setup.py, setup.cfg
  uv_agent/
    __init__.py
    agent_node.py        # ROS 节点：主循环、状态机、ROS 接口
    policy.py            # 决策协议：构造 prompt、解析/校验、重试（纯逻辑，可 mock）
    observation.py       # 结构化 observation 构建（纯逻辑 + ROS 数据）
    camera.py            # CameraSource: MjpegSource / RosImageSource / MockSource
    backend.py           # LLMBackend: OpenAI 兼容（cloud/local 同一实现）
    prompts.py           # system prompt + 技能目录渲染 + 输出 schema
    skill_server.py      # /skill/execute action server、技能注册表、互斥、前置检查
    skills/              # 每个技能一个模块（motion/nav/vision/task/macro）
    macro.py             # MacroSpec 解析/校验/展开执行
    timeout.py           # estimate_timeout()：距离/角度 + 配置常数 → timeout（v1 不做在线自校准）
    safety.py            # 参数上限、围栏、深度、使能门
    supervisor.py        # /agent/heartbeat、estop/resume、看门狗（独立进程）
    runtime_data.py      # youlong/ 根路径解析、原子写、滚动/清理
    episode_log.py       # meta.json / decisions.jsonl / summary.json
    memory.py            # object_registry / speed_model / mission_history / class_map
  config/
    agent_backend.yaml
    skills/*.json        # 宏库（v1 示例 2~3 个，随代码发布的模板）
    safety_limits.yaml   # 含 §6.6.3 的 timeout 默认参数与围栏
  launch/agent_launch.py # 定义 3 个节点（agent/skill_server/supervisor）
  test/                  # 纯函数 + mock ROS + 契约
```

- `setup.cfg` 的 `[install]/[develop]` 必须写（缺了 `ros2 run`/launch 找不到可执行，
  `test_node_split.py` 对 uv_sim 有同类教训）。
- 依赖：`rclpy`、`std_msgs`、`std_srvs`、`uv_msgs`、`zit6_interfaces`（+ 可选 `opencv-python`、
  `requests`/`httpx`；不依赖 `uv_sim`/`stonefish_ros2`，I6 有 AST 测试强制）。
- 入口名：`agent`、`skill_server`、`agent_supervisor`（避免与已有 16 个入口冲突）。

### 11.2 对现有包的改动（按优先级）

| # | 包 | 改动 | 理由 | 优先级 |
|---|---|---|---|---|
| 1 | `uv_msgs` | 新增 `action/ExecuteSkill.action` | 统一技能接口 | P0 |
| 2 | `uv_control` | 新增 `/basic_motion/hold`、`/estop`、`/clear_estop`（`std_srvs/Trigger`）；**timeout 适配**（§6.6）：`default_timeout_s`/`max_timeout_s` 参数、Goal `hold_on_timeout`、Result `code/elapsed_s/final_pose`、Feedback `elapsed_s/eta_s/target_active` | 让"停船"成为服务端能力，supervisor 可兜底；让 Agent 能结构化判错、超时即停 | P0 |
| 3 | `uv_task` | 新增 `/task/execute` action（复用 ExecuteSkill 类型）；并发保护；所有运动 handler 暴露 `timeout_s`；新增 `align_class`/`approach_object` 任务（或由 skill_server 直接实现，二选一，避免双份） | 让 Agent 拿到逐任务结果，并能按距离调超时；暴露已有内部能力 | P0 |
| 4 | `uv_perception` | 发布权威类别表（`/perception/class_map` 或配置）；可选 `objects.age_s` | 修 G1 静默风险 | P0 |
| 5 | `uv_task` | 修 `_align_to_class` 下视内参为 1920×1080 / 单一事实源；统一 `align_ema_alpha` 层级 | 修 G2（与技能层新实现并存） | P1 |
| 6 | `uv_nav` | A* 执行器 action `/nav/go_to`（或明确 planning-only） | G8 | P1 |
| 7 | `uv_task` | `/task/stop` 子模块死守卫、并发 `/task/run` 保护 | 安全 | P1 |
| 8 | `uv_perception` | `PoseInfo.origin_valid`、`/perception/objects.age_s` | 观测可判定性 | P1 |
| 9 | `uv_bringup`/`uv_sim_bringup` | `enable_llm_agent` 开关 + include（只在预设） | 接入 | P0（M1） |
| 10 | `uv_control` | 新增 `/basic_motion/heartbeat`（10 Hz） | 让 `hw_manager` 能检测 `basic_motion` 死活（setpoint 不是周期信号） | P0（评审后新增） |
| 11 | `uv_hm` | armed 时监控 `basic_motion/heartbeat`：>0.5~1.0 s 收不到 → 停发 MCU 心跳/主动 disarm | 补"底盘级"断链保护：`basic_motion` 死 ≠ MCU 该继续跑 | P0（评审后新增） |
| 12 | `uv_sim` | `mcu_sim` 实现 1 s 心跳超时 disarm（现在永远 armed） | SIL 才能测安全链；否则测试全是假阳性 | P0（评审后新增） |
| 13 | `uv_task` | 每次执行任务前从最新 `PoseInfo` 同步 `_cmd_*`（位姿过期则拒绝）；`/task/execute` 带 `sync_pose`；与 skill_server 运动所有权互斥 | 修跨层状态撕裂（评审风险 #1） | P0（评审后新增） |
| 14 | `uv_perception` | `/snapshot/{front,down}.jpg` 单帧接口 + `X-Frame-Timestamp`；Set-of-Mark 编号框输出 | 避免 MJPEG 旧帧/同步问题；让 VLM 框与 JSON 对齐 | P1（评审后新增） |

> **接口改动的合规要求**（`scripts/check_docs_contract.py` 与 pytest 会强制）：
> 新增话题 → `docs/interfaces/topic_contract.md` + `workspace_sim/src/uv_sim/test/test_node_split.py:EXPECTED_ADDED_ENDPOINTS`；
> 新增参数/入口 → `docs/node_parameters.md`；新增 launch → `docs/interfaces/launch_entries.md` + `node_dependency.md`；
> 新增 `docs/**/*.md` → `docs/README.md` 登记。

### 11.3 游龙（Agent）运行数据目录 `youlong/`

> 用户要求：单独做一个目录，给游龙（Agent 暂时名字）保存**调试日志、报告、记忆**。
> 该目录已在仓库根创建：`youlong/`，完整格式与规则见 `youlong/README.md`（已入库），
> 运行产物由 `youlong/.gitignore` 忽略。

**目录结构**：

```
youlong/
├── README.md            # 目录约定/格式/保留策略/写入规则（入库）
├── .gitignore           # 运行产物忽略规则（入库）
├── episodes/            # 每次运行一个目录：meta.json + decisions.jsonl + summary.json
│                        #   + report.md + 可选 images/ llm_raw.jsonl bag/
├── memory/              # 跨 episode 的小体量记忆（KB 级，可入库）
│   ├── object_registry.json   # 物体记忆（含 last_seen / origin_generation）
│   ├── speed_model.json       # 实测耗时记录（只用于离线分析，v1 不自动回写 timeout）
│   ├── mission_history.jsonl  # mission 历史摘要
│   ├── class_map.json         # 权威类别表快照（与权重绑定）
│   └── skills/                # 经审阅的宏库（MacroSpec JSON + index.json）
├── reports/             # 评测/复盘/事故报告（Markdown + JSON，入库）
├── logs/                # 运行日志（滚动，不入库）
└── tmp/                 # 临时文件（可清空，不入库）
```

**路径解析与配置**：

- 默认 `<仓库根>/youlong`（从源码逐级找 `.git`，**不要按 `__file__` 层数**，同
  `vision._find_repo_root` 的教训）；ROS 参数 `youlong_root`（空=自动）；
  环境变量 `YOULONG_DATA_DIR` 优先（比赛现场可指到独立 NVMe 大盘）；
  实机找不到仓库根 → `~/.ros/youlong`；不可写 → 只打 ROS 日志，**不影响运动/安全**。
- `store_images`（默认 false）：只记录图像是否存在/尺寸/哈希；开启时只存**送给 VLM 的降采样帧**。
- `debug_llm_raw`（默认 false）：保存后端原始请求/响应（已脱敏）。
- 保留策略：`logs/` 20 MB × 5 滚动；`episodes/` 保留最近 30 个或 2 GB（可配）；
  `tmp/` 启动时可清空。

**写入时机（与 Agent 生命周期的对应）**：

| 时机 | 写什么 |
|---|---|
| mission 开始 | `episodes/<id>/meta.json`；`agent` 心跳开始 |
| 每轮决策 | append `decisions.jsonl`（observation digest → LLM 输出 → 校验 → skill_call） |
| 技能结束 | append `skill_result`（含 `code/elapsed/estimate`）到同一条 decision |
| START 成功 | `memory/object_registry.json` 换代（`origin_generation += 1`，旧条目不可信） |
| 技能成功 | 记录实测耗时到 `memory/speed_model.json`（离线分析用，v1 不自动回写 timeout） |
| mission 结束 | `summary.json` + `report.md`；append `memory/mission_history.jsonl` |
| 宏验证通过 + 人审 | 写入 `memory/skills/`（未审批的宏不得在真机执行） |

**代码对应**：`uv_agent/runtime_data.py`（路径/原子写/滚动）、`episode_log.py`（meta/decisions/summary）、
`memory.py`（object_registry/speed_model/mission_history/class_map）。测试用临时目录，
不污染仓库 `youlong/`（`pytest` fixture 覆盖 `YOULONG_DATA_DIR`）。

**硬规则**（详见 `youlong/README.md` §4）：

1. 任何文件不得含真实 API key；日志中 `Authorization` 脱敏；
2. 默认不存原始图像，只存送给 VLM 的那一帧（且已降采样）；
3. `memory/` 只用于加速/减少搜索，运动决策前必须用当前 observation 核对；过期物体不得当目标；
4. 删 `episodes/`/`logs/`/`tmp/` 不影响运行；`memory/` 删掉后从零开始；
5. 大 bag 交给 `ros2 bag record`，episode 里只记路径/哈希（对齐 `uv_mapping` 的先例）。

---

## 12. 里程碑（2026-10-20 评审后修订：Phase 1~4，MVP 优先）

> 评审指出原 M0~M6 把大量基础设施放在 GPU 相机闭环之前，风险是"无头仿真里架子很漂亮，
> 一接相机全推翻"。修订后：**先地基与安全 → 最小 Agent 闭环 → 尽早 GPU 视觉 spike → Orin 容器+水池**。
> 人日按 1 名熟悉本仓库的开发者估；不含 GPU 机器/AGX 硬件/场地等待。每个 Phase 有可复跑验收。

### Phase 1：地基与安全（3~5 人日，本机可跑）

- 交付：
  1. 权威类别表（`vision` 发布 `model.names`；Agent 不硬编码）；
  2. `basic_motion`：`default/max_timeout_s`、`hold_on_timeout`、Result `code/elapsed/final_pose`、
     Feedback `elapsed/eta/target_active`、`/basic_motion/heartbeat`、hold/estop/clear_estop；
  3. `task_runner`：执行前 `_sync_cmd_from_pose()` + `/task/execute`（带结果/取消）+ 运动所有权互斥；
  4. `hw_manager`：`basic_motion/heartbeat` 看门狗；`mcu_sim` 补 1 s 心跳超时 disarm；
  5. `align_class` 几何修复（内参单一源 1920×1080 + 瞬时下视双目 + 收敛/失锁；先单测，GPU 再闭环调参）；
  6. 文档/契约/测试同步。
- 验收：`check_docs_contract.py --check` 通过；既有 347 例只增不减；新增单测覆盖 timeout 估值/
  Result 码/hold_on_timeout/`_cmd_*` 同步/心跳超时（mock）；无头 SIL 可跑基本动作。

### Phase 2：最小 Agent 闭环（4~6 人日，本机可跑）

- 交付：`agent_node`（hybrid 模式）+ `skill_server` 6 个核心技能（`start`、`move_to_point`、
  `nudge_body`、`hold`、`align_to_class`、`run_task`）；`backend`（OpenAI 兼容 + JSON schema/GBNF +
  静态 system prompt / prompt cache）；`agent_supervisor` + `decisions.jsonl` + `youlong/` 基础落盘；
  Pydantic/tagged-union 校验；MockSource 观测。
- 验收：无头 SIL 跑 `start → move_to_point → hold → finish`；mock LLM 下 100 条决策 schema 100% 合法；
  非法动作 0；kill -9 agent ≤1 s 收船；episode 文件可复跑。

### Phase 3：GPU 视觉闭环 spike（4~6 人日，需 GPU 机器；能早就早）

- 交付：用预录视频/GPU SIL 验证三件事：① VLM 看图选目标（Set-of-Mark + JSON）；② 修好的
  `align_to_class` 能收敛；③ 感知延迟/帧率是否支撑决策。建 50~200 条"图 + 正确动作"评测集。
- 验收：align 最终距离 ≤0.3 m 且失败可解释；VLM tool-call 合法率 ≥99%；决策 P95 记录；
  如果 4B 在真实水下画面上不可用 → 立即评估 7B/云端/换方案（不要等到真机才发现）。
- 若 GPU 机器短期没有：用 AGX/他人机器录 bag + 本机回放 shadow，避免空转。

### Phase 4：Orin 容器化 + 水池实测（5~8 人日）

- 交付：按 §10.1 决策树搭运行环境；`llama-server` + Qwen3-VL-4B（prompt cache + JSON schema）；
  `real_bringup` 接入；部署脚本/文档；安全 ConOps（系留/浮标/水面急停/延时启动/总倒计时）。
- 验收：影子模式 10 min 决策；小动作（hold/nudge）→ 任务片段；kill agent/basic_motion/hw_manager
  故障演练通过；记录 TTFT/TPS/内存/温度/相机掉线/欠压；全程有人可 `/task/stop`。

**MVP 合计 16~25 人日**。之后（v1.5/v2，另排期）：
- v1.5：Agent 生成宏 draft + 审阅/回放、速度模型离线分析、A* 执行器、HIL、数据目录配额自动清理；
- v2：受限 BT 宏（Sequence/Fallback/Retry/Condition）、TensorRT Edge-LLM 评估、多相机策略。

> 原 M0~M6 的详细交付物仍可作参考（已被本 Phase 表取代）：计划/契约（M0）、技能层/安全地基（M1）、
> 观测图像（M2）、LLM/宏（M3）、GPU SIL（M4）、部署（M5）、真机（M6）。

---

## 13. 测试与验证策略

### 13.1 分层验证（每一步都有归属）

| 层 | 在哪跑 | 内容 | 判据 |
|---|---|---|---|
| L0 静态/单元 | 本机（无 GPU） | 纯函数（协议解析、参数校验、宏校验、观察渲染）、mock ROS、文档契约、launch 契约 | pytest 全绿；`check_docs_contract.py --check` exit 0；4 套原测试只增不减 |
| L1 无头 SIL 控制闭环 | 本机 | console 引擎 + uv_sim + basic_motion + skill_server（MockSource 观测） | START 成功；`move_to_point`/`hold` 到位；`/task/execute` 有结果；kill -9 收船 |
| L2a 离线协议评测 | 本机 | 预抽帧 + mock LLM | 100 条决策 schema 合法率 100%；决策延迟预算 |
| L2b bag 回放 shadow | 本机（需先有 GPU 机录的 bag） | 回放图像/状态，Agent 只决策不动船 | 每帧有决策或跳过原因；可复现（固定 seed/temperature） |
| L3 GPU SIL 相机闭环 | GPU 机器 | 真实渲染图像 + YOLO + 全栈 | 3 个基线任务成功率；align 距离；决策 P95；无非法运动 |
| L4 实机 | AGX/水池 | 影子 → 小动作 → 任务片段 | 安全演练 + 成功判据；人工兜底可用 |

### 13.2 Agent 测试清单（必须有的）

- 协议：非法 JSON/多 JSON/字段缺失/未知技能/越界参数 → 全部拒绝且无运动；
- 幂等：相同 observation 多次决策不产生不同运动（temperature 固定时）；
- 宏：循环/递归/超步数/含 `start`/含速度 → 校验失败；
- 看门狗：心跳丢失/恢复/重复 heartbeat 的时序；
- 图像：MJPEG multipart 解析（长连接、断流、慢消费者）、缩放/编码；
- 观察：`objects` 新鲜度过滤、`PoseInfo` 过期、无 START 时拒绝运动；
- skill：超时即 cancel（用 mock BasicMotion 断言收到 cancel）、串行互斥、estop 锁存；
- **timeout 估值**：随距离/角度单调、上下界/task 覆盖、WTRAVEL 两阶段预算、clamp 生效；
- **timeout 行为**：`hold_on_timeout=true` 时超时先 hold 再 abort；task_runner 参数确实转发；
- **数据目录**：episode 文件生成/原子写/滚动清理；`origin_generation` 换代清空旧物体；
  `speed_model.json` **只记录、不自动回写 timeout**；`tests` 用临时 `YOULONG_DATA_DIR`，不污染仓库；
- **Chaos/故障注入**：kill -9 agent / basic_motion / hw_manager / supervisor；
  DDS 延迟/丢包模拟；相机冻结（帧时间戳不更新）；MJPEG 断流/黑屏；
- **感知退化/对抗**：闪烁假阳性（0.2 s 出现即消失）、浊水/气泡/反光画面、颜色与 YOLO 冲突时
  必须优先 YOLO；单帧噪声不得触发目标切换或崩溃；
- **混合控制**：Agent 直连 BasicMotion 移动后调用 task_runner 任务 → `_cmd_*` 已同步、无回跳；
- **热/算力**：AGX 上 4 路 YOLO + llama-server 同时跑 20 min，记录 YOLO 帧率、VLM P99、温度/频率
  （GPU 争抢导致检测掉帧是已知风险）；
- **漂移/死锁**：模拟水流导致 SET 永远到不了容差 → 连续超时后应 SAFE_HOLD/换策略，不无限死磕；
- **ConOps**：延时启动倒计时、mission hard timeout、压力计绝对深度硬限、系留/物理急停流程演练。

### 13.3 评测指标（写进 summary.json，可横向对比）

- 任务成功率、每任务决策次数/技能序列；
- tool-call/JSON 合法率（目标 ≥99%）、决策准确率（人工标注，目标 ≥90%）；
- 决策 P50/P95 延迟、prompt/completion tokens、图像 token；
- 安全：非法运动次数=0、越界请求数、超时/失败率、人工干预次数；
- 真机：TTFT/TPS、内存峰值、GPU 频率/温度、断网可用性。

---

## 14. 风险登记

| # | 风险 | 影响 | 缓解 | 触发/验收 |
|---|---|---|---|---|
| R1 | **AGX 环境不是 24.04/Jazzy** | 真机无法构建/运行 | 现场确认；刷 JetPack 7.2+ 或容器方案 | `cat /etc/os-release; echo $ROS_DISTRO` |
| R2 | **类别表不一致** | LLM 选错目标/任务 | 权威类别表（G1）+ 部署固定 `model_path` | `/perception/class_map` 与权重 `names` 一致 |
| R3 | **align 旧实现不可靠** | "对准"无法验收 | 新实现（§6.4）+ GPU SIL 验收；旧流程保留 | 最终距离 ≤0.3 m；失败可解释 |
| R4 | **无上层安全回路** | Agent 死船继续跑 | supervisor + hold/estop + 影子模式 | kill -9 ≤1 s 收船 |
| R5 | 实机只有 MJPEG 图 | 若设计成订阅 Image 则落空 | 统一 MjpegSource；`enable_gortc` 不可关 | 实机取帧成功 |
| R6 | 4B 模型 tool-call/决策不够 | 任务失败 | JSON schema 约束 + 白名单 + 重试；评测不过升 8B | 合法率 ≥99%、准确率 ≥90% |
| R7 | task_runner 异步/无结果/自动跑 | Agent 无法判定或误触发 | 新增 `/task/execute` + 并发锁；始终 `debug_mode:=true` | 每技能有结果；列表不自动跑 |
| R8 | 无真实图像评测集 | 无法选模型/回归 | `save_dataset` 采帧 + bag 回放 + 标注 50~200 条 | 评测集可用 |
| R9 | PoseInfo 频率/空洞（B20） | 位姿新鲜度不足 | 观察里带 age；必要时用 `/zit6/state/pos`(30 Hz) | age ≤0.5 s |
| R10 | `/perception/objects` 只增不删 | 历史目标误用 | Agent 侧 2 s 新鲜度过滤；后续加 `age` | 过期条目不进 prompt |
| R11 | 热降频/功耗 | 决策变慢/不稳定 | 30/40W 档、事件驱动、温度日志 | 10 min 压测不降频 |
| R12 | 云端断网/费用 | 现场不可用/超支 | 本地默认、`auto` 探测、预算熔断 | 拔网线全流程 |
| R13 | 范围膨胀（一上来做全自主/代码生成） | 交付不可控 | 本文非目标 + 里程碑门禁 | M3 前不碰代码生成 |
| R14 | timeout 估值过紧/过松 | 过紧：中途 abort+hold、任务失败；过松：失败恢复慢、船多走 | v1 静态分段公式 + 手动 `timeout_scale` + max clamp；只当失败边界（§6.6.3） | 超时率 <5%；无"紧到必然超时"的任务 |
| R16 | **跨层状态撕裂**（`task_runner._cmd_*` 与真实位姿/Agent 直连运动不一致） | 某些 full-axis 任务可能用旧坐标/旧 yaw（`navigate`、`setxyzrz` 省略 rz） | 执行前 `_sync_cmd_from_pose()`；强制显式全参数；运动所有权互斥（Phase 1） | 混合控制测试无回跳 |
| R17 | **`basic_motion` 死但 `hw_manager` 仍喂心跳** → MCU 永久执行最后 setpoint | 船不停/继续走，ROS 层 supervisor 无法救 | `basic_motion/heartbeat` + `hw_manager` 看门狗 + `mcu_sim` 超时（Phase 1） | kill -9 basic_motion → ≤1.5 s disarm |
| R18 | **VLM 与 YOLO/视觉伺服争 GPU/带宽** | 检测掉帧/延迟飙升 → 巡线/对准失稳 | 时间互斥（VLM 只在 DECIDE、无视觉技能在飞）；必要时降 YOLO 通道/帧率 | 满载 20 min 帧率/P99 达标 |
| R19 | **水下光学退化/颜色失真** | VLM 把红桶认成暗褐色；颜色判断不可靠 | 冲突时以 YOLO class_name 为准；修类别表；采集真实评测集 | 颜色冲突用例通过 |
| R20 | **入水即失联/ConOps 缺失** | 无法远程急停；蛙人未离开就启动 | 系留+浮标+水面物理急停；延时启动倒计时；mission hard timeout | 演练通过 |
| R21 | **EMI/瞬态掉压/相机掉线** | Orin 欠压重启/相机 USB 掉线，vision 卡死 | 相机帧时间戳 watchdog；电压监控；电源/电容硬件检查 | 掉线注入后能中止视觉技能 |
| R15 | `youlong/` 数据膨胀/泄密 | 磁盘满、日志含密钥/图像 | `.gitignore` + 滚动/保留策略 + 默认不存图/密钥脱敏（`youlong/README.md`） | 目录大小/密钥扫描 CI |

---

## 15. 建议（我的建议，按优先级；2026-10-20 评审后修订）

> **评审后 top-5（实际执行顺序）**：① 安全闭环（basic_motion heartbeat → hw_manager → MCU
> + mcu_sim 超时 + 物理系留/急停/绝对深度/总倒计时）；② align 几何（内参单一源 + 瞬时下视双目 +
> 收敛/失锁）；③ 跨层状态（`_cmd_*` 同步 + 运动所有权 + 强制显式参数）；④ timeout 简化（静态分段 +
> 手动 scale + `hold_on_timeout` 强制 + WTRAVEL bearing 修正）；⑤ 感知/部署工程化（Set-of-Mark、
> snapshot、prompt cache+GBNF、Docker 决策树）。详见 `docs/agent/review_response.md`。

1. **先修地基，再上大脑（最重要）**。三个 P0 地基项必须在 M1/M2 完成：权威类别表、
   `align_to_class` 重写、独立安全监督 + `basic_motion` hold/estop。否则 Agent 看着错误类别、
   调着"假成功"的对准、死了没人收船 —— 这不是 Agent 能补的。
2. **LLM 只当"任务层"，把语义坑关在技能层里**。不要让 LLM 直接面对 `WMOVE` 的绝对/相对、
   `axes` 融合、`START` 重定义原点、速度 duration 等；技能层把它归一化成 `move_to_point/move_body/hold`
   这类人类语义，LLM 只选技能 + 填有界参数。
3. **把 timeout 做成距离的函数（v1 静态 + 手动 scale），而不是拍脑袋 60 s**。`basic_motion`
   只保留"失败边界"语义，具体值由技能层按距离/角度算（§6.6.3）；v1 **不做在线自校准**，
   实测耗时只记录到 `youlong/memory/speed_model.json` 供离线分析；位置类超时必须能 `hold`
   （`hold_on_timeout`，skill_server 强制 true），否则"超时"等于"继续走"。
4. **模型选 4B，不是 3B/7B**。32 GB 内存不是瓶颈；4B Q4 全栈 9~12 GB、决策 3~6 s，
   工具调用明显强于 3B；7B/8B 单次决策 7~11 s，对 AUV 太慢。先用 4B + 640~960 图 + 事件驱动，
   评测不过再升 8B；**云端只用于仿真/回放**，现场必须能断网跑本地。
5. **自生成技能 v1 只做"静态宏 + 运行时规划"，不做代码生成/自动持久化**。v1.5 才允许
   Agent 生成 MacroSpec draft（校验+回放+人审），v2 再考虑受限 BT；生成 Python 代码等于给船写
   执行器，风险/测试成本都不可接受。
6. **用一个执行器，不要造两套调度**。Agent 产出技能调用，task_runner 仍是确定性长流程的执行器；
   给 task_runner 加 `/task/execute` action（带结果/取消）而不是在 Agent 里重写 44 个任务。
7. **默认影子模式 + 显式使能 + 全程黑匣子**。`actuation_enabled` 默认 false；真机每一步有人可停；
   `decisions.jsonl` 记录"看到了什么→为什么这么决策→技能结果"，比赛现场复盘靠它。
8. **评测先行**。没有真实图像评测集就无法回答"3B/4B/7B 谁够用"；先开 `save_dataset` 采 50~200 帧
   并人工标注正确动作，再选模型。GPU SIL 的三个基线任务（move_to_point / align / follow_line）作为
   "能不能用"的门槛。
9. **开发顺序**：M0/M1/M2 在**当前无 GPU 本机**就能做完（mock 图 + 无头 SIL）；
   M3 云端 + mock 也能做；M4 必须等 GPU 机器；M5 真机必须先解决 AGX 环境。
   不要在没有 GPU 的时候空转等硬件，也不要跳过 L0-L2 直接上真机。
10. **最小可用 v0.1**（建议第一个 demo）：M1~M3 完成后，在 SIL（或 mock 图）里让 Agent 完成
   "起飞→move_to_point 到某点→hold→finish"；技能结果可见、非法动作 0、决策日志可复盘。
   这个 demo 不依赖相机/GPU/真机，但把框架、协议、安全、复盘链路全部打通。
11. **命名与边界**：新包 `uv_agent` 放 `workspace_auv`；不要 import 仿真包；
    新开关用 `enable_llm_agent`（不要复用 micro-ROS 的 `enable_agent`）；
    所有新话题/参数/文档按仓库契约流程同一次改动更新，否则 CI 红。

---
## 16. 调研索引与待确认问题

### 16.1 调研文档（证据附录）

| 文档 | 内容 | 行数 |
|---|---|---|
| [`research/perception.md`](research/perception.md) | 图像路径、YOLO 类别表、3D 定位、`_align_to_class` 精确语义、专用感知、标定、AGX 取图开销、风险/缺口 | 709 |
| [`research/skills.md`](research/skills.md) | BasicMotion 11 命令、task_map 44 任务参数、服务时序、安全状态机、Observation、15 项缺口、Skill API 建议 | 986 |
| [`research/sim_test.md`](research/sim_test.md) | 仿真入口/参数/场景、回放与评测基础设施、GUI/视频流、新包接入规则、测试体系、L0~L4 工作流 | 782 |
| [`research/deployment.md`](research/deployment.md) | AGX Orin 规格/JetPack、内存/延迟估算、推理框架选型、模型候选、云端 API、部署风险、双后端设计 | 824 |

### 16.2 待确认问题（需要用户/硬件确认后才能排期）

| # | 问题 | 为什么影响计划 | 建议动作 |
|---|---|---|---|
| Q1 | 真机 AGX 当前系统：`cat /etc/os-release`、`echo $ROS_DISTRO`、JetPack 版本、内存/磁盘 | 直接决定能否原生跑 Jazzy（R1） | 现场跑 §10.1 命令 |
| Q2 | 是否有 GPU 开发机跑 SIL 相机闭环？何时可用？ | M4 的硬依赖 | 没有则先做 L0-L2/云端评测 |
| Q3 | 比赛任务/规则（SAUVC 2026？自主完赛还是人在回路？） | 决定技能清单、评测场景、安全等级 | 给任务书/规则链接 |
| Q4 | 云端 API 提供方/预算/是否允许图像外传 | 影响仿真后端选择 | 建议 DeepSeek flash 或 DashScope；仅仿真 |
| Q5 | "对准物体"的目标语义：到正上方？保持距离？哪个 class/instance？ | align 技能的参数与验收 | 给一个具体任务例子 |
| Q6 | 自生成技能是否接受"宏"（不生成代码） | §8 的 v1/v2 边界 | 建议接受宏 |
| Q7 | 真机是否允许 Agent 在有人的池边自主运动；急停责任人 | 安全门/使能/验收 | 定安全评审流程 |
| Q8 | 是否需要 HIL（真 MCU + 仿真）联调，还是直接 SIL→真机 | 影响 M5 范围 | 建议先 SIL，HIL 可选 |

> **下一步建议**：确认 Q1/Q2/Q3 后，把 M0/M1 展开成文件级小计划（包结构、action 定义、
> 首版技能表、测试清单），即可开工；Q5~Q8 可以在 M2/M3 前补。

---

## 17. 外部评审回应摘要（2026-10-20，Gemini 4）

完整逐条回应见 `docs/agent/review_response.md`。一句话：**采纳 6 条阻塞级意见、5 条建议改；
纠正 5 处机制/事实；拒绝 2 处过度修正**。

| 类别 | 内容 |
|---|---|
| 采纳并已改计划 | ① 默认混合模式（FSM/任务脚本 + VLM 决策门）；② align 改瞬时下视双目、不用 `/perception/objects` 做细对准；③ 安全链路打通 `basic_motion → hw_manager → MCU` + SIL `mcu_sim` 超时 + 物理 ConOps；④ `task_runner._cmd_*` 从 PoseInfo 同步 + 运动所有权互斥；⑤ v1 砍在线速度自校准与自动生成宏（改静态宏 + v1.5 draft）；⑥ 感知 Set-of-Mark/`/snapshot`/相机 watchdog/颜色冲突信 YOLO/VLM 与视觉伺服互斥；⑦ 部署 Docker 决策树 + prompt cache + JSON schema/GBNF；⑧ 测试补 chaos/感知退化/热+GPU 争抢/漂移死锁；⑨ MVP 重排 Phase 1~4（16~25 人日） |
| 部分采纳 | 合并 `go_to`/`travel_to` 为 `move_to_point`（保留底层语义）；Docker 按 JetPack 版本决策（JP5 不适用 CUDA 12 容器）；自生成宏保留目标但推迟持久化 |
| 不采纳 | 把 skill_server 并入 task_runner（保留分层，用同步+所有权解决）；WTRAVEL 360° 具体算法（代码语义不同，改为 bearing 修正）；WMOVE "3 m/s 步进下界"论据（只采纳 settle margin）；`hw_manager` 看 setpoint 活跃度（改为显式 heartbeat） |
| 关键纠正 | `task_runner` 单轴任务有 axes 掩码，不会通用"瞬移"；WTRAVEL 忽略 target yaw；setpoint 非周期信号；压力深度不能替代离目标高度；Docker 受 JetPack/CUDA 兼容性约束 |

**对计划的影响**：方案从"先搭 Agent 框架"转为"先修地基/安全，再最小 Agent，尽早 GPU 视觉闭环"；
用户核心目标（VLM 看图像、自主选技能、可复用任务）保留，只是把"自动持久化"从 v1 推到 v1.5。
