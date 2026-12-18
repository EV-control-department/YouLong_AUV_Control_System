# 审查书：AUV 相机-视觉大模型 Agent（游龙）——现状与计划

> **用途**：交给外部评审（Gemini 4）审查。本文**自包含**：不需访问仓库即可理解现状、计划、
> 假设与待决问题。文末 §7 是要评审重点回答的问题，§6 是希望被挑战的假设。
>
> **事实分级**：`[代码事实]` 仓库源码/测试可查；`[实测]` 仓库内有实测记录；
> `[文档说法]` 仓库文档写过但代码未必如此；`[外部资料]` 2026-10 公开资料/第三方 benchmark；
> `[估算]` 按公式推算；`[假设]` 尚未验证、需要实测或评审判断。
>
> **评审对象**：`YouLong_AUV_Control_System` 仓库（ROS 2 Jazzy，SAUVC 竞赛 AUV）上新增的
> 「相机-视觉 LLM/VLM Agent」。当前仓库主分支**只做 SIL（软件在环）**，真机未验收；
> 本会话只完成了「调研 + 计划书 + 运行数据目录骨架」，**尚未写 Agent 代码**。

> **状态（2026-10-20）**：本文件是**送审版本**（已由 Gemini 4 审阅）。评审回应、逐条采纳/不采纳
> 结论与修订后的计划见 [`review_response.md`](review_response.md)；计划书已按回应更新
> （`auv_agent_plan.md`）。

---

## 0. 一页摘要（TL;DR）

**目标**：给 AUV 增加一个「看摄像头图像 → 调用技能（航点 / 基础运动 / task_runner 任务 /
对准物体 / 自生成可复用任务）→ 在任务层做决策」的 Agent。仿真调试可接云端 API；
真机（Jetson AGX Orin 32GB）跑本地 Qwen VLM（用户初始设想 3B/7B）。

**现状要点**：

1. 控制栈已成熟：`basic_motion` 是唯一运动入口（11 种命令、抢占/取消/收尾语义完整、
   有契约测试）；`task_runner` 有 44 个任务 + JSON 任务列表；`vision` + `position` 提供
   YOLO 检测与 odom 系 3D 物体坐标。4 套测试共 347 例全绿。
2. **实机没有任何 ROS 图像话题**；图像只在 `vision` 进程内，经本地 MJPEG `:8090` 提供。
3. 三个 P0 地基缺陷：**类别表四套不一致**（默认 `.pt` 是 detect 模型，class 顺序与代码硬编码
   完全不同）；**`_align_to_class` 无收敛判据、下视内参过期、单目退化成假点**；
   **没有上层安全回路**（Agent 崩溃后船继续跑）。
4. 其它缺口：`/task/exec` 异步无结果、`/task/run` 无并发保护、`/nav/navigate_to` 只规划不执行、
   `/perception/objects` 只增不删、`PoseInfo` 实测约 15.6 Hz。
5. 真机最大阻塞不是模型而是**环境**：仓库是 Jazzy/Ubuntu 24.04，但 git 里有实机
   Foxy/Python 3.8 的痕迹；AGX 当前系统未确认。

**计划要点**：新增第 7 层 `uv_agent`；LLM 只做 ≤0.5 Hz 的任务级决策（不进实时控制环）；
统一 `ExecuteSkill` action 把原语/任务/视觉能力包成有界、可取消、有前置检查的技能；
`basic_motion` 增加 timeout 参数化、`hold_on_timeout`、结构化 Result/Feedback；
task_runner 增加 `/task/execute`（带结果）；自生成技能 v1 为**受限宏**（不生成代码）；
独立 supervisor + hold/estop；双后端（仿真云端 API / 真机 llama.cpp + Qwen3-VL-4B Q4）；
运行数据目录 `youlong/` 存日志/报告/记忆（含 timeout 自校准速度模型）。

**工作量估值**：M0~M6 约 31~55 人日（不含 GPU 机器/AGX 硬件/场地等待）。

**最想让评审挑战的问题**：LLM 只做任务层是否足够/是否过度保守？统一 JSON 技能接口
vs 每技能一个类型 action？宏 vs 代码生成？timeout 距离函数+自校准是否可靠？
4B 是否够/Orin 上 llama.cpp 是否现实？安全监督器放在 ROS 层是否够？
以及里程碑是否高估/低估、MVP 该砍什么。

---

## 1. 项目与硬件背景

| 项 | 内容 |
|---|---|
| 项目 | YouLong AUV（SAUVC 竞赛级 AUV） |
| 软件 | ROS 2 Jazzy（Ubuntu 24.04 / Python 3.12），两个 colcon 工作区：`workspace_auv`（控制栈，无仿真依赖）+ `workspace_sim`（Stonefish 仿真 overlay） |
| 控制栈 | 自底向上：Stonefish → `uv_sim`（7 个仿真节点 + MCU 仿真）→ `basic_motion`（运动 API）→ `vision`/`position`（感知）→ `navigator`（A* 规划）→ `task_runner`（JSON 任务执行） |
| 传感器 | 前视/下视双目摄像头、DVL、IMU、压力计；线激光（uv_mapping） |
| 执行机构 | 6 推进器（4-DOF 控制）、LED、舵机、取样推杆 |
| 真机机载电脑 | NVIDIA Jetson AGX Orin 32GB（用户确认）；实机系统/ JetPack 版本**未确认** |
| 当前阶段 | **SIL-only**：HIL/REAL 保留设计但标 ⏸、不参与验收 |
| 开发机（本次调研） | Ubuntu 24.04 + ROS 2 Jazzy + 无 GPU（`/dev/dri` 不存在），能跑无头物理仿真，不能跑相机链路 |

**关键坐标/单位约定**（贯穿所有接口）：

- NED：x=北、y=东、z=下（正数更深）；yaw 单位**度**、顺时针为正；速度 m/s、角速度 度/秒。
- odom 系：以 `START` 时刻的 AUV 位姿为原点（x/y/z/yaw 四轴都相对），`START` 可重复但会**移动原点**。
- ROS 消息里位置用米、yaw 用度（`PoseInfo`/`BasicMotion`）；`type_mask` 是反逻辑（1=忽略）。

---

## 2. 现有系统（评审所需的系统事实）

### 2.1 分层与节点

```
层 0  stonefish_ros2         Stonefish 1.6 物理引擎（GPU 渲染 / 无头 console）
层 1  uv_sim (workspace_sim) 7 个仿真节点：odom/imu/dvl/pressure 转发、nav_sim、mcu_sim、camera_relay
      uv_hm                 实机硬件管理：8 Hz 心跳 + MCU 状态监控（SIL 不启动）
层 2  uv_control            basic_motion：唯一运动 Action Server（11 种命令）
层 3  uv_perception         vision（YOLO 4 通道）+ position（多帧射线交会 3D 定位）
层 4  uv_nav                navigator：A* + 避障（只规划、只发 /nav/path）
层 5  uv_task               task_runner：44 任务 + JSON 任务列表 + 服务
层 6  uv_mapping            线激光建图（本次无关）
```

**入口**：`workspace_auv` 只有实机入口 `uv_bringup/real_bringup.py`；仿真入口在
`workspace_sim` 的 `uv_sim_bringup/sim_bringup.py`（`headless:=true` 无相机图像）。
规则：**节点定义归各包，系统预设只做编排**；`workspace_auv` 不得依赖仿真包（AST 测试强制）。

### 2.2 运动入口 `basic_motion`（唯一写 `/zit6/cmd/setpoint` 的节点）

11 种命令（Goal: `cmd_type`、`axes`、`target[→≥4]`、`timeout`、`duration`）：

| cmd | 语义 | 坐标系 | 备注 |
|---|---|---|---|
| `START=6` | 初始化 odom 原点 | — | 每次重写原点（含 z），Agent 只应发一次 |
| `SET=3` | 绝对定位 | odom 绝对 | 容差 0.1 m / 5°，发一条 setpoint + 等待到位 |
| `WMOVE=1` | 步进移动到绝对目标 | odom 绝对 | 不是偏移量；步长 STEP_X=0.6/STEP_Y=0.4/周期 0.2 s |
| `BMOVE=2` | 机体系偏移 | body 偏移 | 内部转世界系后走 WMOVE |
| `WTRAVEL=4` | 先转向再直线走到目标 | odom 绝对 | 两阶段共用同一个 timeout |
| `BTRAVEL=5` | 机体系偏移 + 直线走 | body 偏移 | 同上 |
| `W/BVELOCITY=7/8` | 限时速度 | 世界/机体 | duration 到时自动 hold |
| `W/BFORCE=9/10` | 限时推力/力矩 | 世界/机体 | 不建议给 LLM |
| `STAY=11` | 原地保持 | — | 立即返回；target 仍要 4 个值 |

**重要语义/坑**（已由代码与实测确认）：

- `goal_callback` **永远接受** goal，参数错误/未 START 在 execute 里 abort，因此必须看
  `result.success`，不能只看"goal 被接受"。
- **位置类超时不会 hold**：超时 abort 后 MCU 继续执行最后一条 setpoint；只有 cancel/新 goal 抢占
  才会先发"目标=当前位姿"的 hold。
- 抢占不是排队：新 goal 立即生效，旧 goal 在 ≤100 ms 内让位并 hold。
- `axes` 真生效：只更新列出的轴，其余轴沿用**上一目标**（速度/推力沿用上一条速度目标）；
  对 BMOVE/BTRAVEL 不参与。
- `timeout <= 0` 硬编码回退 60 s；没有 ROS 参数、没有上限；`STEP_*`/容差都是模块常量。
- Feedback：`distance_remaining`、`velocity_current`、`velocity_target`、`control_level`（0/1/2/3）。
- Result：`success` + `message`（`""`/`"motion timeout"`/`"cancelled"`/`"superseded"`/
  `"odom origin not set, call start() first"` 等字符串，**没有错误码**）。

### 2.3 任务层 `task_runner`

- `task_map`：**44 个任务名**（从代码读出，文档已滞后）：`start`、SET/BMOVE/WMOVE/WTRAVEL/BTRAVEL
  的轴变体共 31 个、`bvelocity/wvelocity/bforce/wforce/stay`、`navigate`、`wait`、
  `follow_line`（巡线+三角/方形标记）、`arrow_surface`（箭头对准+读 ArUco+出水投信标）、
  `drop_beacon`/`take_water_sample`/`get_sample`/`release_sampler`。
- Handler 都是**同步阻塞**（内部 ActionClient 轮询）。位置跟踪 `_cmd_*` 只按命令成功累加，
  不订阅状态；失败/超时后可能与真实位姿不一致。
- 服务：
  - `/task/exec`：单条任务，**仅 `debug_mode:=true` 可用**；异步 fire-and-forget，
    立即返回 `"Executing task: X"`，**没有逐任务成败结果**。
  - `/task/run`：装载 JSON 任务列表并异步执行；`task_name` 只有**绝对路径**生效；
    无并发保护（重复调用会起多个执行线程）。
  - `/task/stop`：取消当前 goal + 停列表；但子模块的延时/点灯/舵机/推杆步骤不会被中断。
  - `/task/status`：代码实际 2 Hz，只有 IDLE/RUNNING/PAUSED，**没有 DONE/ERROR/失败原因**。
- 非 debug 的 `task_runner` 启动会**自动执行 `tasks.json`**（意外运动来源）。
- `validate_tasks` 只做结构校验（名字存在/params 是对象），不校验必填参数、类型、范围；
  缺参数会 KeyError，被 `run_task_list` 的 `except` 吞掉，列表继续跑。

### 2.4 感知与图像

**仿真（SIL）**：`/auv/front_cam/stitched`（2560×960 bgr8）、`/auv/down_cam/stitched`
（3840×1080 bgr8）由 `camera_relay` 发布；单目话题 1280×960 / 1920×1080（rgb8）。
设计频率 front 20 Hz / down 30 Hz；历史实测远低（约 8~10 Hz），sil-gpu 频率快照仍欠账。

**实机（REAL）**：**没有任何 ROS 图像话题**——原始帧留在 `vision` 进程内，唯一图像出口是
`vision` 自带的本地 MJPEG `http://127.0.0.1:8090/{front,down}[_annotated]`（JPEG q80）；
另有可选 go2rtc `:1984` 供浏览器看。`enable_gortc:=false` 会**同时关掉 MJPEG**。
`/perception/annotated/*` 是已知缺口（GUI 订阅、全局无发布者）。

**YOLO**：4 通道（front/down × left/right），置信度 0.55（模块常量），pipe 单独阈值 0.7，
输入 640；输出 `DetectionArray`（class_id/conf/pixel/bbox）、`LineState`、`/perception/aruco/ids`。
**类别表冲突（P0 风险）**：仓库内默认权重 `WUURC2026_sim_719.pt` 是 **detect** 模型，
其类别顺序（yellow/red/green/arrow/start/triangle/square/basket/aruco）与
`position.CLASS_NAMES`（arrow/basket/green/pipe/red/square/start/triangle/yellow）完全不同；
`force` 模型与代码假设不一致 ⇒ 默认部署下 `class_name` 张冠李戴、`LineState` 恒 false。
`.pt` 权重被 gitignore，实机实际权重未确认。

**3D 定位 `/perception/objects`**：10 Hz，**odom 系**，多帧单目射线交会（需要运动视差、
至少 3 条射线）；字段 class_id/instance_id/class_name/world_{x,y,z}/confidence/num_observations。
**只增不删、无 TTL，重发 START 后旧条目坐标失效**（无清空逻辑）。

**`_align_to_class`（用户想复用的"对准"）现状**：`task_runner` 的私有同步方法，只被
`follow_line`/`arrow_surface`/`release_sampler` 内部调用。行为：

- 只看下视两路检测；双目都看到时用**自己算的 2-ray 交会**（不读 `/perception/objects`），
  只取 x,y（保持当前深度/朝向）；单目时退化为「机器人位置 + 0.1 m」**假点**；
- 固定 **200 轮**，每轮发一条 `SET(timeout=0.02 s)` 微步，EMA α=0.08；**没有到达判据**，
  跑满 200 轮无条件返回 True；一次约 10~25 s【静态推导】；
- 入口搜索 `_search_for_class` 最坏 ≈1.38 万条 SET goal（5~25 分钟）；
- 下视内参是**过期的 1280×960**（fx≈672），实际下视单目是 1920×1080 ⇒ 三角化几何无依据；
- 不支持"同类多实例中的某一个"。

### 2.5 频率/时延/带宽（已实测或已记录）

| 项 | 值 | 来源 |
|---|---|---|
| `/perception/objects` | 10 Hz | 代码 |
| `/basic_motion/pose_info` | 设计 30 Hz；**完整栈实测 15.58 Hz**，最大空洞 0.5~0.65 s | 仓库实测（B20 未修） |
| `/task/status` | 代码 2 Hz（文档写 1 Hz） | 代码 |
| `/zit6/state/pos` / `vel` | ~30 / ~60 Hz | 实测 |
| 相机 stitched | front 7.4 MB/帧、down 12.4 MB/帧（BGR 原始） | 静态推导 |
| 相机 QoS | 全部 RELIABLE + VOLATILE（无 best-effort） | 实测 |
| MCU 心跳 | `hw_manager` 8 Hz；固件 armed 时心跳超时 1 s → disarm + 推力清零 | 固件代码 |
| SIL 安全 | `mcu_sim` 永远 armed、心跳超时未实现；`hw_manager` 不启动 | 代码 |
| 测试 | 4 套共 347 例全绿；`check_docs_contract.py --check` OK | 本次实测 |
| 实机部署 | `scripts/deploy.sh` rsync 到 `nvidia@192.168.16.10`，只同步文件不 build | 代码 |

### 2.6 Agent 崩溃/失效时的现行后果（重要）

| 场景 | 现行后果 |
|---|---|
| Agent 崩溃/卡死，最后动作是 `/task/run` 列表 | task_runner 继续跑完整列表，无人监督（高） |
| 最后动作是 `/task/exec` 或 BasicMotion goal | 该任务/动作继续执行；位置类超时**不 hold**，船继续走（中~高） |
| Agent 卡但进程在（LLM 超时） | 没有任何机制收船（高） |
| `basic_motion` 崩溃 | MCU 保持 armed、执行最后 setpoint（高） |
| `hw_manager` 崩溃（REAL） | 1 s 后 MCU disarm、推力清零（中） |
| SIL 下 `basic_motion` 崩溃 | `mcu_sim` 永远 armed，无保护（高，仅调试） |

---

## 3. 需求与非目标

**需求（用户原话）**：Agent 读取摄像头图像；给它很多 skill：定航点、执行 basic motion、
执行 task_runner 基础任务、对准某个物体（复用 `_align_to_class`）、自己规划并生成可复用基础任务；
仿真调试接 API；真机部署本地模型（AGX Orin 32GB，初始设想 Qwen 3B/7B 可行）。

**非目标（计划明确不做）**：不替换控制栈/不新增 setpoint 写者；不做逐帧 VLM 控制；
不把模型输出直接映射成推力/速度；v1 不生成 Python 代码；不承诺 `_align_to_class` 现状可用。

---

## 4. 现状诊断（按优先级）

### 4.1 可直接复用

- BasicMotion 11 命令（有契约测试）；task_runner 44 任务；`vision`+`position` 感知；
  `PoseInfo`/`/zit6/state/*` 状态；MJPEG 图像；SIL 无头仿真可跑控制闭环；
  4 套测试 + 文档契约 + launch 契约。

### 4.2 P0 缺陷（计划的前置条件）

| # | 缺陷 | 影响 |
|---|---|---|
| G1 | 类别表四套不一致 | LLM 用错类别/名字；巡线默认不可用 |
| G2 | `_align_to_class` 无收敛、内参过期、单目假点 | "对准"不可验收 |
| G3 | 无上层安全回路 | Agent 死了船继续跑 |
| G4 | `/task/exec` 异步无结果 | Agent 无法知道技能成败 |
| G11 | timeout 不可调（硬编码 60 s、无上限）；位置类超时不 hold | "超时"≠"停船" |

### 4.3 P1/P2 缺口

`/task/run` 并发无保护；`/task/stop` 子模块中断不完整；`/nav/navigate_to` 只规划不执行；
`/perception/objects` 无 TTL/START 不重置；`PoseInfo` 无 `origin_valid`/频率低；
实机无 ROS 图像；go2rtc 二进制未入库；无真实图像评测集（`datasets/` 不入库、`uv_recordings/` 空）；
无 episode 录制/回放工具；SIL 无心跳失效保护；`task_runner` 文档滞后（参数名/任务数/status 频率）。

### 4.4 环境阻塞项（REAL）

仓库是 Jazzy/24.04；git 里有实机 Foxy/Python 3.8-3.9 痕迹（robotcup 分支「适配 foxy」、
主分支「Python3.8 兼容」）；仓库无任何 Orin/JetPack 版本记载。若 AGX 现在是 Ubuntu 20.04/Foxy，
主分支无法直接 build。选项：刷 JetPack 7.2+（24.04，推荐）或 aarch64 Jazzy 容器。
**现场确认命令**：`cat /etc/nv_tegra_release`、`cat /etc/os-release`、`python3 -V`、`echo $ROS_DISTRO`、
`nvidia-smi`/`cat /sys/devices/platform/gpu.0/load`、`nvpmodel -q`、`free -g`、`df -h /`。

---

## 5. 计划

### 5.1 架构与原则

```
[mission 自然语言/规则] → [uv_agent: agent_node（LLM，≤0.5 Hz）]
                              │ observation：图像（MJPEG 快照）+ 结构化 JSON
                              ▼
                        [skill_server（/skill/execute action）]
                              │ 原语：go_to/move_body/travel/hold/wait/velocity_timed
                              │ 复用：run_task（→ task_runner 新 /task/execute）、run_macro
                              │ 视觉：align_to_class/approach_object/get_snapshot
                              ▼
                  ┌───────────┴────────────┐
            /basic_motion action      task_runner（新增 /task/execute）
                  │                        │
                  └────► MCU（SIL: mcu_sim / REAL: STM32）◄────┘
```

**设计决策 D1~D12**：

| # | 决策 | 理由/替代 |
|---|---|---|
| D1 | LLM 不进实时环，事件驱动 ≤0.5 Hz | 本地 4B 单次决策约 3~6 s；底层 10~200 Hz；艇速 0.3~1 m/s 时一次决策走 1~6 m |
| D2 | 唯一运动写者不变；Agent 只调 skill action | 单写者/收尾/抢占语义是控制栈核心保障 |
| D3 | 统一 `ExecuteSkill` action（skill_name+params_json+timeout；result=success/message/data_json；feedback=progress/state） | `/task/exec` 无结果不能当"手"；统一 action 避免几十个 msg 类型 |
| D4 | 复用优先：基本命令 + task_runner 任务包装 + 3 个新视觉技能 | 44 任务已沉淀竞赛流程，重写是双份维护 |
| D5 | 跨模式图像统一走 MJPEG 快照 | 实机没有 ROS 图像；仿真同路径 |
| D6 | 双后端 = OpenAI Chat Completions 抽象，只换 base_url/model/api_key；主路径严格 JSON + 校验，不依赖原生 function calling | 云端/本地都兼容；3B/4B tool call 不稳定 |
| D7 | 每步一个 JSON 动作、单技能在飞、结果回下一轮 observation | 小模型长上下文/多步规划弱；禁止开环连发 |
| D8 | 自生成技能 v1 = 受限宏（JSON 组合既有技能），不生成代码 | 可校验/可回放/可人工审批；代码生成风险不可接受 |
| D9 | 独立 supervisor + `basic_motion` hold/estop + 默认影子模式/显式使能 | Agent 崩溃后船继续跑；固件心跳保护只覆盖 hw_manager 死 |
| D10 | 新包 `uv_agent` 放 `workspace_auv`，不依赖仿真包（I6） | SIL/REAL 共用；有 AST 测试强制 |
| D11 | 真机首发 Qwen3-VL-4B Q4（llama.cpp），3B/7B/8B 按评测门槛切换 | 32 GB 不是瓶颈；4B 决策 3~6 s，8B 7~11 s；4B 工具调用明显强于 3B |
| D12 | 当前 SIL-only：REAL 只做设计/静态核查，M6 单列 | 仓库当前范围；AGX 环境未确认 |

### 5.2 决策循环与协议

状态机：`INIT → READY → OBSERVE → DECIDE → EXECUTE → OBSERVE … → DONE`
（`ESTOP` 锁存；`SAFE_HOLD` 用于后端超时/连续非法输出/前置失败）。

- **Observation**：文本 JSON（位姿/速度/armed/任务进度/按类聚合的物体[含 age]/检测摘要/
  巡线/ArUco/上次技能结果/安全状态）+ 最多 2 张图（前视 annotated；需要精确操作时加下视）。
  图像缩到长边 640~960、JPEG q85；历史不保留旧图，只保留文本摘要。
- **动作输出**（严格二选一）：

```jsonc
{"thought":"≤40 字","skill":"go_to","params":{"x":3.0,"y":0.5,"z":1.0,"yaw":0.0}}
{"thought":"已完成","final":{"status":"success","report":"..."}}
```

- **校验四层**：JSON 解析（失败重试 1 次）→ schema/白名单 → 参数范围/单位/坐标系 →
  运行前置（位姿新鲜、已 START、armed、无错误、无其他技能在飞）。
- **失败策略**：技能失败进下一轮 observation，最多重试 2 次；后端超时重试 1 次→SAFE_HOLD；
  连续 3 轮非法输出→SAFE_HOLD；ESTP 后仅显式 resume 恢复。
- **时间预算**：决策 2~6 s（本地 4B）；单技能超时由技能层计算（30~180 s）；LLM 不填 timeout。

### 5.3 技能层

统一 `ExecuteSkill.action`：串行（新 goal 在旧技能未完成时 reject "busy"，不制造第二套抢占语义）；
可取消（cancel → 取消底层 BasicMotion goal → 触发 hold）；超时即 cancel（不依赖 BasicMotion 的
`motion timeout`，因为位置类超时不停船）；前置检查失败返回 `not_ready`/`rejected`。

**v1 技能清单**（参数有界，底层已存在/需新增）：

| skill | 参数 | 底层 | 状态 |
|---|---|---|---|
| `start` | — | BasicMotion START | 复用 |
| `go_to` | `{x,y,z,yaw}` odom 绝对 | SET | 复用 |
| `move_body` | `{dx,dy,dz,dyaw}` body 偏移 | BMOVE | 复用 |
| `travel_to` / `travel_body` | odom 绝对 / body 偏移 | WTRAVEL/BTRAVEL | 复用 |
| `hold` / `wait` | — / `{duration_s}` | STAY / task wait | 复用 |
| `velocity_timed` | `{frame,vx,vy,vz,vyaw,duration_s}`（限幅） | B/WVELOCITY | 复用（限制） |
| `run_task` | `{name,params}`（task_map 白名单） | task_runner `/task/execute` | 需新增 action |
| `run_macro` | `{name,args}` | 宏引擎 | 需新增 |
| `align_to_class` | `{class,instance?,target_distance_m?}` | **新实现**（见下） | 需新增 |
| `approach_object` | `{class,target_distance_m?}` | `/perception/objects`+SET | 需新增 |
| `get_snapshot` | `{camera,annotated?}` | MJPEG | 需新增 |
| `follow_line` / `arrow_surface` / `release_sampler` | 各自参数表 | task_runner | 复用（竞赛脚本） |
| `drop_beacon` / `take_water_sample` / `get_sample` | 各自参数 | task_runner | 复用（无物理回执） |

**`align_to_class` 重写（P0）**：从 `/perception/objects` 取 class(+instance) 且 age≤2 s 的最近目标 →
目标点=物体 odom(x,y)，保持 z/yaw → 以 0.1~0.3 m 步长 SET(axes=xy) → 收敛判据：距离≤0.15 m
或连续 3 步改善<0.02 m → 总时长≤20 s、步数≤40 → 返回 `{final_distance_m,final_pose,object_pose,steps}`；
无新鲜物体 → 明确失败（不盲走）；旧 `_align_to_class` 保留给竞赛流程直到新技能在 GPU SIL 验收。

### 5.4 timeout 设计（用户特别要求）

**现状问题**：`timeout<=0`→硬编码 60 s；无参数/上限；task_runner 仅 `wtravelxy` 暴露；
位置类超时不 hold；`WTRAVEL` 两阶段共用一个 timeout。

**四层设计**：

1. **BasicMotion**：参数 `default_timeout_s=60`、`max_timeout_s=180` + clamp；新增 Goal 字段
   `hold_on_timeout`（默认 false=现行为，true=超时先 hold 再 abort）；Result 增加
   `code/elapsed_s/final_pose`；Feedback 增加 `elapsed_s/eta_s/target_active`；
   `PoseInfo` 增加 `origin_valid`。
2. **task_runner**：所有运动 handler 接受 `timeout_s`（兼容 `timeout`/旧 `time_out`）并转发；
   任务参数 schema 校验/dry-run（P1）。
3. **skill_server**：唯一计算 timeout 的地方；LLM 不参与。
4. **Agent/监控**：watchdog = T+1~2 s；到期先 cancel（触发 hold）；兼容期再补 STAY；
   结果码进下一轮 observation，最多重试 1 次（×1.5，不超上限）。

**距离函数**：

```text
t_lin = max(d_xy / v_xy, d_z / v_z)
t_yaw = d_yaw / omega
WTRAVEL/BTRAVEL: t_motion = t_yaw + max(t_lin, t_step)   # 两阶段共用预算
T = clamp(ceil(overhead + k_safety * t_motion), min_T, max_T)
```

默认：`v_xy=0.20 m/s`、`v_z=0.12 m/s`、`omega=12°/s`、`overhead=3 s`、`k_safety=1.8`、
`min_T=10 s`、`max_T=120 s`（硬上限 180）。

示例：1 m→12 s；2 m→21 s；5 m→48 s；10 m→93 s；20 m→120 s（上限）；下潜 1 m→18 s；
转 90°→17 s；转 180°→30 s；目标在背后前进 2 m→48 s；velocity 5 s→13 s；STAY/START→10 s。

**自校准**：每次成功运动把 `(d_xy,d_z,d_yaw,elapsed)` 写入 `youlong/memory/speed_model.json`；
用实测 p20 速度替代默认值；`v_used = clamp(p20, 0.6*default, default)`（最多比默认快 40%，
避免一次顺流就估出不可能的时间）；样本<10 用默认；`timeout_scale` 人工可调。
原则：timeout 是**失败边界**不是调度目标，宁松勿紧；超时后不盲重试。

### 5.5 自生成技能（宏）

MacroSpec（JSON）：`{name, version, description, params_schema, steps:[{skill,params,timeout_s}],
provenance, tests}`。约束：只允许技能白名单（非 start/非速度/非 force/竞赛脚本需显式 allowlist）；
最大 20 步、嵌套≤2、禁止循环/递归；必须带单步 timeout，总超时≤180 s；变量只允许 `$param` 替换。

生命周期：先成功执行一次 → 生成宏 → 校验 → sim 试跑（回放/无头）→ 人工审阅 → 入 `youlong/memory/skills/`
→ Agent 工具目录出现 `run_macro`。真机上 Agent 不得自动创建/启用宏。v2 若要做代码生成，
必须：独立沙箱进程、只能调 skill action、静态检查+单测+SIL 回放、人工审阅、回滚开关。

任务级规划：mission 可先产出 3~5 步短期计划，但每步都重新观察再决策（可偏离/重规划）。

### 5.6 安全

- **独立 `agent_supervisor` 进程**：订阅 `/agent/heartbeat`（2~5 Hz）；丢失 >1.5 s →
  取消在飞技能 → `/basic_motion/hold` → 若位姿失联再 `/basic_motion/estop`；提供
  `/agent/estop`（锁存）/`/agent/resume`；不写 setpoint。
- **`basic_motion` 新增服务**：`/hold`（取消当前 goal + 当前位姿 setpoint）、`/estop`
  （推力清零 + 锁存拒绝新 goal）、`/clear_estop`。
- **参数/围栏**：单次位移≤5 m；速度≤0.4 m/s、duration≤10 s；z 相对 START ∈[-1, max_depth 默认 5 m]，
  并按 `origin_z` 算绝对深度；odom 平面围栏默认 ±15 m；角度/时长上限；不允许 force。
- **使能门**：`actuation_enabled` 默认 false（影子模式），真机需 `/agent/enable`。
- **重布防**：检测 `is_armed` 0→1 跳变（固件 re-arm 会重设 home offset）→ 中止技能、清空 odom 假设。
- **黑匣子**：`decisions.jsonl`（observation→决策→技能结果）、`summary.json`、episode bag。
- **SIL 可测**：`kill -9 agent` ≤1 s 收船/保持；技能超时底层 goal 被 cancel（日志 `cancelled`）；
  越界/超深/超速被拒；连续非法 JSON → SAFE_HOLD。

### 5.7 图像与类别表

- `CameraSource`：`MjpegSource`（sim+real 统一推荐）、`RosImageSource`（仅 sim 调试）、
  `MockSource`（无 GPU 开发）。抓帧失败标记 `image_unavailable`，不阻塞运动安全。
- 权威类别表（P0）：`vision` 从 `model.names` 发布 `/perception/class_map`（或配置）；
  Agent 只用该映射，不硬编码；部署显式 `model_path`；新增话题要同步契约与测试白名单。

### 5.8 真机部署与模型选型

| 候选 | 4bit 权重/视觉 | 全栈内存（含 ROS/YOLO/OS 3~6 GB） | 单次决策（1 图 640~960） | 结论 |
|---|---|---|---|---|
| Qwen3-VL-4B-Instruct | ≈3.3 GB | ≈9~12 GB | **3~6 s** | **首选** |
| Qwen2.5-VL-3B | 1.93+0.85 GB | ≈4.6 GB | 3~6 s | 极限低延迟备选；tool call 弱 |
| Qwen2.5-VL-7B | 4.68+0.85 GB | ≈11~14 GB | 3.5~5.5 s（TTFT 高） | 备选；成熟、KV 小 |
| Qwen3-VL-8B | ≈6.2 GB | ≈12~15 GB | **7~11 s** | 仅当 4B 评测不过 |
| Qwen3-VL-30B/32B | 20 GB+ | 很紧 | 不可接受 | 不建议 |

数字依据：AGX Orin 32GB 峰值带宽 204.8 GB/s；第三方 llama.cpp 实测 Qwen3-VL-4B Q8_0
720p TTFT 1.83 s / 23.2 tok/s，8B Q4 TTFT 4.0 s / 18.6 tok/s；Qwen3-VL 约 32 px/token
（1280×960≈1200 img tokens，640×480≈300）；Qwen3-VL KV=144 KB/token（8K 上下文 1.18 GB）。
32 GB 不是瓶颈；瓶颈是 prefill/视觉塔延迟、与 YOLO 抢 GPU/CPU、热降频（15~40 W）。

推荐：llama.cpp `llama-server`（CUDA sm_87）+ Qwen3-VL-4B Q4_K_M + mmproj Q8，
ctx 4~6K、max_tokens≤128、图长边 640~960、事件驱动。仿真/桌面期用云端 OpenAI 兼容 API
（DeepSeek flash：vision+tools+JSON，单次约 $0.0004，1 万次≈$4）；现场必须能断网跑本地
（`backend: auto` 探测失败即本地；本地超时→SAFE_HOLD）。不建议在 Orin 上走 AWQ/GPTQ/FP8
（收益小、坑多）；TensorRT-LLM 不支持 Jetson，替代是 TensorRT Edge-LLM（JP7.2 Orin official，
需 ONNX→TensorRT，二期候选）。

### 5.9 运行数据目录 `youlong/`（已创建）

```
youlong/
├── README.md / .gitignore（入库）
├── episodes/<id>/     # meta.json + decisions.jsonl + summary.json + report.md + 可选 images/llm_raw/bag
├── memory/            # object_registry.json、speed_model.json、mission_history.jsonl、
│                      # class_map.json、skills/（审阅过的宏）
├── reports/           # 评测/复盘报告 + 模板（入库）
├── logs/、tmp/        # 滚动日志/临时（忽略）
```

- 默认路径 `<repo>/youlong`；ROS 参数 `youlong_root`、环境变量 `YOULONG_DATA_DIR` 覆盖；
  实机找不到仓库根回退 `~/.ros/youlong`；不可写只打 ROS 日志，不影响安全。
- 保留：logs 20 MB×5 滚动；episodes 保留最近 30 个或 2 GB；tmp 启动可清。
- 硬规则：不写 API key（日志脱敏）；默认不存原始图像（只存送给 VLM 的降采样帧）；
  memory 只用于加速，运动前必须用当前 observation 核对；大 bag 交给 `ros2 bag record`。

### 5.10 代码结构与接口改动

**新包** `workspace_auv/src/uv_agent/`：`agent_node.py`（主循环/状态机）、`policy.py`（协议）、
`observation.py`、`camera.py`、`backend.py`、`prompts.py`、`skill_server.py`、`skills/`、`macro.py`、
`timeout.py`、`safety.py`、`supervisor.py`、`runtime_data.py`、`episode_log.py`、`memory.py`；
`config/`（backend yaml、宏库模板、safety_limits.yaml）；`launch/agent_launch.py`；`test/`。
入口：`agent`、`skill_server`、`agent_supervisor`；依赖 workspace_auv 包 + 可选 cv2/httpx，
不依赖仿真包。预设只加 `enable_llm_agent`（不要复用 micro-ROS 的 `enable_agent`）。

**现有包改动（优先级）**：

| # | 包 | 改动 | 优先级 |
|---|---|---|---|
| 1 | `uv_msgs` | 新增 `action/ExecuteSkill.action` | P0 |
| 2 | `uv_control` | `/basic_motion/hold`、`/estop`、`/clear_estop`；timeout 适配（§5.4） | P0 |
| 3 | `uv_task` | `/task/execute` action（复用 ExecuteSkill 类型）；并发保护；全 handler 暴露 `timeout_s`；新增 `align_class`/`approach_object`（或 skill_server 实现，二选一） | P0 |
| 4 | `uv_perception` | 权威类别表；可选 `objects.age_s` | P0 |
| 5 | `uv_task` | 修旧 `_align_to_class` 下视内参 1920×1080 / 单一事实源 | P1 |
| 6 | `uv_nav` | A* 执行器 `/nav/go_to`（或明确 planning-only） | P1 |
| 7 | `uv_task` | `/task/stop` 子模块守卫、`/task/run` 并发保护 | P1 |
| 8 | `uv_perception` | `PoseInfo.origin_valid`、`objects.age_s` | P1 |
| 9 | bringup | `enable_llm_agent` + include（只在预设） | P0（M1） |

合规：新增话题 → `topic_contract.md` + `test_node_split.py:EXPECTED_ADDED_ENDPOINTS`；
参数/入口 → `node_parameters.md`；launch → `launch_entries.md`/`node_dependency.md`；
新文档 → `docs/README.md`。给 action 追加字段需全量重建 `uv_msgs`，新旧节点不要混跑。

### 5.11 里程碑与验收

| 里程碑 | 内容 | 估时 | 验收（可复跑） |
|---|---|---|---|
| M0 | 计划/契约/`youlong` 目录 | 1~2 人日 | docs 契约通过；347 例保持绿 |
| M1 | uv_agent 骨架 + skill_server + 原语 + `/task/execute` + hold/estop + timeout 适配 + 数据目录 | 8~12 | 离线单测；无头 SIL `go_to`/`hold`/`wait` 成功；kill 收船；episode 落盘 |
| M2 | 图像源/observation/类别表/新鲜度过滤 | 3~5 | MJPEG 取帧 <1 s；observation schema 稳定；MockSource 全链路 |
| M3 | LLM 决策 + 双后端 + 宏引擎 + shadow | 5~8 | 100 条决策 schema 100% 合法；云端 50 条非法率<1%；宏 dry-run 单测 |
| M4 | GPU SIL 相机闭环 + 3 基线任务（go_to/align/follow_line）+ 评测集 | 5~10 | 各成功≥2/3；align 距离≤0.3 m；决策 P95≤8 s；无非法运动 |
| M5 | supervisor + 安全参数 + AGX 环境 + llama.cpp/Qwen 部署 + 实测 | 5~8 | kill -9 ≤1 s 收船；AGX 决策 P95≤5 s、内存≤16 GB、10 min 不降频；断网本地全流程 |
| M6 | 真机分阶段（影子→小动作→任务片段→全流程） | 5~10 | 每阶段人可 `/task/stop`；动作有超时、失败可解释；只在有人/急停条件下 |

总估 31~55 人日（不含硬件/GPU/场地等待），兼职约 6~10 周。M0~M3 可在当前无 GPU 机器完成；
M4 必须有 GPU 机器；M6 受 AGX 环境与场地阻塞。

### 5.12 测试与评测

- L0 静态/单元（当前机器可跑）：协议解析/参数校验/宏校验/observation 渲染/mock ROS/
  timeout 估值/数据目录；文档+launch 契约；现有 347 例只增不减。
- L1 无头 SIL 控制闭环：console 引擎 + uv_sim + basic_motion + skill_server + MockSource。
- L2a 离线协议评测：预抽帧 + mock LLM → schema 合法率/延迟。
- L2b bag 回放 shadow：GPU 机录 mcap，本机回放，Agent 只决策不动船（可复现）。
- L2c 回放+控制桩：回放图像 + console 物理（未验证，需实测）。
- L3 GPU SIL 相机闭环：3 基线任务 + 评测集 + bag/decisions 入档。
- L4 实机：影子→小动作→片段→全流程（有人/急停条件下）。
- 指标：任务成功率、决策次数、JSON/tool-call 合法率（≥99%）、决策准确率（人工标注≥90%）、
  P50/P95 延迟、tokens、非法运动=0、越界请求数、超时/失败率、人工干预；真机 TTFT/TPS/内存/温度。

---

## 6. 关键假设与不确定性（请评审挑战）

1. **"LLM 只做任务层"是否足够**：如果比赛任务需要更细的视觉反馈（例如根据画面微调对准），
   任务层 LLM 的 3~6 s 延迟是否可接受？是否应该把 VLM 也放进某些视觉伺服环（例如 1~2 Hz 的
   "选目标"而不是"控制量"）？
2. **统一 JSON 技能接口 vs 每技能一个 action 类型**：JSON schema 校验更灵活，但类型安全/工具
   自动生成/LLM 理解难度如何权衡？
3. **宏 vs 代码生成**：宏是否过于受限、无法表达"根据检测结果分支"的可复用流程？
   如果允许有限分支/循环，安全边界怎么定？
4. **timeout 距离函数+自校准**：默认速度（0.2/0.12 m/s、12°/s）是否过于保守/激进？
   p20 自校准是否会在水流/负载变化时产生危险的长 timeout？`hold_on_timeout` 是否够？
   Agent 客户端 watchdog 与服务端 timeout 的双重机制是否冗余/冲突？
5. **4B vs 3B/7B/8B 与运行时**：Orin 32GB 上 llama.cpp + Qwen3-VL-4B 的图文+工具调用
   组合是否被实际验证过？TTFT 1.5~2.2 s 的估算是否可信？是否应该直接用 3B 保延迟或
   8B 保质量？是否该考虑 TensorRT Edge-LLM？
6. **安全监督器放在 ROS 层是否足够**：如果 agent/supervisor 同进程崩溃、DDS 卡死、
   `basic_motion` 崩溃，谁收船？是否需要 MCU 侧看门狗/独立硬件急停/操作手开关？
   真机是否要求人始终在环？
7. **观测/图像**：VLM 看 annotated 图（class_id:conf 文本）是否足够？是否应给原图？
   图像缩到 640~960 是否丢失对准/障碍信息？MJPEG 单帧抓取延迟（等下一帧）对决策的影响？
   是否应该让 `vision` 增加节流图像话题（代价是大图走 DDS）？
8. **`align_to_class` 改为基于 `/perception/objects`**：该话题只增不删、需要运动视差、
   10 Hz、无 age 字段。用它做对准是否可靠？是否应保留 task_runner 的下视双目交会并修内参？
9. **里程碑/工作量**：31~55 人日是否高估/低估？MVP 应该砍到哪一步？M4（GPU SIL）
   与 M5（安全+部署）的顺序是否合理？是否应该先做安全再做功能？
10. **评测**：shadow 回放 + 3 个基线任务 + 50~200 条标注是否足以证明"可以上真机"？
    还缺哪些测试（故障注入、对抗输入、长时间稳定性、功耗）？
11. **数据目录/记忆**：`youlong/` 的日志/记忆设计是否合理？宏库的人工审批流程会不会
    成为瓶颈？`speed_model` 自校准是否会被错误样本污染？是否需要版本化/回滚？
12. **外部 API 依赖**：仿真期用云端 API 是否会让 prompt/协议过度拟合云端大模型能力，
    而本地 4B 表现不同？如何保证两端行为一致（同一 schema、同一评测集）？
13. **系统集成**：新包 `uv_agent` 与 `task_runner`/`basic_motion` 的职责边界是否会随功能
    膨胀而模糊？是否应该做一个独立的"技能执行器"包（`uv_skill`）而不是塞进 `uv_agent`？
14. **AGX 环境路线**：刷 JetPack 7.2+ vs 容器化 Jazzy，哪个风险更低？刷机是否影响
    MCU/micro-ROS/相机驱动？是否有回滚方案？
15. **过度设计风险**：宏、自校准、双后端、supervisor、数据目录、L2a/b/c 评测体系……
    对"先做一个能跑 demo"的目标是否太多？哪些可以延后？

---

## 7. 请评审重点回答的问题

请按以下格式输出（中文），并明确区分「必须改（阻塞）」「建议改」「可选/后续」：

1. **总体判断**：这个计划是否能达成目标？最大的 3 个风险是什么？
2. **架构**：LLM 任务层 + 技能层 + 独立 supervisor 的分层是否合理？有没有更简单/更稳的替代
   （例如行为树、纯规则状态机 + VLM 只做感知、代码即策略等）？
3. **技能接口**：`ExecuteSkill`（JSON params）vs 类型化 action，哪个更适合 3B/4B 模型与安全校验？
   技能粒度是否合适（是否拆得太细/太粗）？
4. **timeout 方案**：距离函数 + 自校准 + `hold_on_timeout` 是否可靠？默认参数怎么定？
   还有哪些边界情况（多轴同时、转向+前进、被抢占、DDS 延迟）需要处理？
5. **安全**：独立 supervisor + hold/estop 是否足够？上真机前还必须补什么（硬件急停、
   MCU 侧看门狗、人工确认、保险策略）？
6. **模型/部署**：4B/llama.cpp 的选型与延迟估算是否可信？有没有更合适的模型/运行时？
   仿真云端 → 真机本地的迁移风险如何控制？
7. **感知**：MJPEG 单帧 + YOLO 结构化信息 + 类别表修复，是否足以支撑 VLM 决策？
   `align_to_class` 用 `/perception/objects` 的方案是否可行？
8. **自生成技能**：宏方案是否满足"自己规划、生成可复用基础任务"的需求？应该怎么设计
   参数化/分支/失败处理？是否值得在 v1 就做？
9. **里程碑**：M0~M6 的切分、顺序、工作量是否合理？MVP 应该怎么砍？
10. **测试/评测**：还缺哪些关键测试？如何证明"可以上真机"？
11. **补充建议**：如果你只能给 5 条建议，最希望我改哪 5 处？
12. **遗漏**：本审查书/计划里有没有明显没考虑到的重要问题（比赛规则、水池环境、
    电磁/通信、时钟同步、功耗、合规、人员操作流程等）？

---

## 8. 待用户/硬件确认的事项（评审可 assumed 为未知）

| # | 待确认 | 影响 |
|---|---|---|
| Q1 | AGX 当前系统/ROS/JetPack 版本、内存/磁盘 | 决定真机能否直接 build（最大阻塞） |
| Q2 | 是否有 GPU 开发机跑 SIL 相机闭环、何时可用 | M4 硬依赖 |
| Q3 | 比赛任务/规则（SAUVC 2026？自主完赛 vs 人在回路） | 技能清单/评测场景/安全等级 |
| Q4 | 云端 API 提供方/预算/图像外传许可 | 仿真后端选择 |
| Q5 | "对准物体"的目标语义（正上方？保持距离？哪个 class/instance） | align 技能参数/验收 |
| Q6 | 是否接受"宏"而非代码生成 | §5.5 边界 |
| Q7 | 真机是否允许 Agent 在有人池边自主运动、急停责任人 | 安全门/验收 |
| Q8 | 是否需要 HIL（真 MCU + 仿真）联调 | M5 范围 |

---

## 附录 A：关键数字速查

| 项 | 值 |
|---|---|
| 控制频率 | basic_motion 命令异步执行；pose_info 设计 30 Hz/实测 ~15.6 Hz；相机设计 20/30 Hz/历史实测 ~8~10 Hz |
| 运动容差 | x/y/z 0.1 m；yaw 5° |
| 步进参数 | STEP_X 0.6 m、STEP_Y 0.4 m、STEP_PERIOD 0.2 s |
| 默认 timeout | 硬编码 60 s（≤0）；计划改为参数+距离函数 |
| 相机分辨率 | 前视单目 1280×960（stitched 2560×960）；下视单目 1920×1080（stitched 3840×1080） |
| 图像 token | Qwen3-VL：1280×960≈1200、640×480≈300；Qwen2.5-VL：1564/391 |
| AGX 内存 | 4B Q4 全栈≈9~12 GB；8B≈12~15 GB；32 GB 非瓶颈 |
| 决策延迟 | 4B 本地 3~6 s；8B 7~11 s；云端 2~5 s（未核实） |
| 决赛式工作量 | M0~M6 约 31~55 人日 |

## 附录 B：仓库证据锚点（给能访问仓库的人）

- 运动：`workspace_auv/src/uv_control/uv_control/basic_motion.py:BasicMotionNode`
- 任务：`workspace_auv/src/uv_task/uv_task/task_runner.py:TaskRunnerNode.task_map`
- 对准：`task_runner.py:_align_to_class/_search_for_class/_triangulate`
- 感知：`workspace_auv/src/uv_perception/uv_perception/{vision,position}.py`、
  `workspace_auv/src/datas/*.pt`（gitignore）
- 图像：`vision.py:VisionNode/_MjpegHandler`；实机无 ROS 图像
- 契约：`docs/interfaces/{topic_contract,service_action_contract,launch_entries}.md`、
  `docs/node_parameters.md`、`docs/frames/{frame_convention,extrinsics_reference}.md`
- 测试：`workspace_sim/src/uv_sim/test/`、`uv_control/test/`、`uv_task/test/`、`uv_mapping/test/`
- 计划书全文：`docs/agent/auv_agent_plan.md`（1161 行）
- 四份调研：`docs/agent/research/{perception,skills,sim_test,deployment}.md`
- 数据目录：`youlong/README.md`
