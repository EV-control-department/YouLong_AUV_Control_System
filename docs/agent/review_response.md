# 对 Gemini 4 评审的回应（以我为主）

> **审查对象**：`docs/agent/review_brief.md` + Gemini 4 的 12 模块评审意见（2026-10-20）。
> **本文立场**：不照单全收、也不护短。逐条判断「采纳 / 部分采纳 / 不采纳」，并纠正评审中与
> 仓库代码不符的机制细节；最后给出**修订后的 v1 计划**与执行顺序。
> **结论**：评审的方向判断（跨层状态、对准几何、安全链路、MVP 裁剪）**大部分正确且重要**，
> 按它改能让计划更稳；但有 5 处机制/事实需要纠正，2 处建议属于「过度修正」，不采纳。

---

## 0. 一句话结论

**采纳 6 条阻塞级意见、5 条建议改；纠正 5 处事实/机制；拒绝 2 处过度修正。**
修订后的 v1 从「先搭 Agent 框架」改为「先修 P0 地基 + 硬安全 → 最小混合模式 Agent →
尽早 GPU 视觉闭环 → Orin 容器化水池实测」；MVP 从 31~55 人日压缩到 **16~25 人日**。

---

## 1. 先纠正评审中的事实/机制问题（重要，影响修法）

### 1.1 `task_runner._cmd_*` 撕裂：风险真实，但不是"通用瞬间猛冲"

评审说：「Agent 先用 BasicMotion 移动 5 m，随后调用 task_runner 单轴任务，`_cmd_*` 旧值会让
AUV 瞬间向旧坐标猛冲」。

**代码事实**（`task_runner.py` 各 `_task_*`）：

- 单轴任务（`setx`/`sety`/`setz`/`setrz`/`setxy`/`setxyz`/`wmovex`…）虽然**把 `_cmd_*` 填进
  target 的其它轴**，但同时传了 `axes="x"/"xy"/"xyz"` 等；`basic_motion.fuse_target_axes()`
  只应用 `axes` 列出的轴，**其它轴沿用 basic_motion 自己的上一目标，不会用 task_runner 的
  `_cmd_*` 值**。所以这些任务不会因为 `_cmd_*` 旧值把船拉走。
- 真正危险的是 **full-axis 且参数可省略** 的任务：
  - `navigate`：`x/y/z/rz` 全部用 `p.get(..., self._cmd_*)` 兜底、axes=`xyzrz` → 若 Agent 调用
    `run_task("navigate", {})`，会用旧 `_cmd_*` 作为**完整目标**，确实可能瞬移；
  - `setxyzrz` / `setxyrz`：`rz` 可省略，省略时用旧 `_cmd_yaw` 且 axes 包含 `rz` → 会用旧 yaw；
  - `release_sampler` / `follow_line` 内部还会用 `_cmd_*` 做相对/跟踪判断（不直接跳，但会漂）。
- 另外，`task_runner` **订阅了** `PoseInfo`（`_pose_cb` 维护 `_robot_pose`），只是**没有**用它
  回写 `_cmd_*`；所以"修同步"在实现上很便宜。

**结论**：评审的**担忧成立**（跨层状态不一致是真的），但**机制描述过宽**。修法不是"把
skill_server 并入 task_runner"，而是：

1. `task_runner` 在每次执行任务前用最新 `PoseInfo` 同步 `_cmd_*`（新增 `_sync_cmd_from_pose()`，
   位姿过期则拒绝执行并报错）；
2. 对 Agent/生成式调用强制显式全参数（不依赖 `_cmd_*` 兜底）；带 full axes 的任务必须给全；
3. **运动所有权互斥**：skill_server 与 task_runner 同一时刻只能有一个运动生产者
   （skill_server 在飞时 task_runner 拒绝执行；反之亦然）。

### 1.2 `WTRAVEL` 的 360° 转向：评审的直觉对，具体公式不对

评审说：WTRAVEL 目标在正后方且要求保持原朝向时，需要「转 180° 过去再转 180° 回来，共 360°」。

**代码事实**（`basic_motion.py:_travel_world`）：

- `dist_xy > 0.01` 时，`_travel_world` **完全忽略传入的 `rz`**：第一阶段把 yaw 转向
  `bearing = atan2(Δy, Δx)`，第二阶段沿 body-x 前进，最终 yaw = bearing。**没有第二阶段转回
  target_yaw 的动作**（action 文件也写明 WTRAVEL 的 yaw 被忽略）。
- 只有 `dist_xy ≤ 0.01` 时，才走"直发深度/偏航"，此时才应用 `rz`。

**结论**：不会出现 360°；但评审提醒的"我的公式漏了转向到 bearing 的时间"是**对的**。
正确修正：

```
WTRAVEL/BTRAVEL（dist > 0.01 m）：
    bearing = atan2(t.y-p.y, t.x-p.x)
    t_turn  = |wrap_deg(bearing - p.yaw)| / omega
    t_move  = max(d_xy/v_xy, d_z/v_z, n_steps*step_period)
    t_motion = t_turn + t_move
dist ≤ 0.01 m：t_motion = |wrap_deg(target_yaw-p.yaw)| / omega + small
```

若任务确实需要"到达后保持指定 yaw"，应该用 **SET**（全轴）或在技能层加一步 `SET(rz)`，
而不是指望 WTRAVEL——这与仓库现状一致（`navigate` 任务就是 SET）。

### 1.3 WMOVE 的"步进下界 3 m/s"：不成立

评审说 STEP_X=0.6/STEP_PERIOD=0.2 ⇒ 3 m/s，`v_xy=0.2` 远低于步进下界。

**纠正**：3 m/s 是**setpoint 调度上限**（每 0.2 s 更新一个 0.6 m 的步进目标），不是物理速度。
`_step_move_world` 每步调用 `_wait_step_convergence()`，以**实测速度**（`vel_body`）判断收敛，
到不了就等/继续，物理速度仍由推力、阻力、PID 决定。因此 `v_xy=0.2` 作为保守物理速度是合理的，
不是"低于步进下界"。

**但采纳其"settle margin"建议**：overhead 从 3.0 提到 **4.5 s**，覆盖初始加速 + 最后 0.1 m 静差
收敛 + action 往返。

### 1.4 `hw_manager` 不能拿 `/zit6/cmd/setpoint` 活跃度当 `basic_motion` 心跳

评审建议：`hw_manager` 监控 `/zit6/cmd/setpoint`，0.5 s 没刷新就停心跳/disarm。

**纠正**：`basic_motion` **不周期重发 setpoint**——它只在命令下发时 publish
（`_send_setpoint`/`_send_velocity`/`_send_force`），悬停/保持期间完全静默。用它当活跃度会
误杀（船一停就 disarm）。

**正确修法**：新增 **`/basic_motion/heartbeat`**（10 Hz，`std_msgs/UInt32`）或使用 ROS 2
liveliness QoS；`hw_manager` 在 armed 状态下 >0.5~1.0 s 收不到 → **停发 `/zit6/cmd/agxhbt`**
（让 MCU 1 s 后自动 disarm）或直接下发 disarm；同时 SIL 的 `mcu_sim` 补上 1 s 心跳超时 disarm
（现在永远 armed，安全测试是假阳性）。

### 1.5 `/perception/objects` 不适合做细对准：同意；但"高度计算水平偏移"不是通用解

- 同意：`/perception/objects` 是多帧单目射线交会 + odom 系 + 无 TTL，**不适合**局部视觉伺服；
  细对准时 AUV 悬停、没有视差，交会要么不出点要么协方差大；odom 漂移会把"对准物体"变成
  "向历史 odom 坐标打点"。
- 但评审的替代方案之一"用高度计/深度计估算离底高度 → 水平偏移"只在**目标在池底且已知池底
  深度**时成立；压力计给的是机体深度，不是"到目标的斜距"，目标在墙上/漂浮物上就失效。
  **主方案**应是**瞬时下视双目 2-ray 交会**（与 `task_runner._triangulate` 同思路，但修内参、
  加收敛/失锁退出）；像素误差 + 已知物体现宽只能作为 fallback。

---

## 2. 逐模块判断

| # | 评审模块 | 判断 | 我的处理 |
|---|---|---|---|
| 1 | 总体判断/三大风险 | **采纳方向** | 跨层状态、align 几何、安全断层都是真问题；但按 §1 修正机制后纳入 P0 |
| 2 | 架构（双状态中心） | **部分采纳** | 不把 skill_server 并入 task_runner（保留分层），改为 `_cmd_*` 同步 + 运动所有权互斥 |
| 2 | 混合 FSM/BT + VLM 异常接管 | **采纳（v1 就做）** | 默认 `mode=hybrid`：确定性任务脚本/FSM 为主线，VLM 在 4 个决策门接管；保留 `llm_driven` 调试模式 |
| 2 | VLM 只选目标/触发对准/验收 | **采纳** | 高频对准闭环完全在技能内部（5~10 Hz），VLM 不进伺服环 |
| 3 | 单一 ExecuteSkill + 强类型 schema | **采纳** | ROS 层统一 action；LLM 层用 **tagged union + Pydantic 二次校验**，不允许自由拼字符串 |
| 3 | 砍/降级 `velocity_timed` | **采纳** | LLM 不可见速度命令；需要微动用 `nudge_body`（BMOVE，单次 ≤0.5 m，闭环到位） |
| 3 | 合并 `go_to`/`travel_to` | **部分采纳** | 对外合并为 `move_to_point`（`mode: auto|direct|straight`），底层语义在文档保留；auto 路由按距离 |
| 4 | 砍 v1 在线 p20 自校准 | **采纳** | v1 只用**静态分段公式 + 人工 `timeout_scale`**；`speed_model.json` 只记录不自动生效 |
| 4 | 修正 WTRAVEL 转向/两阶段 | **部分采纳** | 按 §1.2 修正为"转向到 bearing"；不采纳 360° 具体算法（与代码不符） |
| 4 | overhead 4~5 s | **采纳** | 默认 4.5 s |
| 4 | `hold_on_timeout` 强制 true + watchdog T+2 s | **采纳** | skill_server 发出的 goal 一律 `hold_on_timeout=true`；客户端 watchdog = T+2 s 仅兜底 |
| 5 | `hw_manager` ↔ `basic_motion` 断联保护 | **采纳（修正机制）** | 新增 `basic_motion/heartbeat` + `hw_manager` watchdog + `mcu_sim` disarm 超时（§1.4） |
| 5 | 系留绳/水面物理急停/绝对深度硬限/总倒计时 | **采纳** | 写进 ConOps 与安全门；压力计绝对深度独立于 odom；mission hard timeout |
| 6 | prompt caching/静态 system prompt | **采纳** | 系统提示词完全静态；observation 放 user 末尾；llama-server 开缓存 |
| 6 | json_schema/GBNF 强制约束 | **采纳** | 主路径用它把 JSON 合法率锁到近 100%；仍保留解析兜底 |
| 6 | 640×480、单图、300~400 token | **采纳** | 与此前计划一致；默认 1 图 |
| 6 | 开发期用同款小模型/本地 4B | **采纳** | 仿真期用 Qwen 小模型 API 或本地 GGUF，避免 prompt 拟合旗舰模型 |
| 6 | Docker 替代刷机 | **部分采纳** | 改决策树：JP6.x→容器优先；JP7.2+→原生；JP5→评估 Humble 分支/再谈刷机（CUDA 兼容性限制，见 §3.2） |
| 7 | 放弃 `/perception/objects` 做对准 | **采纳** | align 改为修内参 + 瞬时双目 + 收敛/失锁；objects 只做粗接近/全局搜索 |
| 7 | Set-of-Mark 编号框 + JSON 映射 | **采纳** | 替代"画满文字"的 annotated 图；文字信息全部进 observation JSON |
| 7 | `/snapshot` 端点 + X-Frame-Timestamp | **采纳（P1）** | 新增轻量单帧接口；相机冻结 watchdog（>1 s 无新帧 → 中止视觉技能） |
| 8 | v1 砍「Agent 自生成宏」 | **部分采纳** | 不砍用户目标，只砍"自动持久化"：v1 运行时规划 + 静态人工宏库；v1.5 才做 agent 生成 draft + 审阅 + 回放；v2 用受限 BT 节点 |
| 8 | v2 不要自造图灵完备 DSL，用 BT 风格 | **采纳** | v2 的宏升级为 `Sequence/Fallback/RetryUntilSuccessful/Condition` 四类节点 |
| 9 | 重排里程碑 + 10 人日 MVP | **采纳（调整为 16~25 人日）** | P1 地基安全 → P2 最小 Agent → P3 GPU 视觉 spike（提前）→ P4 Orin 容器+水池；原 M4 提前 |
| 10 | Chaos/感知退化/热稳定/GPU 争抢/漂移死锁测试 | **采纳** | 全部加入上机准入清单（§13.2） |
| 11 | 五条最高优先级 | **采纳 4 条** | 顺序按我调整：安全链路 > align 几何 > 状态同步/timeout > 感知/部署工程化；第 3 条"砍宏/自校准"采纳为裁剪 |
| 12 | VLM/YOLO GPU 争抢 | **采纳** | 硬性规则：VLM 推理与视觉伺服技能**时间互斥**；DECIDE 阶段船应处于 hold |
| 12 | 水下颜色衰减/优先信 YOLO | **采纳** | prompt 硬规则：颜色/类别冲突时以 YOLO class_name 为准（前提：修 G1 类别表） |
| 12 | 入水即失联/ConOps | **采纳** | 系留绳 + 水面物理急停 + 延时启动倒计时 + mission hard timeout |
| 12 | START 重置破坏记忆/围栏 | **采纳** | START 幂等锁；若强制重发，同步清空 `/perception/objects`、`object_registry`、围栏基准 |
| 12 | EMI/瞬态掉压/相机掉线 | **采纳（部分为硬件）** | 相机帧时间戳 watchdog；电压/欠压监控；电源与电容设计列入硬件检查 |

---

## 3. 详细回应

### 3.1 架构：为什么保留 skill_server，而不是并入 task_runner

评审建议「长远看或 M1 顺手把 skill_server 原语收敛为 task_runner 的 `/task/execute`」。
**我不采纳 M1 合并**，理由：

1. `task_runner` 已经是 44 个 handler + 位置跟踪 + 竞赛脚本 + 指示灯的复合体；再塞进
   BasicMotion 原语、参数 schema、超时计算、observability，会变成 god-node，和仓库
   「单职责节点」的既有方向相反。
2. skill_server 需要与 Agent 状态机、安全门、宏执行强耦合；放 task_runner 会让"竞赛脚本执行器"
   和"Agent 技能执行器"互相污染。
3. 真正的问题是**两个运动生产者**，不是两个进程。用「运动所有权租约 + `_cmd_*` 同步 +
   full-axis 强制显式参数」解决，成本远低于合并。

**但接受评审的底层判断**：两个"高层编排器"必须**显式互斥**，不能让 skill_server 和
task_runner 同时发运动；后续若接口继续膨胀，再在 v2 评估合并。

**混合模式（v1 采纳）**：

```
mode=hybrid（默认，比赛用）：
  主流程 = 确定性任务脚本/FSM（阶段序列、超时、失败重试）
  VLM 只在 4 个决策门被唤醒：
    D1 状态转移判决（"现在该进入哪个阶段"）
    D2 目标选择（"画面里哪个是目标/哪个扇区"）
    D3 视觉失锁恢复（"找不到目标，往哪搜索"）
    D4 动作失败/异常判断（"超时/被卡住，下一步怎么办"）
mode=llm_driven（调试/研究用）：每步都问 LLM
```

理由：SAUVC 流程 80% 固定；让 4B 每步推理既慢又引入幻觉。混合模式把"下限"锁在传统控制栈之上，
同时保留 VLM 的语义灵活性。这也满足用户"自己规划"的需求——规划发生在决策门，而不是每帧。

### 3.2 部署：Docker 决策树（不采纳"一律 Docker"）

评审建议「不要刷机，用 Docker」。**方向对，但不能一概而论**，因为 Jetson 的 CUDA 用户态与
宿主 L4T 驱动强绑定：

| 宿主 JetPack | 宿主 Ubuntu / CUDA | 建议 |
|---|---|---|
| **JP 7.2+**（Orin） | 24.04 / CUDA 13.x | **原生 Jazzy** 与仓库对齐（推荐）；Docker 不必要 |
| **JP 6.x**（Orin） | 22.04 / CUDA 12.6 | **Docker 优先**：`ubuntu:24.04 + ros:jazzy` 容器，`--runtime nvidia --network host`；宿主任保留；容器内 CUDA 12 与宿主兼容性较好，但需验证 torch/llama.cpp |
| **JP 5.x**（Orin） | 20.04 / CUDA 11.4 | 容器里 Ubuntu 24.04 只能跑**非 GPU 部分**；YOLO/llama 的 CUDA 12 用户态不能跑在 11.4 驱动上。选项：维持 Humble/Foxy 分支（仓库已有痕迹）/ 刷 JP6+ 再容器化；不要贸然刷机 |
| 未知 | — | 先跑 §1.4 的现场确认命令，再决策 |

同时把评审的工程建议纳入：`llama-server` 开 prompt cache、system prompt 静态、observation 放
user 末尾、`json_schema/GBNF` 采样约束、默认 1 张 640~480 图。

### 3.3 自生成技能：不砍用户目标，改为三阶段

评审说 v1 直接砍掉自生成宏。**我保留用户目标，但把"自动持久化"推迟**：

- **v1（MVP）**：LLM 每步规划 + **静态宏库**（人工编写、参数化的任务序列，格式≈tasks.json 的
  schema 化版本）；LLM 可以选择/填参，不能创建新宏。
- **v1.5**：LLM 可生成 **MacroSpec draft** 写入 `youlong/memory/skills/_drafts/`，经过
  schema 校验 + sim 回放 + 人工审阅后才进入可用库；真机只读 approved 宏。
- **v2**：若线性宏不够，升级为受限 BT JSON（`Sequence/Fallback/RetryUntilSuccessful/Condition`），
  不自造图灵完备 DSL。

理由：v1 自动生成+审批的工程开销（macro.py、变量替换、嵌套校验、审阅工具）对核心比赛任务
没有即时增益；但用户明确要"自己规划/复用"，所以 v1 保留"运行时规划"，v1.5 再交付"可持久化"。

### 3.4 状态同步：具体修法

1. `task_runner` 新增 `_sync_cmd_from_pose()`：每次 `_execute_task` 前，用最新
   `PoseInfo`（`_robot_pose` + stamp 新鲜度 ≤0.5 s）覆盖 `_cmd_x/_cmd_y/_cmd_z/_cmd_yaw`；
   位姿不新鲜 → 拒绝执行并返回 `not_ready`。
2. `task_runner` 的 `/task/execute`（新增 action）在 goal 里带 `sync_pose: bool`（默认 true）。
3. skill_server：`run_task` 调用前确认自己无在飞技能；task_runner 执行期间 skill_server 拒绝
   新的原语技能（同一时刻只有一个运动生产者）。
4. 对 LLM 生成的任务：强制显式全参数（agent 层 schema 校验），禁止依赖 `_cmd_*` 兜底。
5. 仍然保留 `_cmd_*`（它是任务层内部跟踪，不是事实源）；但**事实源永远是 `PoseInfo`**。

### 3.5 Timeout：v1 最终方案

- 删除 v1 在线 p20 自校准；`speed_model.json` 只记录（供离线分析），不自动改 timeout。
- 参数：`v_xy=0.20 m/s`、`v_z=0.12 m/s`、`omega=12°/s`、`overhead=4.5 s`、`k=1.8`、
  `min=10 s`、`max=120 s`、`timeout_scale=1.0`（水池有流手调 1.2~1.3）。
- 修正 WTRAVEL/BTRAVEL：转向算到 **bearing**，不是 target yaw（§1.2）。
- skill_server 发出的所有运动 goal 强制 `hold_on_timeout=true`；客户端 watchdog `T+2 s` 兜底，
  服务端 hold 是权威，客户端只在服务端未按时返回时 cancel，避免双写。
- 超时后不盲重试：结果码进 observation，最多重试 1 次（×1.5，不超上限）。

### 3.6 安全：新增的最小闭环

```
basic_motion ──(10 Hz /basic_motion/heartbeat)──► hw_manager
                                                      │ armed 且 >0.5~1 s 无心跳
                                                      ▼
                                            停发 /zit6/cmd/agxhbt（或主动 disarm）
                                                      │ MCU 1 s 心跳超时
                                                      ▼
                                                 disarm + 推力 0
```
- SIL：`mcu_sim` 实现同样的 1 s 心跳超时（否则安全测试假阳性）。
- `agent_supervisor`：仍保留（处理 agent 卡死、skill 卡死、DDS 拥塞），但它是**第二道**，
  不是唯一防线；第一道是 `basic_motion` 心跳 → MCU disarm。
- 物理防线（真机 ConOps）：系留绳 + 浮球、水面物理急停（拔销断电/断脐带）、下水前延时启动、
  mission hard timeout（如 5 min 强制 estop + 上浮）。
- 绝对深度：pressure → 深度；超过 `max_abs_depth` 直接 estop，**不信任 odom**。
- START 幂等：单个 episode 只允许一次；强制重发时清空 objects/记忆/围栏基准。

### 3.7 感知工程化

- **Set-of-Mark**：给 VLM 的图上只画细框 + `[1]/[2]` 编号；类别/置信度/像素/世界坐标全在
  observation JSON 里按编号对应。避免缩放后文字糊成马赛克。
- `/snapshot/{front,down}.jpg`：单帧接口 + `X-Frame-Timestamp`，避免 MJPEG 长连接/缓冲的
  陈旧帧与同步问题（`vision` 现有 `_wait_for_stream_frame` 是"等下一帧"，但客户端行为各异）。
- 相机 watchdog：帧时间戳 >1 s 不更新 → 判相机掉线，中止视觉技能并上报。
- 颜色/类别冲突：prompt 规则"以 YOLO 的 `class_name` 为准"；同时修权威类别表。
- VLM 与视觉伺服**时间互斥**：DECIDE（VLM）时无视觉技能在飞；执行 `follow_line`/
  `align_to_class` 时不做 VLM 推理，避免 GPU 抢占导致 YOLO 掉帧。

---

## 4. 修订后的 v1 计划（我会按这个执行）

### Phase 1：地基与安全（3~5 人日，可在无 GPU 机器做）

1. 权威类别表（`vision` 发布 `model.names`；Agent 不硬编码）；
2. `basic_motion`：`default/max_timeout_s`、`hold_on_timeout`、Result `code/elapsed/final_pose`、
   Feedback `elapsed/eta/target_active`、`/basic_motion/heartbeat`、hold/estop/clear_estop 服务；
3. `task_runner`：`_sync_cmd_from_pose()` + `/task/execute`（带结果/取消）+ 运动所有权互斥；
4. `hw_manager`：`basic_motion/heartbeat` 看门狗；`mcu_sim` 补 1 s 心跳超时 disarm；
5. `align_to_class` 几何修复：内参单一源（1920×1080）+ 瞬时下视双目 + 收敛/失锁（先单测，
   GPU 时再闭环调参）；
6. 文档/契约/测试同步。

### Phase 2：最小 Agent 闭环（4~6 人日，可在无 GPU 机器做）

- `agent_node`（hybrid 模式）+ `skill_server` 6 个核心技能：`start`、`move_to_point`、
  `nudge_body`、`hold`、`align_to_class`、`run_task`；
- `backend`（OpenAI 兼容 + json_schema/GBNF + 静态 system prompt 缓存）；
- `agent_supervisor` + `decisions.jsonl` + `youlong/` 基础落盘；
- Pydantic/tagged-union 校验；MockSource 观测；
- 验收：无头 SIL 跑 `start → move_to_point → hold → finish`；非法动作 0；kill 测试收船。

### Phase 3：尽早 GPU 视觉闭环（4~6 人日，需 GPU 机器）

- 用预录视频/GPU SIL 验证：VLM 看图选目标、`align_to_class` 收敛、Set-of-Mark 观测；
- 建 50~200 条"图 + 正确动作"评测集；
- 若 GPU 机器短期没有：用 AGX/他人机器录 bag + 本机回放 shadow，避免空转；
- 这一步是**视觉现实校验**：如果 4B 在真实水下画面上不可用，尽早切 7B/云端/换方案。

### Phase 4：Orin 容器化 + 水池实测（5~8 人日）

- 按 §3.2 决策树确认/搭建运行环境；
- `llama-server` + Qwen3-VL-4B + prompt cache + json_schema；
- 影子模式 → 小动作（`hold`/`nudge_body`）→ 任务片段 → 全流程；
- 系留 + 物理急停 + 延时启动 + mission hard timeout；
- 记录 TTFT/TPS/温度/内存/相机掉线/欠压事件。

**MVP 合计 16~25 人日**；之后再排：
- v1.5 自生成宏（draft/审阅/回放）、在线速度模型（仅记录→离线拟合）、A* 执行器、HIL；
- v2 受限 BT 宏、多相机策略、TensorRT Edge-LLM 评估。

---

## 5. 最终 top-5 优先级（与评审对齐但调整顺序）

1. **P0 安全闭环**：`basic_motion` heartbeat → `hw_manager` → MCU disarm + SIL `mcu_sim` 超时 +
   物理系留/急停/绝对深度/总倒计时。
2. **P0 align 几何**：修内参单一源 + 瞬时下视双目 + 收敛/失锁；不用 `/perception/objects` 做细对准。
3. **P0 状态一致性**：`task_runner._cmd_*` 从 `PoseInfo` 同步 + 运动所有权互斥 + 强制显式全参数。
4. **P0 timeout 简化**：静态分段公式 + 手动 scale + `hold_on_timeout` 强制 + WTRAVEL bearing 修正。
5. **P1 感知/部署工程化**：Set-of-Mark、snapshot 端点、相机 watchdog、prompt cache + GBNF、
   Docker 决策树、开发期用同款小模型。

**不采纳清单**（明确记录，避免反复）：

- 不把 skill_server 并入 task_runner（保留分层，用同步+所有权解决）；
- 不采纳 WTRAVEL 360° 具体算法（与代码语义不符）；
- 不采纳"WMOVE 步进 3 m/s 下界"论据（settle margin 采纳）；
- 不采纳"`hw_manager` 看 setpoint 活跃度"机制（改为显式 heartbeat）；
- 不采纳"一律 Docker"（改为 JetPack 版本决策树）；
- 不砍"自生成可复用任务"的用户目标（只推迟自动持久化到 v1.5）。

---

## 6. 对评审本身的评价

- **最有价值的三条**：① `_cmd_*` 跨层状态不一致（虽机制说过宽，但方向对）；② align 不能用
  `/perception/objects`；③ 安全链路必须打通 `basic_motion → hw_manager → MCU`（原计划只做了 ROS
  层 supervisor，这是我漏掉的"底盘级"断层）。
- **工程经验好的四条**：`hold_on_timeout` 强制、watchdog 分层、Set-of-Mark、ConOps（系留/延时/
  总倒计时/入水失联）。
- **需要纠正的五条**：见 §1。
- **过度修正两条**：合并 skill_server 到 task_runner；一律 Docker。

评审后的计划更"能落地"，但**用户的核心诉求（VLM 看图像、自主选技能、自己生成可复用任务）
没有被砍**——只是把"生成并持久化技能"从 v1 挪到 v1.5，把"每步 LLM"改成"决策门 LLM"。
