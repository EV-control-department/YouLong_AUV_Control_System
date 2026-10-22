# 第二轮只读审查回应（2026-10-20）

> 审查对象：`workspace_auv` + `workspace_sim` 当前工作区（含未提交改动）。
> 本文不是"照单全收"：逐条核对代码后给出**接受 / 部分接受 / 修正表述**的判断，
> 以及实际落地位置与验证证据。第一轮 Gemini 评审的回应见
> [`review_response.md`](review_response.md)；接口冻结见
> [`mvp_interfaces.md`](mvp_interfaces.md) §8。

## 0. 总判断

审查报告的**事实基本准确**，尤其第 1、2、3、5、6、9 条是真实缺口，不是误解；第 4、7、8、10
条方向正确但严重性/机制需要修正。9 条 P1 中 **7 条接受、2 条部分接受（7/8）**，P2（10）
接受并升为 P1，"能力目录"建议接受；其中 3 条按"最小正确范围"落地而不是照抄建议：

| # | 审查意见 | 判断 | 落地 |
|---|---|---|---|
| 1 | 安全上限没有真正执行 | **接受**（配置/文档写了但 `skill_server` 从没加载） | `SafetyLimits` + 静态/动态双层校验（`skills.py`、`skill_server.py`） |
| 2 | `run_task` 绕过能力限制 | **接受** | 白名单 `TASK_DEFS` + 每任务参数范围 + task_runner `/task/execute` 二次拒绝 |
| 3 | 禁用不停止在飞动作 | **接受** | `/skill/disable`、`/agent/disable` 取消 + 等终态 + latched hold |
| 4 | 任务总超时不是硬限制、监督器看不见卡死 | **接受，修正机制表述** | agent 独立 watchdog 线程 + supervisor 消费 `/agent/status` deadline/phase |
| 5 | Agent 10 s 取消正常技能 | **接受** | 等待预算由 mission deadline 推导（`compute_skill_budget`），取消后等终态 |
| 6 | `run_task` 运动超时可能继续航行 | **接受** | `/task/execute` 执行期强制 `hold_on_timeout=True` + result code 回传 |
| 7 | START 生命周期缺失、影子模式能重置原点 | **部分接受** | 每进程仅一次、重复调用幂等返回；START 不要求 actuation（见 §7 反驳） |
| 8 | 两个运动编排器无统一所有权 | **部分接受** | 入口级互斥：skill_server 拒 task 忙、agent 拒绝与 task 并发、预设强制 task debug_mode |
| 9 | `approach_object` 选错最近物体/忽略停靠距离 | **接受** | 按当前 AUV 位姿选实例 + 保留 `target_distance_m` 的接近点 |
| 10 | 观测新鲜度被冻结 | **接受（从 P2 升为 P1）** | pose/MCU/物体按原始时间戳重算；物体按实例 last-seen 跟踪 |
| 附 | 只向模型公布当前可执行技能 | **接受** | `build_catalog(available_only=True)` 隐藏 `align_to_class` / `get_snapshot` |

验证：全套 **676 passed, 1 skipped**（5 套测试），`check_docs_contract.py --check` OK；
headless SIL E2E 重新跑通并额外验证了"超大目标被拒 + 重复 START 幂等"。

---

## 1. 安全上限没有真正执行（P1，接受）

**核实**：`config/safety_limits.yaml` 注释写"这些值由 skill_server 强制，LLM 无法绕过"，
但 `skill_server.py` 既没有 `safety_config` 参数，也没把任何上限传给 `SkillExecutor`；
`validate_skill_params` 只检查少数静态 min/max，`move_to_point` 的 x/y 无范围、`NaN`
能穿过所有比较（`NaN < min` 与 `NaN > max` 均为 false）。审查给出的 `x=1000, z=100`
复现成立。

**修复**（`skills.py` + `skill_server.py`）：

- `SafetyLimits.from_mapping()` 从 YAML 读取全部上限；`skill_server` 实际加载并传给 executor；
- 所有数值参数必须 `math.isfinite`；`run_task.params` 递归检查，拒绝 JSON 里的 NaN/Inf；
- 静态校验 `check_motion_limits()`：
  - 单步位移（按 `axes` 只算生效轴）≤ `max_step_m`；
  - odom z ∈ `[min_relative_z, max_depth_m]`；
  - `hypot(x,y)` ≤ `fence_radius_m`；
  - `max_abs_depth_m` 用 `origin_z + odom_z` 校验；
- 动态校验 `make_pose_monitor()`：BasicMotion goal 在飞时每 0.1 s 读位姿；越界、绝对深度超限、
  位姿丢失（> max(1 s, 2×`pose_max_age_s`)）→ 取消 goal → **等终态** → `/basic_motion/hold`，
  返回 `safety: <原因>`；
- 所有运动技能（含 run_task 预测目标、approach_object）都走同一套校验。

**修正表述（审查没提）**：`max_abs_depth_m=3.5` 不能直接作为 SIL 默认值——canyon 场景的
map z 就是绝对水深（原点 6.2 m），按 3.5 m 强制会把所有 SIL 运动拒掉。因此该字段改为
**opt-in**（默认 `0.0` 关闭，实机水池按需设 3.5），并在 `safety_limits.yaml` 注释说明
`origin_z + odom_z` 的假设。相对深度/围栏/单步是默认强制的。

**证据**：`test_hardening_round2.py` 的 finite/step/fence/depth/axes/abs-depth/live-monitor
用例；E2E 中 `move_to_point(x=1000)` 被 `rejected: target displacement ... > max_step_m`。

## 2. `run_task` 绕过能力限制（P1，接受）

**核实**：`run_task` 只把 name/params 原样转给 `/task/execute`，task_runner 的 `task_map`
包含 `bforce/wforce/bvelocity/wvelocity`（直接推力/速度）以及 `drop_beacon` 等不可逆动作。
审查"模型可以间接调用推力/速度"成立。

**修复**：

- `skills.py` 定义 `TASK_DEFS`：只允许**位置类**（`set*/wmove*/wtravel*/bmove*/btravel*`）、
  `navigate`、`stay`、`wait` 共 33 个任务；`start`、4 个力/速度任务、场景不可逆任务不在白名单；
- 每个任务的参数按"种类"映射到安全上限（fence-x / depth-z / yaw / step / duration / timeout），
  YAML 仍是唯一上限来源；
- `predict_task_target()` 先把任务换算成绝对 odom 目标，再跑与原生技能相同的静态校验；
- `task_runner` 的 `/task/execute` 对同一组危险任务再做一次拒绝（`AGENT_DENIED_TASKS`），
  即使绕过 `uv_agent` 直接调 action 也进不去；`/task/exec`（人工调试）不受影响；
- prompt 目录里 `run_task.name` 的 enum 只列白名单，模型不会"看到"被禁任务。

**保留意见**：v1 白名单是硬编码。扩展到可配置 YAML（每任务权限/范围）放到 v1.5；本 MVP
不引入"动态授权"以避免把安全策略变成另一份需要同步的运行时状态。

## 3. 禁用 Agent 不会停止在飞动作（P1，接受）

**核实**：`/agent/disable`、`/skill/disable` 只改 bool，既不取消 active goal，也不 hold；
`skill_server._active_handle` 声明了但从未赋值。审查的复现成立。

**修复**：

- `skill_server`：记录 `_active_handle`；`/skill/disable` → 置 `_actuation=False` → 置 cancel
  事件 → `cancel_goal_async()` → 等 busy 释放（≤3 s）→ 调 `/basic_motion/hold` → 用 hold
  结果作为 response.success；若 hold 服务不可用则明确返回失败；
- `agent`：`/agent/disable` → 置 `_abort`（mission 线程会在下一步/等待循环中退出）→
  调 `/skill/disable` → 再调 `/basic_motion/hold`；hold 失败才升级 `/basic_motion/estop`；
  等 mission 线程退出（≤3 s）后返回；
- `_call_skill` 的 abort/timeout/cancel 路径都先 `cancel_goal`、等 result future 终态，
  再 hold，然后才返回给 mission loop。

**修正**：`/skill/disable` 不应默认 estop。estop 是**锁存**动作，会把船留在"必须人工
clear_estop"的状态；正常禁用语义是"停止当前动作并保持"，hold 才是正确动作。只有 hold
不可用/失败时，agent 才升级到 estop。审查建议的"确认 hold 或 estop 已生效后返回"已按
这个分层实现。

## 4. 总超时不是硬限制、监督器无法识别任务线程卡死（P1，接受但修正机制）

**核实**：mission deadline 只在每轮循环开头检查，`decide()` 与技能等待期间不检查；超时
break 后只在 `failed` 分支补 hold。supervisor 只看 `/agent/heartbeat`，而心跳是 executor
里的 ROS timer —— mission 线程卡死时它照常发。审查的两个事实都成立。

**修正审查的措辞**：supervisor 的定位本来就是"进程/节点看门狗"（第一轮设计如此），
所以"节点活着但 mission 卡死"不是它原设计能力的 bug；但既然 mission 线程会阻塞在 HTTP
和 action 等待上，把它扩展成"deadline/阶段看门狗"是合理加固。

**修复（双保险）**：

- `agent` 新增独立 `agent-watchdog` daemon 线程（不依赖 mission 线程）：
  - mission 硬 deadline 到期 → trip；
  - active skill 超过客户端等待 deadline + 5 s → trip；
  - `thinking` / `acting` / `preparing` 阶段停滞超过阈值（thinking = 模型超时+15 s，
    acting = max_goal_timeout+20 s）→ trip；
  - trip：置 `_abort`、取消 active skill、`/basic_motion/hold`（失败再 estop）、`/task/stop`；
- mission loop 在**推理返回后、下发技能前**再查一次 deadline/abort——审查提的"总时限 1 秒、
  推理 10 秒仍下发移动"被两层堵住；
- agent 把 `mission.running/phase/phase_age_s/deadline_in_s/active_skill.deadline_in_s` 放进
  `/agent/status`（1 Hz，发布时重算，不冻结）；
- supervisor 新增 `/agent/status` 订阅和纯函数 `evaluate_agent_status()`：
  deadline 超期、技能超客户端 deadline、thinking/acting 阶段卡死 → FAILSAFE（与心跳互补）；
- 所有退出路径（超时/异常/禁用/看门狗）统一走 `_stop_motion_now()`，不再只覆盖 `failed`。

纯函数策略在 `test_hardening_round2.py` 覆盖；watchdog 线程本身在 E2E 中通过正常退出路径
验证不误触发。

## 5. Agent 默认 10 s 取消正常技能（P1，接受）

**核实**：`_call_skill` 在 `goal.timeout=0` 时 `limit = max(10, 0+10) = 10 s`，而
`move_to_point` 允许 60~120 s。审查的复现成立，这是 MVP 实现里的真实 bug。

**修复**：删除 10 s 硬编码，新增纯函数 `compute_skill_budget()`：

```
budget = override > timeout > remaining_mission > max_goal_timeout_s
budget = clamp(budget, 1, max_goal_timeout_s) ∩ remaining_mission
```

- `goal.timeout` 把 `budget` 传给 `/skill/execute`，skill_server 再钳到自己的上限；
- 客户端结果等待 = `budget + 15 s`，且不超过 `remaining_mission + 5 s`；
- cancel/timeout 后先等 result future 终态（≤5 s），再 hold，再返回；
- 因此正常长距离运动不会再被客户端误杀。

## 6. `run_task` 运动超时后可能继续航行（P1，接受）

**核实**：`_basic_goal()` 在原生技能里设置 `hold_on_timeout=True`，但 task_runner 构造
BasicMotion goal 的地方没有设置，默认 false——超时后 MCU 继续追最后目标。成立。

**修复**：task_runner 新增 `_task_hold_on_timeout`：

- 只在 `/task/execute`（Agent 委托入口）执行期间置 True，`_send_action_goal` 据此设置
  `goal.hold_on_timeout=True`；
- 旧的 `/task/exec`/任务列表保持 false（不改变人工调试/竞赛脚本的既有语义，这是刻意的
  兼容边界）；
- 记录最近一条 BasicMotion 的 `code/message/final_pose`，写进 `/task/execute` 的
  `data_json`（`{"task":..., "code":1, "final_pose":[...]}`），Agent 不用解析 message。

## 7. START 缺少生命周期约束（部分接受）

**核实**：`start` 被标为非运动技能，确实跳过 actuation 检查；重复调用会重写 odom 原点
（`basic_motion.start()` 文档已写明），这是真实风险。

**修复**：

- `skill_server` 每个进程只允许一次真正 START：第二次调用返回 **success + message
  "origin already initialized (idempotent)"**，不再发 BasicMotion START；
- START 前必须有新鲜位姿（否则原点取到无效 pose）；
- 记录 `_origin_set_at`，`_pose_provider()` 拒绝 START 之前收到的 PoseInfo（那些还是
  map 坐标）；所有运动技能在 START 后短暂等待 post-origin 位姿（≤1.5 s）再下发。

**反驳（部分接受）**："影子模式也能重置坐标原点"——首次 START 在影子模式下是无害且必要
的：它不产生推力，只是建立 odom 参考系；被禁用的只是**运动**技能。真正危险的是**重复**
START，已用"每进程一次 + 幂等返回"堵住。另外仍保留 `basic_motion` 对人工/调试的重复
START 语义（这是既有文档行为），Agent 层的生命周期约束才是本次要加的。

## 8. 两个运动编排器无统一所有权（部分接受）

**核实**：skill_server 的 busy 锁只管自己，`/task/status` 收到了但不处理；task_runner 默认
自动启动任务列表；真机同时开启会互相抢占。事实成立。

**修复（入口级互斥，而非分布式租约）**：

- `skill_server._task_cb` 记录 task_runner 的 RUNNING/PAUSED；此时运动技能与 `start`
  返回 `not_ready: task_runner busy (...); call /task/stop first`；
- `agent._start_cb` 在 task_runner 忙时拒绝启动 mission；
- 两个预设：`enable_llm_agent:=true` 时 task_runner 的 `debug_mode` 被强制为 true
  （`OrSubstitution`，sim）/直接传 true（real），因此**不会自动跑任务列表**；
- task_runner 的 `/task/execute` 本来就有 running/action/exec 三重互斥。

**保留意见**：没有引入"控制权租约/仲裁器"。理由是 MVP 的控制入口只有
`basic_motion`（单写者）+ 两个编排器，而 ROS 图里任何节点本来都能直接调 `basic_motion`；
一个租约只能约束"愿意遵守租约的人"，不能替代部署层"只让 skill_server 接触 basic_motion"
的纪律。这个残余风险已写进 `mvp_status.md` §4（多操作员/外部客户端场景需要在
basic_motion 入口加 token/租约，属于 v1.5 的接口级工作）。

## 9. `approach_object` 选错最近物体/忽略停靠距离（P1，接受）

**核实**：旧代码 `d = hypot(obj.x - 0, obj.y - 0)` 用 odom 原点距离；target 直接取物体中心；
`target_distance_m` 只做参数校验、从未参与计算。审查复现（AUV 在 x=10，物体 x=1 与 x=9
会选 x=1）成立。

**修复**：

- 距离按当前 AUV 位姿计算，选最近实例；
- 目标 = 物体 + 单位方向 × `target_distance_m`（保留间距，不撞上去）；
- 已小于 `target_distance_m + 0.05` 时返回成功 no-op（`moved=False`）；
- 过滤超过 `objects_max_age_s` 的物体；目标再过一遍安全校验；
- 结果 `data_json` 带 `distance_m/standoff_m/target`。

## 10. 观测新鲜度被冻结（P2，接受并升级为 P1）

**核实**：`_build_pose` 优先用回调里算好的 `stamp_age_s`；物体会用**广播 header stamp** 的
年龄（每次重发都"变新"）。停止更新 10 s 后仍显示 0.01 s，成立。

**修复**：

- `_age_from()` 改为**时间戳优先**：有 `recv_epoch`/`last_seen_epoch`/`stamp` 就每次用
  `now - stamp` 重算；显式 age 只作为无时间戳旧数据的 fallback；
- agent 回调记录 `recv_epoch/recv_monotonic`；pose/MCU 每次构建观测时重算；
- 物体按 `(class_id, instance)` 跟踪：只有 `num_observations` 增加或世界坐标变化 >5 cm
  才更新 `last_seen_epoch`，否则年龄继续增长、按 `objects_max_age_s` 丢弃；
- skill_server 的 objects provider 同样按 last_seen 重算，approach 不会用"广播新鲜"的过期目标；
- `/agent/status` 也每次发布重算 phase/deadline，不冻结。

**修正/残余**：`ObjectPosition.msg` 没有 per-object 时间戳，严格做法是给消息加
`last_observed_stamp` 并由 `position.py` 填。本次为避免动感知接口，先用"跟踪状态变化"
近似；这在"物体被持续检测但位置几乎不变"时会把年龄算旧（保守方向），不会把旧目标算新。
已在 `mvp_status.md` §4 登记为需要感知侧配合的接口改进。

## 11. 只公布当前可执行技能（接受）

`build_catalog(available_only=True)`：`align_to_class`（task_runner 没有 `align_class`）与
`get_snapshot`（skill_server 的 camera provider 恒为 None）从 prompt/catalog 中隐藏，
`available=False + unavailable_reason` 保留在完整目录里供 docs/测试；`run_task` 的 enum
只列白名单任务。E2E 日志 `catalog=9/11` 可验证。

## 12. 审查未提、本轮自检发现的问题（含后续 GPU 实测）

1. **START 后首帧位姿竞态**：新安全校验暴露了它——START 刚成功时 PoseInfo 还是 map 坐标，
   `move_to_point(1,0,0)` 被算成 12.2 m 位移而被拒（这正是新校验在起作用）。修复：
   skill_server 记录 `_origin_set_at`、忽略 START 前收到的帧、运动前最多等 1.5 s
   post-origin 位姿；E2E 恢复 `move_to_point` 成功（final_pose≈0.95 m）。
2. **episode 里程统计把 START 的坐标跳变算成行驶距离**：`summary.metrics.distance_travelled_m`
   从 10.9/11.9 m 修正为 0.926 m（digest 带 `origin`，origin 变化时不累计距离）。
3. **E2E 脚本 `set -u` 被 ROS `setup.bash` 的可选变量打断**：改为 `set -eo pipefail`，
   `scripts/agent_e2e/run_mock_headless.sh` 现在可重复执行。
4. **GPU 有头模式下 START 早于首帧位姿**（2026-10-20 实测）：`basic_motion` 在收到
   `/zit6/state/pos` 前会发布零位姿，agent 用它 START 会把原点钉在 (0,0,0)，之后 odom==map。
   修复：首帧有效位姿前不发布 PoseInfo；action START 在无位姿时返回 `NOT_READY`
   （`uv_control/basic_motion.py`）。GPU/SAUVC 复跑正常。
5. **`image_source:=ros` 把 agent 节点交给 `RosImageSource`**：其 `snapshot()` 里的
   `rclpy.spin_once(node)` 会把已在 MultiThreadedExecutor 的节点又加进全局 executor，
   `/agent/heartbeat` 停顿 >1.5 s，supervisor 误触发 FAILSAFE+estop。修复：相机源自持
   node（`agent_node._make_camera`）。
6. **SAUVC finals 场景无法加载**：include `xunyun_fixed.scn` 漏传 `robot_orientation`，
   Stonefish 报 `Argument 'robot_orientation' does not exist!`；补上该 arg 后场景正常
   加载（`/auv/odometry` 30 Hz、相机话题齐全），agent mock 已跑通导航门
   （episode `youlong/episodes/2026-10-20T20-41-46_mission/`）。

## 13. 验证

```bash
source /opt/ros/jazzy/setup.bash
source workspace_auv/install/setup.bash
source workspace_sim/install/setup.bash
python3 -m pytest workspace_sim/src/uv_sim/test/ \
  workspace_auv/src/uv_agent/test workspace_auv/src/uv_control/test \
  workspace_auv/src/uv_task/test workspace_auv/src/uv_mapping/test -q
# ⇒ 676 passed, 1 skipped
python3 scripts/check_docs_contract.py --check
# ⇒ OK（93 参数 / 19 入口 / 100 话题端点 / 13 包）
```

E2E（headless SIL，`backend:=mock`）：

- 常规任务：`start → move_to_point(1,0,0,0) → hold → final`，`task_success=true`，
  `distance_travelled_m=0.926`，`invalid_json_rate=0`；
- 安全任务（mock 脚本）：`start` 成功 → 第二次 `start` 返回幂等成功 → `move_to_point(1000,0,0)`
  被 `rejected: target displacement ... > max_step_m 5.00` 拒绝 → `hold` 成功 → final；
- 全链路日志/episode 在 `youlong/episodes/`（gitignored），运行脚本见 `scripts/agent_e2e/`。

## 14. 结论与剩余风险

- 审查的 10 条全部处理；其中 3 条按"分层/最小正确范围"落地（START 不 gate actuation、
  disable 用 hold 而非 estop、所有权用入口互斥而非分布式租约），理由已写在对应小节。
- 剩余风险（不阻塞本机闭环，但到真机前必须面对）：
  1. 真实在线模型 API key 仍缺；视觉/GPU 链路未验证（原目标里的"不得不中断"点）；
  2. 外部节点仍可绕过 skill_server 直接调 basic_motion/task_runner —— 需要部署纪律或
     v1.5 的入口 token/租约；
  3. `ObjectPosition` 缺 per-object 时间戳，当前 last-seen 是近似；
  4. `max_abs_depth_m` 依赖"map z = 水深"的假设，SIL 默认关闭、实机需确认；
  5. `align_to_class` / `get_snapshot` 仍未实现，只是从模型视野隐藏。
