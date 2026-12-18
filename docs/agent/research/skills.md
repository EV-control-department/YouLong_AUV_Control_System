# 技能层事实调研：BasicMotion / task_runner / 导航 / 安全

> **用途**：给「AUV 相机-视觉 LLM Agent」计划书提供「技能层」事实依据。
> **调研方式**：只读源码与仓库文档（grep/read），未 build、未启动 ros2/仿真/动作服务器；
> 因此所有「行为」结论都是**静态代码事实**，标注为「文档说法」的以仓库文档原文为准，
> 无法从源码断定的写「未验证」。
> **证据锚点**：`相对仓库根路径:symbol`（类/函数/常量名，不用行号；文档用 `path:§小节`）。
> **调研对象**：仓库 `/home/origin/YouLong_AUV_Control_System`（ROS 2 Jazzy，SIL 阶段）。
> **锚点缩写约定**（正文为可读性使用短名，完整路径见 §11 索引）：
> `basic_motion.py`=`workspace_auv/src/uv_control/uv_control/basic_motion.py`；
> `task_runner.py`=`workspace_auv/src/uv_task/uv_task/task_runner.py`；
> `navigator.py`=`workspace_auv/src/uv_nav/uv_nav/navigator.py`；
> `hw_manager.py`=`workspace_auv/src/uv_hm/uv_hm/hw_manager.py`；
> `SafetyMonitor.*`/`MicroRosSubscriber.cpp`/`ControlTask.cpp`=`third_party/AUV_zit6_cmake/UserApp/...`。

## 0. 一页结论（直接给计划书用）

1. **唯一运动入口是 `basic_motion` 的 Action Server `/basic_motion`**（`uv_msgs/action/BasicMotion`，11 种
   `cmd_type`）。`/zit6/cmd/setpoint` 只有 `basic_motion` 一个写者（GUI 遥控面板是已知例外），
   任何新节点（含 Agent）**不应**直接写 setpoint。
2. **`task_runner` 的 `task_map` 是任务名唯一权威清单，共 44 个任务**（`task_runner.py:TaskRunnerNode.task_map`）。
   所有 handler 都是**同步阻塞**的（内部用 ActionClient 轮询结果）；通过 `/task/exec`、`/task/run`
   调用时服务本身**立即返回**、任务在 daemon 线程里跑 → Agent 只能靠 `/task/status`（**代码实际 2 Hz**，
   文档写 1 Hz）观察进度，且**没有逐任务失败信息**。
3. **`/task/exec` 只在 `debug_mode:=true` 可用**；Agent 部署时 `task_runner` 必须用
   `enable_task:=true debug_mode:=true` 启动，否则非 debug 模式会在启动时**自动执行 tasks.json**
   的整条竞赛任务列表（已知「意外运动」来源）。
4. **`/nav/navigate_to` 只规划、不执行**：`navigator.navigate_to` 做 A* 后只发布 `/nav/path`，
   仓库里没有任何节点消费 `/nav/path`。`task_runner` 的 `navigate` 任务**不走导航器**，
   只是超时 120 s 的 SET 绝对定位。要「让船自己绕障碍去某点」目前**没有可用实现**。
5. **Agent 进程不在安全回路里**：Agent 崩溃/卡死时，`task_runner` 的任务列表和 `basic_motion`
   正在执行的 goal 都会**继续跑完**。唯一的自动失效保护在 MCU 固件：`hw_manager` 的心跳
   （`/zit6/cmd/agxhbt`，默认 8 Hz）中断 > **1000 ms** → MCU 自动 disarm、推力清零（漂航/上浮）；
   只要 `hw_manager` 还活着，MCU 就一直 armed 并执行最后一条 setpoint。**SIL 没有这个保护**
   （`mcu_sim` 永远 armed，心跳超时未实现），所以 Agent 必须自带看门狗（见 §5.6）。
6. **必须新增的接口**（详见 §8）：`basic_motion` 的 hold/estop 服务（保持单写者）、Agent 心跳 +
   独立安全监督器、任务执行结果反馈（逐任务成功/失败）、`align_to_class`/`approach_object` 任务、
   导航执行器（或明确废弃 `/nav/navigate_to` 的「执行」含义）、Observation 聚合器。
7. **Observation 的可用源**：`/basic_motion/pose_info`（odom 位姿，30 Hz 设计、完整栈实测 15.6 Hz）、
   `/zit6/state/{pos,vel,status,thr}`、`/task/status`、`/perception/{detection/*,line/*,aruco/ids,objects}`
   与图像（仿真 `/auv/*_cam/*`；实机**不发布 ROS 图像**，走 `vision` 本地 MJPEG `:8090` 的
   `/front`、`/down` 等路径）。
   关键坑：`PoseInfo` 无 frame_id / 无 origin 有效标志；odom z 是**相对 START 的**；`/perception/objects`
   是**永不清理的累积记忆**；`/task/status` 没有 DONE/ERROR。

---

## 1. 技能层全景与调用关系

```
LLM Agent
 ├─(建议) 新包 uv_agent：统一 skill action + 安全监督器 + observation 聚合
 ├── 直接 ActionClient → /basic_motion  (uv_msgs/action/BasicMotion, 11 cmd_type)
 │        └→ /zit6/cmd/setpoint → MCU/ mcu_sim → 6 推进器
 ├── 服务 /task/exec（仅 debug_mode）→ task_runner → 同上（单条任务）
 ├── 服务 /task/run（启动 JSON 任务列表）→ task_runner → 同上
 ├── 服务 /task/stop（Trigger，取消当前任务）→ task_runner
 ├── 服务 /nav/navigate_to（RunTask）→ navigator → 只发 /nav/path（无执行、无消费者）
 └── 只读订阅：/basic_motion/pose_info、/zit6/state/*、/task/status、/perception/*
```

- **运动写者纪律**：`/zit6/cmd/setpoint` 的写者 = `basic_motion`（`basic_motion.py:BasicMotionNode.pub_setpoint`）；
  `/zit6/cmd/{light,servo,pushrod}` 的写者 = `task_runner`（`task_runner.py:TaskRunnerNode.pub_light` 等）。
  Agent 若要控制这些执行器，只能经 task_runner 的任务或后续新增的服务，**不要自己建 publisher**。
- **分层**：Agent 不替换控制栈，只做「看图像 + 选技能 + 传参数 + 判结果」。确定性长流程可交给
  task_runner 的 JSON 任务列表；视觉闭环决策（选哪个类/何时对准）留在 Agent。

---

## 2. BasicMotion：11 种命令的精确语义

### 2.1 Action 契约（先看约束，再看每条命令）

来源：`workspace_auv/src/uv_msgs/action/BasicMotion.action`、`basic_motion.py:BasicMotionNode._execute_command`。

**Goal 字段**

| 字段 | 语义 | 代码事实 |
|---|---|---|
| `cmd_type` | 1–11，见 §2.2 | 常量从 action 文件自动反查（`basic_motion.py:cmd_type_names`） |
| `axes` | `"x"/"y"/"z"/"rz"` 任意组合，空=`xyzrz`；只对 SET/WMOVE/WTRAVEL/WVELOCITY/BVELOCITY/WFORCE/BFORCE 生效 | `basic_motion.py:fuse_target_axes` |
| `target` | 长度**必须 ≥ 4**（START 豁免；**STAY/速度/推力也要传 4 个**） | 校验在 START 分支之后（`_execute_command`） |
| `timeout` | 秒；≤0 ⇒ 60 s。位置类=到位等待上限；速度/推力类是 `duration` 的回退值 | `_execute_command`、`effective_duration` |
| `duration` | 秒；仅速度/推力类使用：`duration>0 → duration`，否则 `timeout>0 → timeout`，否则 `DEFAULT_DURATION=10 s`。其它命令传非 0 会告警并忽略 | `effective_duration` |

**Goal 受理语义（重要）**：`goal_callback` **永远 ACCEPT**（`basic_motion.py:_action_goal_cb`），
参数错误/未 START/未知 cmd 都是在 `execute_callback` 里 `abort` 并回 `success=false`。
所以客户端**不能**只看「goal 被接受」，必须看 `result.success`。

**Result / message 取值**（`basic_motion.py:_execute_command`）

| 场景 | success | message | goal 状态 | 收尾 |
|---|---|---|---|---|
| 位置类到位 | true | `""` | succeed | 停在目标 |
| 速度/推力跑满 duration | true | `"duration elapsed"` | succeed | **先发「目标=当前位姿」的位置 hold** |
| START | true | `"odom origin set"` | succeed | — |
| STAY | true | `""` | succeed | 已发 hold |
| 位置类超时 | false | `"motion timeout"` | abort | **不 hold**（MCU 继续走向原目标）|
| 被 cancel | false | `"cancelled"` | canceled | 先 hold |
| 被新 goal 抢占 | false | `"superseded"` | abort | 先 hold |
| 未 START | false | `"odom origin not set, call start() first"` | abort | — |
| target < 4 | false | `"target needs 4 values [x, y, z, yaw], got N"` | abort | — |
| 未知 cmd_type | false | `"unknown cmd_type: N"` | abort | — |

### 2.2 11 种命令总表

坐标/单位：NED；`x=north, y=east, z=down`；yaw **度**，顺时针为正；速度 m/s；角速度**度/秒**。
位置类 target 为 **odom 系**（以 `START` 时位姿为原点的世界系）。"阻塞"指 server 的 execute 阻塞到结束
（客户端表现为 `get_result` 才返回）。

| cmd | 值 | target | 坐标系/单位 | 成功判据 | axes | 收尾/中断 | 适合直接给 LLM？ |
|---|---|---|---|---|---|---|---|
| **START** | 6 | 忽略（**可空**） | — | 立即成功，记录当前 map 位姿为 odom 原点 | 忽略 | — | ⚠️ 仅任务开头发一次（重发会移动原点，见 §2.3） |
| **SET** | 3 | `[x,y,z,yaw]` | odom **绝对**，m/deg | 到位：x/y/z ≤0.1 m、yaw ≤5° | ✅ 融合 | 超时**不 hold**；cancel/抢占 hold | ✅ 首选定位工具；**必须全轴**或显式给目标 |
| **WMOVE** | 1 | `[x,y,z,yaw]` | odom **绝对**（⚠️ 不是偏移） | 步进到目标后同 SET | ✅ 融合 | 同上 | ⚠️ 与 SET 同义（绝对）；与 BMOVE 易混 |
| **BMOVE** | 2 | `[dx,dy,dz,dyaw]` | **机体系偏移**，m/deg | 转世界后步进到目标 | ❌ 全轴生效 | 同上 | ✅ 最自然的「相对移动」；dyaw 是相对转角 |
| **WTRAVEL** | 4 | `[x,y,z,(yaw 忽略)]` | odom **绝对**（⚠️ 不是偏移） | 先转向 atan2(Δy,Δx)，再沿 body-x 直线过去；终态 yaw=运动方向 | ✅ 融合（yaw 会被方向覆盖） | 同上 | ⚠️ 绝对目标且会改 yaw；「直线段」语义 |
| **BTRAVEL** | 5 | `[dx,dy,dz,(yaw 忽略)]` | **机体系偏移** | body→world 后同上；终态 yaw=运动方向 | ❌ | 同上 | ✅ 相对直线段 |
| **WVELOCITY** | 7 | `[vx,vy,vz,vyaw_rate]` | 世界系速度，m/s、deg/s | 保持 duration 秒 → hold | ✅ 融合（上一条速度目标） | 到时/cancel/抢占都 hold | ⚠️ 只在需要「盲走一段」时用；duration 必填 |
| **BVELOCITY** | 8 | 同上 | 机体系速度（vx=艇头方向） | 同上 | ✅ | 同上 | ⚠️ 同上 |
| **WFORCE** | 9 | `[Fx,Fy,Fz,Mz]` | 世界系 4-DOF 推力（量纲=调好增益下的单位） | 保持 duration 秒 → hold | ✅（上一条力目标） | 同上 | ❌ 不建议给 LLM（绕过位置/速度环，危险） |
| **BFORCE** | 10 | 同上 | 机体系推力 | 同上 | ✅ | 同上 | ❌ 同上 |
| **STAY** | 11 | 忽略（但**仍要 4 个**） | — | **立即返回**，把目标设为当前位姿（latch） | 忽略 | — | ✅ 「原地保持」；紧急停船的最软一级 |

### 2.3 START 与 odom 原点（最大的语义坑）

代码：`basic_motion.py:BasicMotionNode.start`、`_map_to_odom`/`_odom_to_map`（`Coordinate.to_local_frame`）。

- **原点取当前 map 位姿的完整 4-DOF**：`x/y/z/rz`（roll/pitch 丢弃）。之后位置命令都是相对原点：
  `odom 0° = START 时的艇头方向`，**z 也是相对深度**：`SET(x,y,3,0)` = 比 START 位置再深 3 m，
  不是绝对深度 3 m。
- **重复 START 不是无操作**：每次都重写原点（日志 `odom origin already set, updating to current map pose`）。
  下潜到 3 m 后重发 START，之后的 `setz:3` 会到 6 m 绝对深度。
- **未收到 `/zit6/state/pos` 就发 START 会静默失败**：`_map_pose` 是 `Coordinate()` 默认 `(0,0,0,0)`，
  `start()` 没有「是否收到过位姿」的检查 → odom 原点被设成 map 原点。代码事实（`_pos_cb` 才更新
  `_map_pose`），未实测后果。
- **重发 START 后 `_target`（上一位置目标）不会清零**（`start()` 只清 `self.pose`），所以之后用
  `axes` 做部分轴更新会拿**旧原点的目标**当基准 → 坐标错。**Agent 应在 START 后只用全轴绝对命令**。
- **实机额外坑（固件代码推导，未实测）**：MCU 在 arm 时用当前位姿设 home offset，并把
  `/zit6/state/pos` 变为「相对 arm 点、并按 arm 时 yaw 旋转」（`ControlTask.cpp:ControlTask::updateNavigation`
  + `SafetyMonitor::executeArm`）。因此 **disarm 后重新 arm 会重置 map 系**，`basic_motion` 的 map→odom
  原点随之失效（位姿会跳）。Agent 必须监视 `is_armed` 的 0→1 跳变并重新 START/重标定。

### 2.4 `axes` 目标融合规则（真实语义 + 极性）

代码：`basic_motion.py:fuse_target_axes`；派发处按命令各自取「上一目标」。

- 规则：`axes` 里列出的轴取 `target` 新值，**其余轴沿用「上一目标」**（不是当前位姿）。
  - SET / WMOVE / WTRAVEL 的上一目标 = `self._target`（上一次位置 setpoint；初始 `(0,0,0,0)`；
    **START 不清它**；STAY 会把 `_target` 设为当前位姿；B* 命令也会经最终 set_world 更新它）。
  - WVELOCITY/BVELOCITY 的上一目标 = `self._velocity_target`（**与位置目标不是同一份状态**）。
  - WFORCE/BFORCE 的上一目标 = `self._force_target`。
- **BMOVE/BTRAVEL/START/STAY 完全不参与 `axes`**（BMOVE/BTRAVEL 总是用全 4 个值）。
- **极性与 `ZitSetpoint.type_mask` 相反**：这里 1=生效，`type_mask` 1=忽略。
- `"rz"` 含字母 `z`，实现用 `'z' in axes.replace('rz','')` 区分；typo 的轴名会被静默忽略。
- **单轴任务会保留上一目标的其它轴**：例如 `wmovez`（`[0,0,z,0]`+axes `"z"`）实际是「去上一目标的
  x/y、深度改为 z」；如果上一条命令的目标在 5 m 外，它会把船带回 5 m 外再换深度（代码事实）。
  因此 task_runner 里这些单轴任务**依赖 `_target` 的历史**，不是纯粹的「只改一个轴」。

### 2.5 到位判据与步进参数

代码：`basic_motion.py:TOL_*`、`STEP_X/STEP_Y/STEP_PERIOD/LATERAL_LAMBDA`、`_wait_reached`、
`_wait_step_convergence`、`_step_move_world`、`_travel_world`。

| 项 | 值 |
|---|---|
| 到位容差 | x/y/z = **0.1 m**，yaw = **5°**（`TOL_X/TOL_Y/TOL_Z/TOL_RZ`） |
| 步进椭圆半轴 | `STEP_X=0.6 m`、`STEP_Y=0.4 m` |
| 步进周期/收敛阈值 | `STEP_PERIOD=0.2 s`；收敛条件：预估剩余时间 ≤ 0.4 s **或** 前向误差 < 步长×0.3 |
| 横向误差衰减 | `LATERAL_LAMBDA=2.0`（误差越大步长越小） |
| 位置类默认超时 | 60 s（`timeout≤0`） |
| WTRAVEL 两阶段 | 距离 >0.01 m：先原地转向 `atan2(Δy,Δx)`，再沿 body-x 走；终态 yaw=该方向角（**传入 yaw 被忽略**）。距离 ≤0.01 m：不转，直接按传入 yaw 定位 |
| BMOVE 的 dyaw | 相对当前 **目标 yaw**（`t.rz + drz`），z 也是相对目标 z；x/y 用当前目标 yaw 做 2D 旋转（4-DOF，不含 pitch/roll） |

### 2.6 抢占 / 取消 / 并发（"抢占不是排队"）

代码：`basic_motion.py:_action_goal_cb`、`_exec_lock`、`_goal_generation`、`_is_interrupted`、`_hold_current_position`。

- **并发 goal 会真的并行进入 execute**（ActionServer 由 `executor.create_task` 驱动），因此用 `_exec_lock`
  串行化 + 单调递增代号做抢占：**新 goal 立即 ACCEPT**，旧命令在下一次轮询（`_wait_reached` 100 ms /
  `_wait_duration` 50 ms）看到代号变化 → 返回 false → **先发「目标=当前位姿」的 hold** → 旧 goal 以
  `"superseded"` 结束；新 goal 再拿锁执行自己的目标。等待锁期间又被更新的 goal 超越 → 直接 abort
  `"superseded"`（一次都没执行、不需要 hold）。
- 显式取消（`goal_handle.cancel_goal_async`）→ `"cancelled"`，同样先 hold。
- **超时不是打断**：位置类超时 `abort`，**不 hold**，MCU 继续执行最后一条位置 setpoint 走向原目标。
  所以「超时=船停下」是错的；要让船停必须 cancel（或发 STAY/新目标）。

### 2.7 Feedback

代码：`basic_motion.py:_action_feedback_cb`（0.5 Hz 定时器，仅在命令执行中有值）。

| 字段 | 语义 | 坑 |
|---|---|---|
| `distance_remaining` | 到当前目标的三维欧氏距离（**不含 yaw**） | 速度/推力命令恒 0 |
| `velocity_current` | 机体实测 `[vx,vy,vz,vyaw_rate]`，m/s 与**度/秒**（源 `/zit6/state/vel`，角速度 rad/s 已换算） | 无数据时为空数组 |
| `velocity_target` | 机体目标速度；非速度命令恒 0（不是沿用） | — |
| `control_level` | MCU 控制层级 0=NONE/1=POS/2=VEL/3=FORCE | **分不出世界系/机体系**（WVEL 与 BVEL 都报 2） |

### 2.8 节点退出与推力归零

代码：`basic_motion.py:main` → `request_shutdown` + `emergency_stop`。

- 自装 SIGINT/SIGTERM：先撤 rclpy 默认 handler（否则 context 先死，收尾 publish 抛异常），第一次信号抛
  `KeyboardInterrupt`，第二次信号恢复默认处理硬退。
- 退出顺序：`request_shutdown()`（代号+1、等 `_exec_lock` ≤3 s，让当前命令 hold 让位）→
  `emergency_stop()`（`control_key=0x12` 机体系推力全 0，连发 3 次、间隔 20 ms）→ executor shutdown。
- **语义**：推力 0 = **漂航**（无主动控制、正浮力会上浮），不是「原地不动」；想原地保持应发 STAY/位置 hold。

### 2.9 给 LLM 的工具化建议（本层）

| 建议暴露 | 不建议暴露 |
|---|---|
| `go_to(x,y,z,yaw)` → SET（全轴绝对，来自 PoseInfo 当前位姿或规划目标） | WFORCE/BFORCE（绕过闭环） |
| `move_body(dx,dy,dz,dyaw)` → BMOVE | 裸 `axes` 参数（Agent 用全轴即可） |
| `travel_to(x,y,z)` / `travel_body(dx,dy,dz)` → WTRAVEL/BTRAVEL（明确会改 yaw） | 细粒度「只改 x」工具（`_target` 历史语义易错） |
| `hold()` → STAY | START（只由技能执行器在任务开头调用一次） |
| `stop_now()` → cancel 当前 goal + STAY（组合） | 速度/推力（除非要「盲走几秒」） |

---

## 3. task_runner：全部任务（`task_map`，权威 44 个）

### 3.1 执行模型

代码：`task_runner.py:TaskRunnerNode`、`_send_action_goal`、`run_task_list`、`_execute_task`、`main`。

- 每个 handler 都通过 `_send_action_goal` **同步阻塞**等 Action 结果；future 轮询循环（`time.sleep(0.01)`），
  主线程跑 `rclpy.spin`（SingleThreadedExecutor），任务跑在 **daemon 线程**。
- `run_task_list`：**按顺序跑**；单条失败/异常只 `warn/error`，**不中止列表**，`current_index += 1`
  继续下一条（有意设计）；因此一个 typo 的后果是「静默跳步 + 后续命令基于过时的 `_cmd_*` 估计」。
- `_execute_task` 开头 `set_indicator(OCCUPIED)`（灯交还任务处理器；目前唯一接入点）。
- **位置跟踪 `_cmd_x/_cmd_y/_cmd_z/_cmd_yaw`**：按「命令成功时累加」维护，不订阅状态；只用于
  单轴 SET 的其它轴填充和 B* 的起点。**速度/推力/STAY 不更新它**；失败/超时也不更新。
  命令失败/超时后实际位置 ≠ `_cmd_*`，后续相对任务会漂。
- 启动时等 Action server **5 s**（`main` 里 `wait_for_server(timeout_sec=5.0)`；文档 `node_dependency.md`
  写 15 s，属文档滞后）；每个 goal 再等 2 s。
- 退出：自装信号处理；`request_shutdown` 取消当前 goal、关灯，**不发 setpoint**（尊重单写者纪律）。

### 3.2 运动族任务（31 个：start + SET/BMOVE/WMOVE/WTRAVEL/BTRAVEL 轴变体）

所有 handler 的通用行为：成功时更新对应 `_cmd_*` 分量；阻塞到到位/超时；超时用 server 默认 60 s
（`wtravelxy` 例外 120 s）。参数名**以代码为准**（`debug_guide.md` 的 WMOVE/WTRAVEL 表写 `{dx}` 是错的，
代码要 `x`）。

| name | 映射 | 必填 params | 可选 params（默认） | 语义/备注 |
|---|---|---|---|---|
| `start` | START | — | — | 初始化 odom 原点；成功后 `_cmd_*=0`。带约 8 s 的灯光/延时准备序列（`_start_sequence`：黄灯 1 s → 红灯 → 7 次绿灯闪 → 绿灯常亮，可回车跳过） |
| `setx` | SET | `x` | — | odom x 绝对；y/z/yaw 用 `_cmd_*`，axes `"x"` |
| `sety` | SET | `y` | — | 同上 |
| `setz` | SET | `z` | — | 同上（z 相对 START） |
| `setrz` | SET | `rz` | — | yaw 绝对，度 |
| `setxy` | SET | `x,y` | — | axes `"xy"` |
| `setxyz` | SET | `x,y,z` | — | axes `"xyz"` |
| `setxyzrz` | SET | `x,y,z` | `rz`（默认 `_cmd_yaw`） | 全轴 |
| `setxyrz` | SET | `x,y` | `rz`（默认 `_cmd_yaw`） | z 保持 `_cmd_z` |
| `bmovex` | BMOVE | `dx` | — | 机体前进；成功后 `_cmd_x/y` 按 `_cmd_yaw` 旋转累加 |
| `bmovey` | BMOVE | `dy` | — | 机体右移 |
| `bmovez` | BMOVE | `dz` | — | 机体 z（+下） |
| `bmoverz` | BMOVE | `drz` | — | 相对转角 |
| `bmovexy` | BMOVE | `dx,dy` | — | 机体平面偏移 |
| `bmovexyz` | BMOVE | `dx,dy,dz` | — | 机体三维偏移 |
| `wmovex` | WMOVE | `x` | — | **绝对** odom x；其它轴用上一目标 |
| `wmovey` | WMOVE | `y` | — | 同上 |
| `wmovez` | WMOVE | `z` | — | 同上 |
| `wmoverz` | WMOVE | `rz` | — | 绝对 yaw |
| `wmovexy` | WMOVE | `x,y` | — | 绝对 xy |
| `wmovexyz` | WMOVE | `x,y,z` | — | 绝对 xyz |
| `wtravelx` | WTRAVEL | `x` | — | **绝对**目标轴；先转向再直线；终态 yaw=运动方向 |
| `wtravely` | WTRAVEL | `y` | — | 同上 |
| `wtravelz` | WTRAVEL | `z` | — | 同上 |
| `wtravelxy` | WTRAVEL | `x,y` | `timeout`（也接受 `time_out`，默认 **120 s**） | 绝对 xy；z 用上一目标；**唯一暴露 timeout 的移动任务** |
| `wtravelxyz` | WTRAVEL | `x,y,z` | — | 绝对 xyz |
| `btravelx` | BTRAVEL | `dx` | — | 机体直线前进 |
| `btravely` | BTRAVEL | `dy` | — | 机体直线右移 |
| `btravelz` | BTRAVEL | `dz` | — | 机体直线下潜/上浮 |
| `btravelxy` | BTRAVEL | `dx,dy` | — | 机体平面直线 |
| `btravelxyz` | BTRAVEL | `dx,dy,dz` | — | 机体三维直线 |

> ⚠️ 两类"绝对 vs 相对"别混：`set*/wmove*/wtravel*` 是 **odom 绝对**（单轴变体靠 `_target` 历史补其它轴），
> `bmove*/btravel*` 是**机体系偏移**。
> ⚠️ 所有 handler 用 `p['x']` 这类直接下标：**缺参数会 KeyError**，被 `run_task_list` 的 `except` 捕获
> （日志 exception，列表继续），`/task/exec` 的响应早已返回成功，调用方看不到失败。

### 3.3 速度 / 推力 / STAY（5 个）

| name | 映射 | params（全部可选，默认 0） | 保持时长 | 说明 |
|---|---|---|---|---|
| `bvelocity` | BVELOCITY | `vx,vy,vz,vyaw`（deg/s），`duration`，`axes` | `duration`；**未给时 = 60 s**（`timeout=duration if >0 else 60`，server 再回退 timeout） | 到时/取消/抢占 → hold；不更新 `_cmd_*` |
| `wvelocity` | WVELOCITY | 同上（速度不随机头转） | 同上 | 同上 |
| `bforce` | BFORCE | `fx,fy,fz,mz`，`duration`，`axes` | 同上 | 推力环；**不建议 LLM 用** |
| `wforce` | WFORCE | 同上 | 同上 | 同上 |
| `stay` | STAY | — | 无 | 立即返回；把目标设为当前位姿 |

> ⚠️ **不要在同一条任务列表里把速度/推力与依赖 `_cmd_*` 的 `bmove*/btravel*` 混用**（代码注释明确警告）：
> 速度产生的位移不可积分，后续相对任务起点会错。
> ⚠️ 给 LLM 生成任务时：速度/推力**必须显式给 `duration`**，否则默认 60 s。

### 3.4 特殊任务（8 个）

| name | params（默认） | 语义 | 阻塞 | 依赖 |
|---|---|---|---|---|
| `navigate` | `x,y,z,rz`（默认各 `_cmd_*`） | **只是 SET 绝对定位**（axes `"xyzrz"`），timeout **120 s**；**不经过 navigator/A*** | 阻塞到到位/120 s | BasicMotion |
| `wait` | `duration=1.0` | `time.sleep(duration)`；`/task/stop` 不会提前打断它 | 阻塞 | — |
| `follow_line` | 见 §3.4.1 | 管道巡线 + 三角/方形标记处理（竞赛专用） | 阻塞到 timeout（默认 180 s）或内部完成 | `vision` 的 `/perception/line/down_{left,right}` + `/perception/detection/down_*` + pose_info + `align_ema_alpha` 节点参数 |
| `arrow_surface` | 见 §3.4.2 | 箭头对准 + ArUco 读扇区 + 短暂出水 + 投信标（竞赛专用） | 阻塞；无总超时（由内部循环界定） | 下视检测 + `/perception/aruco/ids` + pose_info + 舵机 |
| `drop_beacon` | `angle_rad=90`（`ANGLE_DROP_BEACON`） | 发布一次 `/zit6/cmd/servo`，**立即 true** | 不阻塞 | 舵机（无 armed 门控） |
| `take_water_sample` | `angle_rad=0.0`（`ANGLE_SAMPLE_WATER`） | 同上 | 不阻塞 | 舵机 |
| `get_sample` | `pushrod_speed=-1.0`、`pushrod_duration_ms=20000` | 发布一次 `/zit6/cmd/pushrod`，**立即 true** | 不阻塞 | 推杆；**MCU disarm 时固件拒收**（`MicroRosSubscriber::onPushrodCmd`） |
| `release_sampler` | `align_yaw=180.0`、`start_class_id=6`、`approach_z=-0.3`、`approach_x=-0.3`、`approach_timeout=25.0`、`release_pushrod_speed=1.0`、`release_pushrod_duration_ms=20000` | 转向 → 对准 START 标记 → 上浮 `approach_z` → **一次推杆释放** → 机体系靠岸 `approach_x` → 打印释放完成（竞赛专用、流程硬编码） | 阻塞（含 `_align_to_class` 最多 200 次微步） | 下视检测 + pose_info + `_cmd_*` + 推杆 |

> ⚠️ **执行器任务没有物理回执**：`set_servo`/`_send_pushrod` 都是 publish 完就返回，任务 true ≠ 动作到位。
> ⚠️ `release_sampler` 忽略大多数 `_send_action_goal` 的返回值，`/task/stop` 到达后仍可能继续发推杆/舵机。
> ⚠️ `angle_rad` 的单位在代码里是「rad」，但默认常量是 `ANGLE_DROP_BEACON=90` / `ANGLE_SAMPLE_WATER=0.0`，
> 固件把值原样传 `motor_driver->setServoAngle`（`MicroRosSubscriber::onServoCmd`）。**真实物理角度映射未验证**。

#### 3.4.1 `follow_line` 参数（`line_follower.py:LineFollower.__init__` 默认值）

| 参数 | 默认 | 参数 | 默认 |
|---|---|---|---|
| `timeout` | `180.0` s | `forward_step` | `0.06` m |
| `perception_max_age` | `0.60` s | `min_forward_step` | `0.01` m |
| `lost_tolerance` | `6` 帧 | `coast_forward_step` | `0.05` m |
| `line_pid_p/i/d` | `0.00023 / 0 / 0` | `coast_lateral_gain` | `0.15` |
| `line_pid_output_limit` | `0.5` | `search_sweep` | `0.50` m |
| `line_pid_reset_dt` | `1.0` | `search_micro_step` | `0.01` m |
| `line_pid_integral_limit_px` | `1000.0` | `triangle_class_id` | `7` |
| `line_lateral_sign` | `-1.0` | `square_class_id` | `5` |
| `max_lateral_step` | `0.1` m | `mark_suppress_upper_frac` | `0.2` |
| `heading_pid_p/i/d` | `0.4 / 0.005 / 0.02` | `mark_trigger_lower_frac` | `0.2` |
| `heading_pid_output_limit` | `12.0` | `triangle_xy_adjust_dx` | `0.16` |
| `heading_pid_reset_dt` | `1.5` | `triangle_xy_adjust_dy` | `-0.13` |
| `heading_integral_limit` | `60.0` | `triangle_sink_depth` | `0.72` |
| `line_yaw_sign` | `1.0` | `triangle_min_dist` | `0.3` |
| `max_yaw_step` | `14.0`° | `square_rotation_step` | `36`° |
| `image_width` | 节点参数 `down_image_width`=`1280` | `square_rotation_count` | `10` |
| `image_height` | 节点参数 `down_image_height`=`960` | `square_min_dist` | `0.3` |

**行为**：循环「有管道 → 双通道 PID 微步 BMOVE（前向+横向+偏航，每步 0.06 m 级）→ 检查三角/方形标记
（阈值按 bbox 中心 y 比例）→ 对准/前移/下沉/上浮 或 对准/自转 N×36°」；丢帧 ≤6 帧盲跟，超阈值进入
左右横扫搜索。**返回 True 的条件**：持续丢线时已完成 ≥2 个标记（`total >= 2` 分支）；否则到达
`timeout`（默认 180 s）或停止时返回 False。**每次微步都是 BasicMotion goal（timeout 5–8 s）**，
`/task/stop` 会使下一步 `_send_action_goal` 立即失败并让主循环退出（但有延时/标记处理中间态）。
**参数坑（已核对源码）**：
- `stop_when_marker`：只在启动日志里打印，**从未参与行为**（`line_follower.py:execute` 只读一次）。
- `marker_class_ids`（tasks.json/debug_guide 里出现）：**代码从不读取**（全仓 grep 仅配置文件命中）。
- `align_ema_alpha`（tasks.json 的 `follow_line.params` 里出现）：`LineFollower` **不读**；真正生效的是
  `task_runner` 的**节点参数** `align_ema_alpha`（默认 `0.08`），在 `task_runner.py:_align_to_class` 使用。

#### 3.4.2 `arrow_surface` 参数（`arrow_surfacer.py:ArrowSurfacer.__init__` 默认值）

| 参数 | 默认 | 说明 |
|---|---|---|
| `arrow_class_id` | `0` | 箭头类别（实机模型顺序 arrow=0） |
| `yellow_class_id` / `red_class_id` / `green_class_id` | `8 / 4 / 2` | 扇区类别 |
| `target_sector` | `""` | `yellow/green/red`；空=按 ArUco ID 映射（1/2→yellow，3/4→green，5/6→red），读不到默认绿 |
| `view_yaw` | `90.0` | 起始朝向（度） |
| `sector_x` / `sector_y` | `0.0 / 0.0` | 扇区航点（odom 绝对） |
| `sector_travel_z` | `0.4` | 去扇区深度（odom 相对 START） |
| `surface_depth` | `-1.0` | 短暂出水深度 |
| `recover_depth` | `0.4` | 出水后恢复深度 |
| `drop_offset_x` / `drop_offset_y` | `0.25 / 0.15` | 对准后把投放器挪到扇区中心正上方的机体系偏移 |
| `dive_offset` | `0.3` | 投前下潜/投后回升 |
| `drop_settle` | `3.0` | 投前/投后稳定延时 s |
| `servo_reset_delay` | `4.0` | 投后舵机复位延时 s |
| `servo_reset_angle` | 节点 `ANGLE_INIT=0.0` | 复位角 |
| `aruco_rot_step` / `aruco_z_step` | `1.0`° / `0.01` m | 前视 ArUco 搜索微步 |

**行为**：SET 转向 `view_yaw` → 看到箭头才对准（看不见直接跳过）→ WMOVE 出水到 `surface_depth` → WMOVE
回 `recover_depth` → 无 target_sector 时前视旋转/升降找 ArUco → 定扇区 → 点灯 → WTRAVEL 到扇区点 →
左右横移搜索扇区 → `_align_to_class` → BMOVE 投放偏移 → 下潜 → 舵机投信标 → 延时 → 回升 → 复位舵机。
**内部 `_stopped` 是死守卫**（`ArrowSurfacer._stopped` 从未被置位）；`/task/stop` 只在 `_send_action_goal`
层生效，不能阻止后续的非运动执行器步骤。

### 3.5 分类：可复用基础技能 vs 一次性竞赛脚本

| 类别 | 任务 |
|---|---|
| **可复用基础技能**（Agent 可安全组合） | `start`、`set*`、`bmove*`、`wmove*`、`wtravel*`、`btravel*`、`bvelocity/wvelocity`、`stay`、`wait`、`get_sample`、`drop_beacon`、`take_water_sample`、`navigate`（=绝对 SET，不含避障） |
| **一次性竞赛脚本**（硬编码场地/类别/深度/流程，别当通用技能） | `follow_line`、`arrow_surface`、`release_sampler`（以及 `bforce/wforce` —— 危险且非通用） |
| **未暴露但有实现**（缺口） | `align_to_class`、`_search_for_class`、`_move_to_nearest_object_xy`（**定义了但全仓无调用点**，死代码） |

### 3.6 task_map 与文档的差异（Agent 生成任务时必须按代码）

| 文档说法 | 代码事实 |
|---|---|
| `debug_guide.md` 的 WMOVE/WTRAVEL 参数写 `{dx}/{dy}/{dz}` | 代码要 `x/y/z`（`_task_wmovex` 等用 `p['x']`）；按文档写会 KeyError → 任务失败但列表继续 |
| `debug_guide.md` 任务表只有 33 个（无速度/推力/STAY） | `task_map` 有 **44** 个（含 `bvelocity/wvelocity/bforce/wforce/stay`） |
| `debug_guide.md` 列 `marker_class_ids`、`stop_when_marker` | 代码不读 `marker_class_ids`；`stop_when_marker` 只打日志 |
| `node_dependency.md` 说 task_runner 等 action server 最多 15 s | 代码 `wait_for_server(timeout_sec=5.0)` |
| `node_dependency.md` 说 navigator 挂 → task_runner 的 `navigate` 任务失败 | `_task_navigate` 直接发 BasicMotion SET，**不依赖 navigator** |
| `/task/status` 1 Hz（`topic_contract.md`、CLAUDE.md） | 代码 `create_timer(0.5, _publish_status)` = **2 Hz** |

---

## 4. 服务接口与调用语义

### 4.1 `/task/exec`（`uv_msgs/srv/ExecTask`，服务端 `task_runner`）

代码：`task_runner.py:_exec_task_cb`、`_debug_exec_single`。

| 字段 | 语义 |
|---|---|
| `task_name` | `task_map` 的名字（§3） |
| `params_json` | 该任务的参数字典 JSON 字符串；空串 = `{}` |
| `timeout` | 覆盖该任务内**所有** action goal 的 timeout（>0 时生效，`_debug_timeout`） |
| `success` / `message` | 立即返回：`Executing task: X` / `Unknown task: ... Valid: ...` / `Invalid params JSON: ...` / **`ExecTask service only available in debug mode`** |

- **唯一前置：`debug_mode:=true`**（launch 参数，`uv_task/launch/task_launch.py`；预设透传 `debug_mode`）。
- **异步**：服务把任务丢进 daemon 线程后**立即返回**；真正的成功/失败**不会**回传到响应里，也不会写进
  `/task/status`（见 §4.4）。
- 并发保护：`_debug_executing` 只挡**新 `/task/exec`**；不挡 `/task/run` 启动的任务列表（两者可并发）。
- 进入时 `stopped=False; running=True`；`debug_mode` 下启动时**不自动跑** tasks.json。

### 4.2 `/task/run`（`uv_msgs/srv/RunTask`，服务端 `task_runner`）

| 字段 | 语义 |
|---|---|
| `task_name` | `start=true` 时：**绝对路径**的 JSON 文件 → 用它；**相对路径/任意名字 → 忽略**，改用包内默认 `config/tasks.json`（`get_package_share_directory('uv_task')/config/tasks.json`）。`start=false` 时忽略 |
| `start` | `true`=装载+校验+启动列表；`false`=置 `stopped=True`（等价停止） |
| `success` / `message` | `Started N tasks` / `No tasks loaded` / `Stopped` |

- **异步**：启动 daemon 线程后立即返回。
- **无并发保护**：`_run_task_cb` 不检查 `self.running`；重复 start 会起**多个 `run_task_list` 线程**
  共享同一个 `current_index/tasks` → 任务重复/乱序执行（代码事实，未实测）。
- `start=false` 不显式 cancel，但 `_send_action_goal` 的轮询循环每 10 ms 检查 `stopped`，会退出并取消
  当前 goal（≤ 数十 ms + 取消往返）。
- 装载会先 `load_tasks`（解析+校验），失败返回 `No tasks loaded`，原因只在节点日志。

### 4.3 `/task/stop`（`std_srvs/srv/Trigger`，服务端 `task_runner`）

代码：`_stop_task_cb`、`_cancel_goal`（2026-10-12 修 B23：取消只能在 goal handle 上 `cancel_goal_async()`）。

- 先取 `_active_goal_handle` → 置 `stopped=True` → `cancel_goal_async()`；响应固定 `success=true,
  message='Tasks stopped'`。
- **效果边界**：
  - 任务列表：`run_task_list` 下一轮检查到 `stopped` 后退出；`_send_action_goal` 在轮询中发现后取消
    当前 goal（`basic_motion` 收到 cancel → 先 hold 原地再返回）。
  - **不打断**：`wait` 的 `time.sleep`、`follow_line/arrow_surface/release_sampler` 内部的非动作步骤
    （延时、点灯、舵机、推杆）以及这些子模块里从未被置位的 `_stopped` 死守卫。
  - 不改变 `tasks.json`；`stopped` 会被后续 `/task/run`/`/task/exec` 重置。
- **`/task/stop` 不是硬件急停**：它是「取消当前 goal + 停列表」；真正的推力归零只有 basic_motion 退出
  （或 MCU 心跳丢失）才发生。

### 4.4 `/task/status`（`uv_msgs/msg/TaskStatus`，2 Hz）

代码：`_publish_status`。

| 字段 | 语义 |
|---|---|
| `status` | 只有 3 种会被发出：`STATUS_IDLE=0` / `STATUS_RUNNING=1` / `STATUS_PAUSED=2`（`/task/stop` 后残留 PAUSED）。`STATUS_DONE/ERROR` **定义了但从不发送** |
| `current_task_index` | 0 基，当前执行到第几个（debug 模式恒 0） |
| `total_tasks` | 列表长度（debug 模式恒 1） |
| `current_task_name` | 当前任务名（debug 模式 `_debug_task_name`；空闲时为空） |
| `error_message` | 仅两种标记：`[DEBUG MODE]` / `[DEBUG MODE: idle, waiting for /task/exec]`；**没有失败原因** |

> 结论：**Agent 不能从 `/task/status` 知道每条任务成功/失败**，只能看「整体在跑/停了/进度」。
> 这是计划书里必须补的接口（§8.4）。

### 4.5 `/nav/navigate_to`（`uv_msgs/srv/RunTask`，服务端 `navigator`）

代码：`navigator.py:NavigatorNode.navigate_to`、`_navigate_to_cb`；`astar.py:AStarPlanner.plan`。

| 字段 | 语义 |
|---|---|
| `task_name` | **逗号分隔坐标**：`"x,y"` 或 `"x,y,z"`（不是任务名！） |
| `start` | **未使用**（RunTask 类型被两个服务端复用） |
| `success` | 规划是否执行成功（**不代表船动了**） |
| `message` | `'Navigation planned'` / `'Navigation failed'`；解析异常时是异常字符串 |

- **前置**：收到 `/basic_motion/pose_info`（未收到 ⇒ 返回 false + `'Navigation failed'`，原因只在节点日志；
  另一半常见原因是没发 START）。
- **只规划不执行**：`navigate_to` 只做 A*、发布 `/nav/path`（`WaypointPath`），**不发任何运动命令**；
  源码注释明确写 "Actual movement execution would require importing basic_motion or using ROS2 actions"。
  全仓 grep：`/nav/path` **无订阅者**（GUI 也不订阅）。
- **算法事实**（`AStarPlanner`）：网格 `resolution=0.5 m`、障碍膨胀 `safe_radius=2.0 m`；障碍来自
  `/perception/objects` 的**全部**物体 XY（目标物体也会被当障碍）；8 邻接；返回「距起点 ≥1.5 m 的
  第一个航点」；**直路无障 → 直接返回 goal；找不到路 → 也返回 goal**（即找不到路不会报失败）。
- **服务请求无 yaw**：只有 x,y,z；写进 `/nav/path` 的 yaw 恒为当前 yaw（rad）。
- `task_name` 解析失败抛异常 → `message=str(e)`。

### 4.6 调用时序：阻塞/异步（Agent 视角）

**A. 直接 ActionClient 调 BasicMotion（推荐给底层技能）**

```
agent: wait_for_server(/basic_motion)
agent: START（一次性，等 result）  ── 若返回 false：拒绝继续，报安全错误
agent: send_goal(BMOVE/...)
      ├─ 被接受（goal_callback 永远 ACCEPT）
      ├─ 阻塞等 result（server 执行中；agent 可同时收 feedback）
      └─ result.success/message → 判成功/超时/取消/被抢占
agent: 若超时/失败 → cancel_goal_async()（触发 server hold），不要只等
```

**B. `/task/exec`（单条任务；需 debug_mode）**

```
agent → /task/exec(task_name, params_json, timeout) ── 立即返回（ms 级）
      task_runner daemon 线程：_execute_task → 可能多次 BasicMotion goal
agent → 只能轮询 /task/status(2Hz) 判断「整体是否在跑」，无法知道该任务成功/失败
```

**C. `/task/run`（任务列表）**

```
agent → /task/run(task_name=绝对路径 或 "" , start=true) ── 立即返回 "Started N tasks"
      task_runner 线程逐条跑（失败不中止）
agent → /task/stop 或 /task/run(start=false) 停止；/task/status 观察进度
```

**D. `/nav/navigate_to`**

```
agent → /nav/navigate_to("x,y,z") ── 同步返回（只做 A*+发 /nav/path）
      ⚠️ 船不动；仓库里没有执行器消费 /nav/path
```

**服务端阻塞特性汇总**：`/task/exec`、`/task/run` 是**异步开始+进度靠状态话题**；`/task/stop` 同步返回
但**效应异步**；`/nav/navigate_to` 同步返回但**无运动效应**；`/basic_motion` action 是**客户端阻塞到结束**
（可 cancel/feedback）。

### 4.7 任务清单 JSON：结构、校验、Agent 生成约束

**文件结构**（`workspace_auv/src/uv_task/config/tasks.json`）：

```json
{ "tasks": [
    { "name": "start", "params": {} },
    { "name": "setz",  "params": { "z": 0.2 } },
    { "name": "wtravelxy", "params": { "x": 3.8, "y": -4.5, "timeout": 20 } },
    { "name": "wait", "params": { "duration": 0.0 } },
    { "name": "get_sample", "params": { "pushrod_speed": -1.0, "pushrod_duration_ms": 40000 } },
    { "name": "release_sampler", "params": { "align_yaw": 0.0, "start_class_id": 4,
        "approach_z": -0.6, "approach_x": -1.0, "approach_timeout": 2.0,
        "release_pushrod_duration_ms": 40000 } }
] }
```

- 包内还有 `config/tasks2.json`（另一份竞赛配置），但 `setup.py` **只安装 tasks.json** 到 share，
  `tasks2.json` 仅供手工/开发用。
- 注意当前 tasks.json 里混用 `time_out`（旧名）与 `timeout`：`wtravelxy` 两者都接受，**别的任务不读超时**；
  `wtravelxy` 的 3 条 `{"x":0.1,"y":0.0,"time_out":20}` 是绝对短距离航点示例（不是「只动 x/y 的增量」）。

**校验器 `validate_tasks`（`task_runner.py`）只做结构检查**：

1. 根必须是对象且含 `"tasks"`（`load_tasks` 检查根/键/JSON 语法/IO；失败返回 `[]` 且**不抛异常**）；
2. `tasks` 必须是数组；每项必须是对象；
3. 每项 `name` 必须是非空字符串且 ∈ `task_map`；错误信息会附**全部合法任务名**；
4. `params` 缺省为 `{}`；若存在必须为对象。
   **不检查**：必填参数是否齐全、参数类型/范围、未知参数（全被静默忽略或运行期 KeyError）。

**Agent 生成「可复用基础任务」的约束（建议写进计划书）**：

- 只生成**可复用基础技能**（§3.5 左列），不要生成 `follow_line/arrow_surface/release_sampler` 这类场地硬编码；
- 相对移动用 `bmove*/btravel*`（参数 `dx/dy/dz/drz`），绝对移动用 `set*/wmove*/wtravel*`（参数 `x/y/z/rz`）；
- 列表**第一条固定 `start`**；列表中不要插 `start`（会移动原点）；不要混速度/推力与相对移动；
- 速度/推力必须显式 `duration`；
- 生成后先做**自己的 schema 校验**（任务名+必填参数+数值类型；当前仓库没有运行期 schema 校验器——缺口）；
- 通过 `/task/run` 时把 JSON 写到**绝对路径**（相对路径会被忽略替换成默认 tasks.json）；
- `enable_task:=true` 启动 task_runner 是必需的；**若 Agent 还要用 `/task/exec`、或要避免 task_runner
  启动时自动执行 tasks.json，还必须 `debug_mode:=true`**。

---

## 5. 安全与状态机

### 5.1 控制链与写者

```
task_runner / (未来) uv_agent ──action goal──> basic_motion ──/zit6/cmd/setpoint──> MCU 固件
                                                    │                                  │
                                                    └── /zit6/state/{pos,vel,status} <─┘
hw_manager ──/zit6/cmd/agxhbt (8Hz, data=arm_mode)──> MCU（心跳/布防）
```

- **`/zit6/cmd/setpoint` 单写者** = `basic_motion`（`basic_motion.py:create_publisher`）。
  `task_runner` 刻意不发 setpoint（`request_shutdown` 注释）；GUI 遥控面板是已登记的例外
  （`topic_contract.md:§7.5`）。**Agent 不要直接写这个 topic**。
- `/zit6/cmd/{light,servo,pushrod}` 单写者 = `task_runner`（`task_runner.py:pub_light/pub_servo/pub_pushrod`）。

### 5.2 布防 / 心跳 / 固件失效保护（真实 AUV / HIL）

代码：`hw_manager.py:HwManagerNode._heartbeat_cb`；固件
`SafetyMonitor.cpp:SafetyMonitor::check`、`forceDisarmWithNeutralLevel`；
`MicroRosSubscriber.cpp:MicroRosSubscriber::onSetpoint`、`onPushrodCmd`；
`ControlTask.cpp:ControlTask::computeAndPublish`。

| 事实 | 证据 |
|---|---|
| `hw_manager` 以 `heartbeat_rate=8.0 Hz` 发 `/zit6/cmd/agxhbt`，数据 = `arm_mode`（1=正常布防，3=强制布防） | `hw_manager.py:declare_parameter`、`_heartbeat_cb` |
| 固件：**armed 时心跳超时 `kArmedHeartbeatTimeoutMs=1000 ms` → 自动 disarm + `control_level=NONE`** | `SafetyMonitor.hpp` 常量、`SafetyMonitor.cpp:check` |
| 固件：**未 armed 时收到 setpoint 一律丢弃**；POSITION/VELOCITY 还要求导航有效（`nav_valid`），否则丢弃 | `MicroRosSubscriber.cpp:onSetpoint` |
| 固件：**未 armed 时：推力输出恒 0**（`publishThrust(0,...)`） | `ControlTask.cpp:computeAndPublish` |
| 固件：解锁条件 = 心跳计数 ≥10 且持续 ≥1000 ms，且 `heartbeat_data==3` 或（`==1` 且导航有效） | `SafetyMonitor.cpp:isArmingConditionsMet` |
| 固件：**arm 时把当前位姿设为 home offset**，`/zit6/state/pos` 变成相对 arm 点的坐标；disarm 时清 offset | `SafetyMonitor.cpp:executeArm/forceDisarmWithNeutralLevel`、`ControlTask.cpp:updateNavigation` |
| 固件：pushrod 命令 speed 必须 ∈[-1,1]、duration>0，且 **disarmed 时拒收** | `MicroRosSubscriber.cpp:onPushrodCmd` |
| `hw_manager` 的 `watchdog_timeout=7.0 s` 只是本地日志/DEGRADED（**不发任何控制/急停**） | `hw_manager.py:_summary_cb` |
| `hw_manager` 的 `cycle_time_warn_threshold` 声明了但未使用 | `hw_manager.py:declare_parameter`（无其它引用） |

> ⚠️ **SIL 安全差异**：`sim_bringup` 不启动 `hw_manager`；`mcu_sim` **永远 armed、心跳超时未实现**
> （`mcu_control.py` 注释 "always armed; the heartbeat timeout is disabled"）。因此 **SIL 不能验证**
> 「心跳丢失→disarm→推力归零」这条真实失效路径（`hil_architecture.md` §对照 也如此记载）。

### 5.3 推力归零路径（全部）

| 路径 | 行为 | 证据 |
|---|---|---|
| `basic_motion` 正常退出（Ctrl+C/SIGTERM） | 先让当前命令 hold 让位，再发 `control_key=0x12` 推力全 0（3 次）；**推力 0 = 漂航** | `basic_motion.py:main/request_shutdown/emergency_stop` |
| `basic_motion` 被 SIGKILL / 崩溃 | **不发任何东西**；MCU 继续执行最后一条 setpoint（位置环继续走向目标；速度/推力环**无限持续**） | MCU 不会过期 setpoint（固件 `current_setpoint_` 无超时） |
| `hw_manager` 死（REAL/HIL） | 1000 ms 后 MCU disarm → 推力 0 | `SafetyMonitor.hpp/cpp` |
| 串口/微 ROS 链路断 | 心跳与 setpoint 都断 → 同上 disarm；`/zit6/state/status.error_flags` 的 `COMM_TIMEOUT` 位 | 文档 `hil_architecture.md` §安全 + `ZitStatus.msg`；**实机未验证** |
| `/task/stop` | 只 cancel 当前 goal（basic_motion 侧先 hold）+ 停列表；**不归零推力** | `task_runner.py:_stop_task_cb` |
| `/task/run start=false` | 置 stopped；当前 goal 在下一次轮询被取消（hold） | `_run_task_cb`、`_send_action_goal` |

### 5.4 打断与收尾语义（Agent 必读）

1. **被 cancel / 被抢占 → basic_motion 先发「目标=当前位姿」的位置 hold 再返回**（速度/推力也不会继续）。
2. **位置类超时 → 不 hold**：船会继续执行最后一条位置 setpoint 走向原目标。**Agent 的所有超时都必须
   转成 cancel 或 STAY**，不能把「等待超时」当停船。
3. 抢占不是排队：新 goal 立刻生效，旧 goal ≤100 ms 让位（先 hold）。
4. 任务列表的失败不中止：单条失败后列表继续，且基于过时 `_cmd_*` 的后续任务可能把船带错位置。

### 5.5 Agent 崩溃 / 卡死时船会怎样（分进程场景）

前提：真实栈 = `hw_manager` + `basic_motion` + `task_runner` + （新）Agent；SIL 无 `hw_manager`。

| 场景 | 船的行为（代码事实） | 危险度 |
|---|---|---|
| **Agent 崩/卡，且最后动作是 `/task/run` 任务列表** | `task_runner` 线程**继续执行完整列表**（不依赖 Agent）；到点/失败按任务语义走；无人监督 | **高** |
| Agent 崩/卡，最后动作是 `/task/exec` 单条任务 | 该任务执行完为止；无结果回传 | 中 |
| Agent 崩/卡，最后动作是直接发的 BasicMotion goal | `basic_motion` 把该 goal 执行完；位置类到点即停在该点，**若超时则 abort 但不 hold → 船继续走向最后目标**；速度/推力类到 duration 后自动 hold | 中 |
| Agent 卡但进程在（LLM 超时/无输出） | 同上；**没有任何超时机制会替它收船** | **高** |
| `basic_motion` 崩溃 | setpoint 停止更新；只要 `hw_manager` 还在发心跳，MCU 保持 armed 并执行最后一条 setpoint → 位置目标继续走 / 速度目标无限走 | **高** |
| `hw_manager` 崩溃（REAL/HIL） | 1 s 后 MCU disarm + 推力清零 → 漂航/正浮力上浮；`basic_motion` 后续命令被固件丢弃（未 armed） | 中（会失控上浮，但不再驱动） |
| 整栈崩溃 | 同 `hw_manager` 崩溃路径 | 中 |
| SIL 中 `basic_motion` 崩溃 | `mcu_sim` 永远 armed、无心跳失效 → 继续执行最后 setpoint，**无任何自动失效保护** | **高（仅调试意义）** |
| MCU 自身死机/链路半断 | 未知（未验证） | ? |

> **结论**：Agent 必须假设「我死了没人管船」。安全监督器必须是**独立进程**，且失效动作要能在
> Agent 无响应时自动执行。

### 5.6 Agent 层必须实现的看门狗 / 急停设计要点

1. **独立安全监督进程（Supervisor）**：Agent 以 2–5 Hz 发布 `/agent/heartbeat`
   （`std_msgs/UInt32` 或 ROS 2 liveliness QoS）；Supervisor 超过 1.0–1.5 s 收不到 →
   按固定顺序执行失效动作：
   ① `/task/stop`（取消当前 goal + 停列表）；
   ② 取消 Agent 自己发过的 goal（若 supervisor 持有句柄副本则直接 cancel）；
   ③ 调 `basic_motion` 新增的 **hold 服务**（位置保持）→ 若位姿过期/失联再调 **estop 服务**（推力 0）。
   **不要**让 Supervisor 直接 publish `/zit6/cmd/setpoint`（会变成第二写者）。
2. **单写者纪律**：Agent 的运动一律经 BasicMotion action 或 task_runner；不写 `/zit6/cmd/*`。
3. **超时纪律**：每个技能有界超时（建议 ≤ 底层 goal timeout）；超时 → cancel（触发 hold）→ 报错；
   不依赖 `motion timeout` 停船。
4. **并发纪律**：同一时刻只允许 1 条运动技能 in-flight；禁止两路同时发 goal（会互相抢占 + 不可预测）；
   禁止并发 `/task/run`；`/task/exec` 与 `/task/run` 不混用。
5. **新鲜度检查**：`PoseInfo` 超过 ~0.5 s 未更新、`/zit6/state/status` 超过 ~1 s、`is_armed=false`、
   `error_flags≠0`、`navigation_ready=false` → 拒绝发新运动/中止当前技能。
6. **首次启动门**：等 Action server + 第一帧状态/位姿 → START → 记录 origin（Agent 自己保存
   `origin_*`，因为 `PoseInfo` 无 origin 有效标志）→ 之后拒绝任何 `START`（除重标定流程）。
7. **重布防处理**：监视 `is_armed` 0→1 跳变；实机 MCU 重新 arm 会重置 map/home 原点
   （§5.2）→ 立即中止技能、清空 odom 假设、必要时重新 START 并重规划。
8. **深度安全**：`z` 是相对 START 的；所有深度技能应带 `origin_z` 换算并 clamp（例如不超过 X m 绝对深度），
   并在 PoseInfo target 与实际差异过大时报警。
9. **黑匣子**：记录「observation → LLM 决策 → skill 调用 → 结果」全过程，便于事后复盘（比赛现场必用）。
10. **急停可被外部触发**：除 Agent 自身，Supervisor 还要接受操作手 `/agent/estop`（或直接 `/task/stop`）
    并锁存；恢复需显式 `/agent/resume`。

---

## 6. Observation：Agent 应包含什么

### 6.1 可用话题/数据源（代码事实）

| 数据 | 话题/接口 | 类型/频率 | 关键字段 | 坑 |
|---|---|---|---|---|
| 位姿 | `/basic_motion/pose_info` | `uv_msgs/PoseInfo`；设计 30 Hz，完整栈实测 **15.58 Hz**（B20） | `stamp`、`origin_{x,y,z,yaw}`、`robot_{x,y,z,roll,pitch,yaw}`、`target_*`（度） | **无 frame_id**；**无 origin 有效标志**；odom z 相对 START；yaw=度；`stamp` 是测量接收时刻 |
| 机体速度 | `/zit6/state/vel` | `Float32MultiArray[6]`，60 Hz（实测 59.9） | `[vx,vy,vz,vroll,vpitch,vyaw]` **机体系**，rad/s | 不含 roll/pitch 时也兼容 4 元素 |
| map 位姿（MCU 原始） | `/zit6/state/pos` | `Float32MultiArray[6]`，30 Hz（实测 29.9） | `[x,y,z,roll_rad,pitch_rad,yaw_rad]` | **是 map 系（实机=相对 arm 点）**，不是 odom；不要把它的 z 当 odom z |
| MCU 状态 | `/zit6/state/status` | `ZitStatus`，10 Hz（实测 9.98） | `is_armed`、`control_level`、`error_flags`（FORCE_STOP/SENSOR_FAIL/VOLTAGE_LOW/COMM_TIMEOUT）、`battery_voltage`、`navigation_ready`、`ins_state`、`cycle_time_ms`、`control_overrun_count`、`thrust_tx_fail_count` | `control_level` 分不出 world/body |
| 推力 | `/zit6/state/thr` | `Float32MultiArray[6]`，30 Hz | `[Fx,Fy,Fz,Mx,My,Mz]`；SIL 下 Mx/My 恒 0 | — |
| 任务状态 | `/task/status` | `TaskStatus`，**2 Hz** | `status`（IDLE/RUNNING/PAUSED）、`current_task_index/total_tasks`、`current_task_name`、`error_message` | **无逐任务成败**；DONE/ERROR 不发；stop 后残留 PAUSED |
| 2D 检测 | `/perception/detection/{front,down}_{left,right}` | `DetectionArray`；相机 20/30 Hz，YOLO 推理速率未实测 | `class_id`、`confidence`、`pixel_x/y`、bbox | 每通道独立；无深度/无世界坐标 |
| 3D 物体 | `/perception/objects` | `ObjectPositionArray`，10 Hz 定时广播 | `class_id`、`instance_id`、`class_name`、`world_{x,y,z}`、`confidence`、`num_observations` | **累积记忆，永不清理**（无 age 字段；`num_observations` 实为射线数）；只有产出了交会位置的物体才会出现；依赖 pose 有效 |
| 巡线 | `/perception/line/{down_left,down_right}`（+ front 两路有发布无订阅） | `LineState` | `detected`、`center_error[-1,1]`、`heading_error_deg`、`area_ratio` | 只在 vision 正常时；front 路无人订阅 |
| ArUco | `/perception/aruco/ids` | `Int32MultiArray` | 当前帧 ID 列表 | 任务里会累积成 set |
| 图像（仿真） | `/auv/{front,down}_cam/{left,right,stitched}` | `sensor_msgs/Image`；场景 20/30 Hz | — | 仅仿真有；**实机不发布 ROS 图像** |
| 图像（实机） | `vision` 本地 MJPEG（默认 `mjpeg_port=8090`，路径 `/front`、`/down`、`/front_annotated`、`/down_annotated`），go2rtc UI `:1984` | HTTP MJPG | — | 不是 ROS 话题；Agent 要和 vision 同机（或代理） |
| 规划路径 | `/nav/path` | `WaypointPath` | 起点+下一航点 | **无消费者、无执行**；可作显示/调试 |
| 指示灯状态 | **无读回** | — | — | `/zit6/cmd/light` 只写；task_runner 内部状态机不外发 |
| 旧接口（不可用） | `/auv/state`（`AuvState`）、`/zit6` 之外无；`uv_msgs/srv/GetState` | — | — | **`/auv/state` 无发布者、`GetState` 无服务端**（`service_action_contract.md:§10` 死定义登记）；不要依赖 |

### 6.2 建议的 Observation 结构（计划书可直接引用）

```jsonc
{
  "t": 1712345678.123,                    // 采集时刻（秒）
  "pose": {                               // 来自 PoseInfo（odom 系）
    "x": 0.0, "y": 0.0, "z": 0.0,         // m，相对 START
    "roll": 0.0, "pitch": 0.0, "yaw": 0.0,// 度
    "origin": [0,0,0,0],                  // map 系原点（x,y,z,yaw），首次 START 时记录
    "map": [0,0,0,0],                     // 由 origin+robot 换算（x,y 旋转 + z 偏移）
    "stamp_age_s": 0.03,                  // 最新性：now - pose.stamp
    "valid": true                         // Agent 自维护：已 START 且 origin 有效
  },
  "velocity": { "vx": 0, "vy": 0, "vz": 0, "vyaw": 0 },   // 机体系 m/s、deg/s（由 /zit6/state/vel 换算）
  "mcu": {
    "armed": true, "control_level": 1,     // 1=POS 2=VEL 3=FORCE 0=NONE
    "navigation_ready": true, "ins_state": 3,
    "battery_v": 16.2, "error_flags": 0,   // 位域含义见 ZitStatus
    "cycle_ms": 10.0, "thrust_tx_fail": 0
  },
  "task": { "status": 1, "index": 3, "total": 9, "name": "follow_line" },  // /task/status
  "objects": [                             // /perception/objects + 自维护新鲜度
    { "class_id": 7, "class_name": "triangle", "instance_id": 0,
      "world": [1.2, -0.4, 2.1], "confidence": 0.83, "num_obs": 14, "age_s": 0.4 }
  ],
  "detections": { "front_left": [...], "down_left": [...] },  // 原始 2D（可选，量大）
  "line": { "down_left": {"center_error": 0.02, "heading_deg": -3.1}, "...": {} },
  "aruco_ids": [3],
  "images": {                              // 图像句柄/URL，不把像素塞进文本
    "front": "mjpeg://127.0.0.1:8090/front",
    "down":  "mjpeg://127.0.0.1:8090/down"
  },
  "agent": { "last_skill": "align_to_class", "skill_inflight": true, "skill_elapsed_s": 2.1 }
}
```

**给 LLM 的文字 observation 建议只含**：位姿+新鲜度、速度、armed/control/错误、任务进度、按类聚合的
物体列表（带 `age_s` 与 `instance_id`）、巡线/ArUco 摘要、最近技能结果；**图像单独作为多模态输入**
（sim 取 ROS 图像，real 从 MJPEG 抓帧，建议 5–10 fps、裁剪下视图）。

### 6.3 Observation 相关缺口（必须知道）

1. `PoseInfo` 无 `frame_id`、无 `origin_valid`、无速度；不能只看 topic 判断坐标系是否已初始化。
   `target_*` 是**最后一条位置目标**（速度/推力命令不更新它，空闲时也保持旧值），**不能用
   `target - robot` 判断「是否在动」**，要看 `/zit6/state/vel` 或 action feedback。
2. `PoseInfo` 频率在完整栈只有 ~15.6 Hz（B20），对 0.1 m 容差的控制够用，但视觉对准/Agent 决策要
   考虑 ≤70 ms 的位姿延迟；视觉任务内部已用「帧时间戳 + 位姿历史」对齐（`task_runner._lookup_pose`）。
3. `/perception/objects` 永不清理 → 旧物体会一直出现；Agent 必须自己按 `num_observations`/检测新鲜度
   过滤，或要求新增 `age` 字段。
4. `/task/status` 无失败信息（§4.4）。
5. 无「当前技能/意图」状态话题；Agent 需自建内部状态并可选发布 `/agent/status`。
6. 实机没有 ROS 图像通道；若 Agent 需要 ROS 图像，要给 `vision` 增加节流图像 publisher（新接口）。
7. 无 TF（`/tf` 实测 0 消息、`/tf_static` 不存在），所以不要依赖 TF 做坐标变换。
8. `/zit6/state/vel` 的物理定义 SIL 与实机不同：SIL 是机体原点速度（odometry twist），实机来自惯导
   （含 DVL/杆臂、会漂移）（`topic_contract.md:§9` 保真差距）；Agent 不要假设两者同一精度。

---

## 7. 缺口清单（给计划书的「要做什么」）

| # | 缺口 | 事实/影响 | 建议 | 优先级 |
|---|---|---|---|---|
| G1 | **`align_to_class` 未暴露为任务/服务** | 实现存在（`task_runner.py:_align_to_class`，下视双目三角+EMA，最多 200 次 SET 微步），只被 `follow_line/arrow_surface/release_sampler` 内部调用；**无收敛判据**（跑满 200 次就返回 True）；`_best_down_detection` 只按 class_id 取最高置信度，**无法区分 instance**；每个微步是一次 `SET timeout=0.02` 的 goal（会以 `"motion timeout"` abort 且**不 hold**），靠连续 setpoint 让船缓慢靠近 | 新增 `align_to_class {class_id, instance_id?, timeout?}` 任务/技能；增加收敛判据与安全超时 | **P0** |
| G2 | **`_move_to_nearest_object_xy` 是死代码** | 定义在 `task_runner.py`，**全仓无调用点**；用 `/perception/objects` 找最近同类物体并 SET 过去 | 暴露成 `approach_object {class_id, target_distance?}` 技能；增加无检测时的失败语义 | **P0** |
| G3 | **`/nav/navigate_to` 只规划不执行** | `navigator.navigate_to` 只发 `/nav/path`；**无消费者**；`navigate` 任务绕过导航器 | 要么实现执行器（A* 航点 → BasicMotion 序列 + 反馈/中断），要么明确标记为 planning-only 并提供新 `/nav/go_to` action | **P0** |
| G4 | **无 Agent 看门狗/急停接口** | Agent 死了船继续跑（§5.5）；`hw_manager` 的保护只覆盖心跳丢失 | `uv_agent` 安全监督进程 + `basic_motion` 新增 hold/estop 服务（保持单写者） | **P0** |
| G5 | **无逐任务结果反馈** | `/task/status` 只有 IDLE/RUNNING/PAUSED，无 DONE/ERROR/失败原因；`/task/exec` 响应异步 | 新增 `/task/event` 话题或 `RunTask` action（goal=任务列表，result=每任务结果，feedback=进度） | **P0** |
| G6 | **task 列表并发无保护** | 重复 `/task/run` 起多线程；`/task/exec` 与列表可并发 | 加 `_list_running` 锁/拒绝策略；增加「运动所有权」租约（Agent vs task_runner） | **P0** |
| G7 | **`/task/stop` 不完整** | 子模块 `_stopped` 死守卫；`release_sampler`/`arrow_surface` 的非运动执行器步骤不检查停止；`wait` 不可打断 | 统一 stop 传播（子模块读 node.stopped）；执行器命令前检查 stopped；`/task/stop` 增加「锁存急停」模式 | P1 |
| G8 | **`/task/exec` 仅在 debug 模式** | 部署时若忘开 `debug_mode`，Agent 无法用单任务 | uv_agent 自带技能执行器（直接 BasicMotion），或把 `/task/exec` 从 debug 门控中拆出（受安全策略约束） | P1 |
| G9 | **无运行期任务 schema 校验** | `validate_tasks` 只查结构；必填 params/类型/范围不查；KeyError 在任务线程里被吞 | 新增 `/task/validate`（dry-run，返回问题列表）或把本文件的参数表变成 schema | P1 |
| G10 | **实机无 ROS 图像** | `vision` 明确不发布 ROS Image（`vision.py` 顶部注释），只有 MJPEG `:8090` | 给 `vision` 加节流 `sensor_msgs/Image`/`CompressedImage` publisher（参数控制开关/帧率/分辨率） | P1 |
| G11 | **PoseInfo 不完整** | 无 frame_id/origin 有效标志/速度；15.6 Hz（B20） | 新增 `PoseInfo.origin_valid`（或 Agent 自维护）；考虑发布 `/auv/odom_velocity` 或在 PoseInfo 加 vel | P1 |
| G12 | **`/perception/objects` 无新鲜度** | 累积记忆永不清理；`num_observations` 是射线数 | 增加 `age`/`last_seen` 字段或定期清空策略 | P1 |
| G13 | **任务参数死配置/文档滞后** | `marker_class_ids`、`stop_when_marker` 无效；`align_ema_alpha` 放错层级；debug_guide 参数名错、缺 5 个任务 | 修文档/代码；Agent 只用本文件 §3 参数表 | P2 |
| G14 | **状态灯无读回** | task_runner 内部状态机/灯光没有对外状态话题 | 若要 Agent/人机协同，新增 `/task/indicator` 或复用 `/task/status` 加字段 | P2 |
| G15 | **SIL 缺心跳失效保护** | `mcu_sim` 永远 armed | 在 SIL 里为 `hw_manager` 提供 stub 或给 `mcu_sim` 加可选心跳超时，才能测 Agent 失效链 | P2 |

---

## 8. 技能层 API 设计建议

### 8.1 设计原则

1. **单一运动写者**：所有运动经 `basic_motion`（action 或新增 service）；Agent 绝不直接写
   `/zit6/cmd/setpoint`。执行器（灯/舵机/推杆）统一经 task_runner（现有）或新服务，保持单写者。
2. **同步语义显式化**：每个技能明确「调用何时返回」「执行何时结束」「结果怎么拿」；
   长流程用 `long_running=true` 的 action（带 feedback）而非 fire-and-forget 服务。
3. **超时即 cancel**：技能超时必须触发 cancel/hold（因为 BasicMotion 的位置超时不停船），
   并在结果中区分 `timeout / cancelled / superseded / not_ready / rejected / failed`。
4. **可中断**：所有长技能响应 cancel，且取消后船进入位置保持；不可中断的（`wait`、舵机/推杆）
   要在工具描述里标明。
5. **前置检查统一**：`pose valid + fresh`、`armed`、`navigation_ready`、`no error_flags`、
   `仅一个 in-flight 运动技能`；不满足 → 立即返回结构化错误，不要盲发。
6. **观测与执行同源**：技能内部用与 Observation 相同的位姿/物体数据，避免「Agent 看到 A、技能跑 B」。

### 8.2 分层：复用 vs 新增

| 层 | 现在有什么 | 建议 |
|---|---|---|
| 原语（运动） | `/basic_motion` action，11 cmd_type | **复用**；Agent 用 ActionClient 直接调（全轴绝对/机体系偏移） |
| 确定性宏（竞赛/可复现流程） | task_runner 44 个任务 + JSON 列表 | **复用**；新增校验/结果反馈（G5/G9），必要时新增任务（G1/G2） |
| 导航 | `/nav/navigate_to` 只规划 | **补执行器或明确弃用**（G3） |
| 视觉闭环 | `_align_to_class`/`_move_to_nearest_object_xy` 内部/死代码 | **新增技能**（G1/G2） |
| Agent 层 | 无 | **新增包 `uv_agent`**：统一 skill action、安全监督、observation 聚合 |

### 8.3 建议的统一 Skill Action（新包 `uv_agent`，消息放 `uv_msgs`）

```text
# uv_msgs/action/Skill.action  （建议新增）
string skill_name        # 见 §8.4 清单（snake_case）
string params_json       # 技能参数 JSON（每个技能自己的 schema）
float32 timeout          # 秒；<=0 用技能默认上限
---
bool success
string message           # ""=成功；"timeout" / "cancelled" / "superseded" /
                         # "not_ready" / "rejected" / "failed:<原因>"
string data_json         # 技能返回，如 {"object": {...}, "final_pose": {...}}
---
float32 progress         # 0..1（未知 -1）
string state             # planning | moving | aligning | acting | holding
string detail_json       # 调试/观测用（可选）
```

建议**一个 Action Server 只串行执行一个技能**（在 `uv_agent` 内加互斥），并提供
`/agent/skills`（列出技能）、`/agent/estop`、`/agent/resume` 服务；心跳 `/agent/heartbeat`。

### 8.4 建议技能清单（名称/参数/返回/超时/可中断/底层）

| skill | 参数 | 返回 `data_json` | 默认超时 | 可中断 | 底层实现 | 现状 |
|---|---|---|---|---|---|---|
| `go_to` | `{x,y,z,yaw}`（odom 绝对） | `{pose}` | 60 s | ✅ | BasicMotion SET（全轴） | 现在可用 |
| `move_body` | `{dx,dy,dz,dyaw}`（机体系） | `{pose}` | 60 s | ✅ | BasicMotion BMOVE | 现在可用 |
| `travel_to` | `{x,y,z}`（odom 绝对，会改 yaw） | `{pose}` | 60 s | ✅ | WTRAVEL | 现在可用 |
| `travel_body` | `{dx,dy,dz}` | `{pose}` | 60 s | ✅ | BTRAVEL | 现在可用 |
| `hold` | `{}` | `{}` | 即回 | — | STAY | 现在可用 |
| `wait` | `{duration}` | `{}` | duration | ❌（sleep） | task `wait`/本地 sleep | 现在可用 |
| `set_depth` | `{z}`（odom 相对，封装绝对换算） | `{pose}` | 60 s | ✅ | SET 全轴（用当前 pose 填其它轴） | 现在可组合 |
| `stop_now` | `{}` | `{}` | 5 s | — | cancel 当前 goal + STAY + `/task/stop` | **新增**（组合） |
| `exec_task` | `{name, params}` | `{task_result}` | 由技能给 | 部分 | `/task/exec`（需 debug_mode） | 现在可用但无结果回传 → **建议换成 action** |
| `run_task_list` | `{tasks:[{name,params}] 或 path}` | `{results:[...]}` | 计算 | 部分 | 写临时 JSON + `/task/run`（绝对路径） | 现在可用但无结果 → **需 G5** |
| `stop_task_list` | `{}` | `{}` | 5 s | — | `/task/stop`（或 `/task/run start=false`） | 现在可用 |
| `align_to_class` | `{class_id, instance_id?, timeout?, max_iters?}` | `{object_pose}` | 20 s | ✅ | 新 task（复用 `_align_to_class`，加收敛判据） | **需新增**（G1） |
| `approach_object` | `{class_id, target_distance?}` | `{object_pose}` | 30 s | ✅ | 新 task（复用 `_move_to_nearest_object_xy`） | **需新增**（G2） |
| `navigate_plan` | `{x,y}` | `{path}` | 5 s | — | `/nav/navigate_to`（明确 planning-only） | 现在可用（但船不动） |
| `navigate_go` | `{x,y,z?,yaw?}` | `{reached,pose}` | 120 s | ✅ | **新导航执行器**：A* 航点 → BasicMotion 序列 | **需新增**（G3） |
| `follow_line` | §3.4.1 参数 | `{markers_done}` | 180 s | 部分 | task `follow_line` | 现在可用（竞赛脚本） |
| `arrow_surface` | §3.4.2 参数 | `{sector,aruco}` | 120 s | 部分 | task `arrow_surface` | 现在可用（竞赛脚本） |
| `release_sampler` | §3.4 参数 | `{}` | 120 s | 部分 | task `release_sampler` | 现在可用（竞赛脚本，动作不回执） |
| `drop_beacon` | `{angle_rad}` | `{}` | 5 s | — | task `drop_beacon`（舵机，无回执） | 现在可用 |
| `take_water_sample` | `{angle_rad}` | `{}` | 5 s | — | task `take_water_sample` | 现在可用 |
| `get_sample` | `{pushrod_speed,pushrod_duration_ms}` | `{}` | 5 s | — | task `get_sample` | 现在可用（无回执） |

> **不可靠标注**：所有舵机/推杆技能「返回成功」只代表命令已发布，无物理回执；计划书里应写成
> 「动作已下发」而不是「动作完成」。

### 8.5 组合/编排边界

| 交给 task_runner（确定性、可回放） | 留在 Agent（视觉/决策） |
|---|---|
| 竞赛整条流程（`start → 深度/航点 → follow_line → arrow_surface → …`） | 看图像判断「现在该做哪个阶段/扇区/类别」 |
| 固定参数的基础动作序列（由 Agent 生成 JSON 后一次性执行） | 根据 `/perception/objects` 动态选目标、闭环对准 |
| 需要与 task_runner 位置跟踪 `_cmd_*` 一致的相对移动 | 异常处理、重试、状态汇报、人在回路确认 |

**硬规则（建议写进计划书）**：

1. **同一时刻只有一个运动生产者**；Agent 开始发技能前先确保 task_runner 不在跑列表
   （`/task/status.status==IDLE` 或先 `/task/stop`），反之亦然。理想做法是加「运动所有权租约」（G6）。
2. Agent 生成的 JSON 列表**只能包含 §3.5 左列的可复用任务**，且必须先走 schema 校验；
   每条列表首项 `start`，中间不得再 `start`。
3. 视觉闭环技能（`align_to_class`/`approach_object`）只用下视检测/`/perception/objects`；
   若感知超时/无目标 → 返回结构化失败，让 LLM 决定「搜索/换目标/放弃」，**不要自动盲走**。
4. 不做「LLM 直接生成 setpoint/速度/推力」；LLM 只选技能 + 填有界参数（深度/距离/角度/类别），
   安全监督器对参数做上限裁剪。
5. 每轮决策后必须能看到**最新的 pose + 技能结果**再决定下一步（禁止开环连续发多步）。

### 8.6 需要新增/修改的接口清单（按优先级）

| # | 接口 | 类型 | 说明 |
|---|---|---|---|
| N1 | `basic_motion` 服务 `/basic_motion/hold`（Trigger） | 新服务 | 由 basic_motion 节点实现：取消当前 goal + 发当前位置 setpoint（保持写者唯一） |
| N2 | `basic_motion` 服务 `/basic_motion/estop` + `/basic_motion/clear_estop` | 新服务 | 推力清零并锁存拒绝新 goal（急停）；只有显式 clear 恢复 |
| N3 | `uv_agent`：Skill action server + `/agent/heartbeat` + `/agent/estop`/`/agent/resume` + 独立 Supervisor | 新包 | 统一技能 API；看门狗；observation 聚合 |
| N4 | task_runner：逐任务结果事件（`/task/event` 或 RunTask action 的 result） | 改/新 | 让 Agent 知道每条任务成功/失败/耗时 |
| N5 | task_runner：任务 schema 校验/干跑（`/task/validate`） | 新服务 | 生成式任务的运行前检查 |
| N6 | task_runner：并发保护 + 运动所有权租约 | 改 | 拒绝重复 run；Agent/task 互斥 |
| N7 | 新任务 `align_to_class` / `approach_object` | 改 `task_map` | 复用现有内部实现，补参数/收敛/超时 |
| N8 | nav 执行器 `/nav/go_to`（action）或删除 navigate_to 的「执行」预期 | 改/新 | A* 航点 → BasicMotion 序列 + 反馈/取消 |
| N9 | `vision` 节流图像 publisher（`Image`/`CompressedImage`，参数开关） | 改 | 实机给 Agent 提供 ROS 图像（或文档化 MJPEG 抓帧） |
| N10 | `PoseInfo` 增 `origin_valid`/`frame_id`；`/perception/objects` 增 `age_s` | 改 msg | 观测可判定性 |

> 注：N1/N2 是保持「`/zit6/cmd/setpoint` 单写者」的关键——不要在 `uv_agent` 里自己建 publisher。

---

## 9. 文档说法 vs 代码事实（Agent 计划书引用时的纠偏表）

| # | 文档说法 | 代码事实 | 影响 |
|---|---|---|---|
| D1 | `/task/status` 1 Hz（`topic_contract.md` §6、CLAUDE.md） | `create_timer(0.5, _publish_status)` = **2 Hz** | 观测频率按 2 Hz 设计 |
| D2 | `debug_guide.md` WMOVE/WTRAVEL 参数 `{dx,dy,dz,drz}` | 代码 `p['x']/p['y']/p['z']/p['rz']` | 按文档生成任务会 KeyError→静默失败 |
| D3 | `debug_guide.md` 任务表 33 个 | `task_map` **44** 个（缺 `bvelocity/wvelocity/bforce/wforce/stay`） | 任务工具清单按代码 |
| D4 | `debug_guide.md`/tasks.json 列 `marker_class_ids` | 代码不读；`stop_when_marker` 只打日志 | 参数无效 |
| D5 | `basic_motion_action.md` STAY「target/duration 均忽略」 | STAY 也要求 `target` 长度 ≥4（否则 abort） | 客户端必须填 4 个 0 |
| D6 | `service_action_contract.md` 多处写「server 拒绝 goal」 | `goal_callback` 永远 ACCEPT；失败在 result 里 | 必须检查 `result.success` |
| D7 | `node_dependency.md` task_runner 等 action server 15 s | 代码 5 s | 启动时序 |
| D8 | `node_dependency.md` navigator 挂→ task_runner `navigate` 失败 | `_task_navigate` 直接发 SET，不依赖 navigator | 依赖图错误 |
| D9 | `topic_contract.md` §7 说 `/perception/line/front_left` 被 `line_follower` 订阅 | `line_follower` 只订阅 `down_left/down_right` | 订阅表错误 |
| D10 | `service_action_contract.md` `/task/run` task_name「任务名，或 tasks.json 路径」 | 只有**绝对路径**生效；其它一律换成默认 tasks.json | Agent 必须传绝对路径 |
| D11 | CLAUDE.md 说 `marker_class_ids` 等参数存在即生效 | 见 D4 | — |

---

## 10. 未验证 / 待实测（计划书里要保留不确定性）

1. **`_align_to_class` 的实际收敛性**：无收敛判据（跑满 200 次即返回 True），每步 0.02 s 超时 + EMA；
   实际对中精度、耗时、在流/漂移下的表现**未实测**。
2. **中断时延**：`/task/stop` 在 `follow_line`/`arrow_surface`/`release_sampler` 内部的实际停止时延、
   是否仍会投信标/推杆——由代码结构推断存在残余动作，**未实测**。
3. **重 arm 后 odom 跳变**：由固件 `executeArm` 设 home offset + `ControlTask::updateNavigation` 推导，
   **未实测**；但计划书应把它当真实风险设计。
4. **视觉检测速率**：相机 20/30 Hz，YOLO 推理每通道实际 FPS、丢帧策略**未实测**。
5. **舵机/推杆物理量与 `angle_rad`/`speed` 的映射**（`ANGLE_DROP_BEACON=90` 等）**未验证**。
6. **串口/微 ROS 链路半断的行为**（`error_flags` 位、MCU 是否及时 disarm）**未验证**。
7. **`/nav/navigate_to` 的 `/nav/path` 是否被 GUI/外部工具消费**：全仓 grep 无订阅者，但
   `visualization/auv_visualizer.py` 可能未来接入（当前未订阅）。
8. **速度/推力命令的船体响应**（hold 切换的过冲、漂移）**未实测**。
9. **`tasks.json` 现状**：`tasks.json` 里的 `time_out`（旧名）与 `timeout` 混用，除 `wtravelxy` 外
   其它任务不读 timeout——`tasks.json` 未来若被 Agent 生成，需统一。

---

## 11. 证据锚点索引（本文件引用的主要事实源）

**代码**

- `workspace_auv/src/uv_msgs/action/BasicMotion.action:Goal`（11 cmd 定义/字段语义）
- `workspace_auv/src/uv_control/uv_control/basic_motion.py:BasicMotionNode`（全部命令语义）
  - `cmd_type_names`、`fuse_target_axes`、`TOL_*`、`STEP_*`、`DEFAULT_DURATION`
  - `_action_goal_cb` / `_exec_lock` / `_goal_generation` / `_is_interrupted`
  - `_execute_command`（派发/结果）、`_hold_current_position`、`_wait_reached`、`_wait_duration`
  - `_step_move_world`、`_travel_world`、`effective_duration`
  - `start`、`_map_to_odom`/`_odom_to_map`、`_publish_pose_info`
  - `main` / `request_shutdown` / `emergency_stop`
- `workspace_auv/src/uv_task/uv_task/task_runner.py:TaskRunnerNode`
  - `task_map`（44 任务）、`_send_action_goal`、`_execute_task`、`run_task_list`
  - `_execute_task` 各 `_task_*` handler、`_align_to_class`、`_search_for_class`、`_move_to_nearest_object_xy`
  - `validate_tasks` / `load_tasks`、`_run_task_cb` / `_stop_task_cb` / `_exec_task_cb`
  - `_publish_status`、`main`（auto-start / debug_mode）、`request_shutdown`
- `workspace_auv/src/uv_task/uv_task/line_follower.py:LineFollower`（参数默认值、`execute`、`_follow_step`）
- `workspace_auv/src/uv_task/uv_task/arrow_surfacer.py:ArrowSurfacer`（参数默认值、`execute`）
- `workspace_auv/src/uv_task/config/tasks.json`（默认任务列表）
- `workspace_auv/src/uv_nav/uv_nav/navigator.py:NavigatorNode.navigate_to`（规划-only）
- `workspace_auv/src/uv_nav/uv_nav/astar.py:AStarPlanner.plan`（resolution/safe_radius/无路返回 goal）
- `workspace_auv/src/uv_hm/uv_hm/hw_manager.py:HwManagerNode`（心跳/看门狗/参数）
- `workspace_auv/src/uv_perception/uv_perception/vision.py`（实机不发布 ROS Image；MJPEG `:8090`）
- `workspace_auv/src/uv_perception/uv_perception/position.py:PositionNode`（`CLASS_NAMES`、`_broadcast_objects`、`object_memory`）
- `workspace_auv/src/uv_msgs/msg/{PoseInfo,TaskStatus,Detection,DetectionArray,ObjectPosition,ObjectPositionArray,LineState}.msg`
- `workspace_auv/src/zit6_interfaces/msg/{ZitStatus,ZitSetpoint,ZitPushrod}.msg`
- `third_party/AUV_zit6_cmake/UserApp/Component/Safety/SafetyMonitor.{hpp,cpp}`（心跳超时 1 s → disarm）
- `third_party/AUV_zit6_cmake/UserApp/Component/MicroRos/MicroRosSubscriber.cpp`（armed 门控/舵机/推杆/心跳）
- `third_party/AUV_zit6_cmake/UserApp/Application/ControlTask.cpp`（home offset、未 armed 推力 0）
- `third_party/AUV_zit6_cmake/UserApp/Common/MotionContext.cpp`（setHomeOffset）
- `workspace_sim/src/uv_sim/uv_sim/mcu_control.py`（SIL 永远 armed / 心跳超时未实现）
- `workspace_auv/src/uv_bringup/launch/real_bringup.py`、`workspace_sim/src/uv_sim_bringup/launch/sim_bringup.py`（入口/参数）
- `workspace_auv/src/uv_task/launch/task_launch.py`（`debug_mode` launch 参数）
- `workspace_auv/src/uv_control/test/test_basic_motion_contract.py`（动作语义契约测试：axes 融合/抢占/
  velocity/STAY/打断收尾/非零原点）
- `workspace_auv/src/uv_task/test/{test_task_runner_validation.py,test_indicator_light.py}`（任务校验/取消语义/灯语测试）

**文档**

- `docs/interfaces/service_action_contract.md:§2/§5/§6/§7/§8`（动作/服务字段语义）
- `docs/interfaces/topic_contract.md:§3/§4/§5/§6/§7`（话题与缺口）
- `docs/interfaces/topic_rates.md:§0/§1/§2`（频率/QoS/B20）
- `docs/node_parameters.md:§task_runner 节点参数/§hw_manager 节点参数/§vision 节点参数`
- `docs/architecture/node_dependency.md:§3/§4`（启动顺序/失效影响面）
- `workspace_auv/docs/basic_motion_action.md:§6 种命令类型/§速度 / 推力 / STAY/§结果与反馈`
- `workspace_auv/docs/perception.md:§物体位置输出/§多实例数据关联`
- `workspace_auv/docs/debug_guide.md:§task_runner 支持的任务列表`（**已确认滞后，勿照抄**）
- `CLAUDE.md:### Action Server — basic_motion / ### task_runner`（速查，细节以代码为准）

---

## 12. 给计划书的「技能层」一段话结论（可直接摘）

> 控制栈已经提供了唯一、有契约测试覆盖的运动入口（`basic_motion` action，11 种命令，抢占/取消/
> 收尾语义完整；测试见 `workspace_auv/src/uv_control/test/test_basic_motion_contract.py`）和一个可复用的
> 确定性任务层（`task_runner`，44 个任务 + JSON 列表 + 3 个服务）。
> 但它是为「人写死任务列表」设计的：任务执行是**异步 fire-and-forget**、没有逐任务结果反馈、
> 没有并发保护、`align_to_class`/`approach_object` 没暴露、`/nav/navigate_to` 只规划不执行。
> 更重要的是**没有任何上层看门狗**：Agent 崩溃不会让船停，只要 `hw_manager` 心跳还在，MCU 就继续
> 执行最后一条 setpoint；唯一自动保护是心跳丢失 1 s 后的 MCU disarm（SIL 还没有）。
> 因此计划书应把「新增 `uv_agent` 统一技能 API + 独立安全监督器 + basic_motion hold/estop 服务 +
> 任务结果反馈 + 视觉技能」列为**与 LLM 决策层同等优先**的建设内容，而不是事后再补的「安全章节」。
