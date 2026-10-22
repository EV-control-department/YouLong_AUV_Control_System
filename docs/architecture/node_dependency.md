# 包依赖与启动顺序

> **当前阶段：只做软件在环（SIL）。** HIL/实机相关依赖保留在册但标 ⏸。
> 依赖事实取自各包 `package.xml` 与 `setup.py`（2026-09-16 核对），
> 由 `python3 scripts/check_docs_contract.py --check` 校验。

## 1. 包依赖图（package.xml 实测）

```
                      ┌──────────────┐   ┌──────────────────┐
                      │   uv_msgs    │   │ zit6_interfaces  │   （消息/服务定义，无依赖）
                      └──────┬───────┘   └────────┬─────────┘
                             │                    │
        ┌────────────────────┼────────────────────┼───────────────┐
        ▼                    ▼                    ▼               ▼
   uv_control           uv_nav              uv_task           uv_hm ⏸
        │                    │                    │               │
        └────────────────────┴─────────┬──────────┴───────────────┘
                                       ▼
                                  uv_bringup（实机预设，只 include 各包 launch）
                                       │
   uv_perception ──▶ uv_msgs           │        （uv_bringup 不引用任何仿真包：I6）
                                       ▼
   uv_sim_bringup ──▶ uv_bringup, uv_sim, uv_control, uv_hm, uv_nav, uv_perception,
   （仿真预设）        uv_task, uv_agent, stonefish_ros2
   uv_sim ──▶ stonefish_ros2, zit6_interfaces, uv_msgs
   stonefish_ros2 ──▶（tf2, pcl, image_transport, …）

   uv_mapping ──▶（rclpy, sensor_msgs, std_msgs, rosbag2_py, rosidl_runtime_py,
                   ament_index_python, numpy, scipy, yaml, matplotlib）
                  **不依赖任何工作区包**（也不被任何预设 include：见 §3）

   uv_agent ──▶ uv_msgs, zit6_interfaces（+ rclpy/std_msgs/std_srvs/sensor_msgs）
                （可选第 7 层，预设 enable_llm_agent:=false 默认不启动）
```

| 包 | 声明的依赖（package.xml，已剔除 ament/rosidl/test） | 工作区 |
|---|---|---|
| `uv_msgs` | `std_msgs`, `sensor_msgs`, `geometry_msgs`, `action_msgs`, `builtin_interfaces` | workspace_auv |
| `zit6_interfaces` | （无） | workspace_auv |
| `uv_control` | `rclpy`, `std_msgs`, `uv_msgs`, `zit6_interfaces` | workspace_auv |
| `uv_hm` ⏸ | `rclpy`, `std_msgs`, `sensor_msgs`, `nav_msgs`, `uv_msgs`, `zit6_interfaces` | workspace_auv |
| `uv_nav` | `rclpy`, `std_msgs`, `uv_msgs` | workspace_auv |
| `uv_perception` | `rclpy`, `std_msgs`, `sensor_msgs`, `uv_msgs`, `cv_bridge` | workspace_auv |
| `uv_task` | `rclpy`, `std_msgs`, `uv_msgs`, `zit6_interfaces` | workspace_auv |
| `uv_agent` | `rclpy`, `std_msgs`, `std_srvs`, `sensor_msgs`, `uv_msgs`, `zit6_interfaces`, `python3-requests`, `python3-yaml`, `python3-opencv`, `python3-numpy`, `cv_bridge` | workspace_auv |
| `uv_mapping` | `rclpy`, `ament_index_python`, `rosidl_runtime_py`, `sensor_msgs`, `sensor_msgs_py`, `std_msgs`, `rosbag2_py`, `python3-numpy`, `python3-scipy`, `python3-yaml`, `python3-matplotlib` | workspace_auv |
| `uv_bringup` | `uv_hm`, `uv_control`, `uv_perception`, `uv_nav`, `uv_task`, `uv_agent`, `ros2launch` | workspace_auv |
| `uv_sim` | `rclpy`, `sensor_msgs`, `nav_msgs`, `std_msgs`, `cv_bridge`, `stonefish_ros2`, `zit6_interfaces`, `uv_msgs`, `python3-numpy`, `python3-yaml` | workspace_sim |
| `uv_sim_bringup` | `uv_bringup`, `uv_control`, `uv_hm`, `uv_nav`, `uv_perception`, `uv_task`, `uv_agent`, `uv_sim`, `stonefish_ros2`, `ros2launch` | workspace_sim |
| `stonefish_ros2` | `rclcpp`, `std_srvs`, `geometry_msgs`, `nav_msgs`, `visualization_msgs`, `sensor_msgs`, `pcl`, `pcl_conversions`, `image_transport`, `tf2`, `tf2_ros`, `ros2launch` | workspace_sim |

**构建顺序由 colcon 按依赖自动推导**：`uv_msgs`/`zit6_interfaces`（ament_cmake）先构建，
其余 ament_python 依次；`workspace_sim` 是 overlay，**必须先 source `workspace_auv/install/setup.bash`**。

## 2. 依赖缺口（实测，均为 manifest 层缺失）

| # | 缺口 | 影响 | 豁免 |
|---|---|---|---|
| ~~D1~~ | ~~`uv_bringup` 的 launch 引用 `stonefish_ros2` 与 `uv_sim`，但 `package.xml` 未声明~~ | — | ✅ **T4 已修**：仿真预设迁到 `uv_sim_bringup`，并在其 `package.xml` 里声明了全部引用；`uv_bringup` 现在不引用任何仿真包（`launch-targets` + `launch-refs` 检查把关）。**注意此行已无「已知」标记**：若缺口复发，校验会直接失败 |
| D2 | `uv_perception` 代码 import `cv2`、`numpy`、`ultralytics`，`package.xml` 只声明了 `cv_bridge` | 缺 `python3-opencv`/`python3-numpy`/`ultralytics`；`rosdep install` 装不全 | **已知**（补 `<exec_depend>` 即可） |
| D3 | ~~`uv_sim` 代码 import `yaml`、`cv2`（经 `cv_bridge` 间接）、`numpy`，`package.xml` 均未声明~~ | — | ✅ **T5 已修**：`uv_sim/package.xml` 补了 `python3-numpy`、`python3-yaml`、`uv_msgs`；`import cv2` 本身是多余的（拼接只用 `cv_bridge` + `numpy.hstack`），已随单体删除。**此行已无「已知」标记**：若缺口复发，校验会直接失败 |
| D4 | `uv_task` 代码 import `numpy`、`cv2`，未声明 | 同 D2 | **已知**（补 `<exec_depend>`） |
| D5 | `uv_agent` 代码 import `cv2`（`camera.py` 的 MJPEG 解码/缩放）；manifest 已声明 rosdep 键 `python3-opencv`，但校验器按模块名 `cv2` 比对 | 仅影响校验器识别，不影响实际运行（本机 opencv 已装） | **已知**（`python3-opencv` 已声明；校验器若支持 rosdep 映射即可删） |

> D2–D5 是**登记**，不是本轮修复项：随各包 `package.xml` 的 `<exec_depend>` 补齐即可。
> `check_docs_contract.py --check` 会把这些报成"未声明的依赖"，**只有带「已知」标记的行才豁免**
> （见 §5 的豁免机制），所以 D1 修掉之后就没有豁免行了。

## 3. SIL 启动顺序与就绪判据

`sim_bringup.py`（包 `uv_sim_bringup`）**不做分阶段延迟**（实测无 `TimerAction`），所有节点同时起，
各自靠"等数据"自然对齐：

| 顺序 | 节点 | 依赖谁 | 就绪判据（代码事实） |
|---|---|---|---|
| 1 | `stonefish_simulator` | 场景文件、mesh、GPU/X | 打印 `Ready for running...`；随后开始发 `/auv/*` 与 `/sim/*_cam/*` |
| 2 | `odom_sim` / `imu_sim` / `dvl_sim` / `pressure_sim` | Stonefish 的 `/auv/*` | 收到即转发；不缓存、不改时间戳 |
| 3 | `nav_sim` | `/sim/sensor/{odom,imu}` | SIL：60 Hz 定时器发 pos(30)/vel(60)；HIL：每个 odom 样本发一次 `sim/nav` |
| 4 | `mcu_sim` | `/sim/sensor/{odom,imu}` + `/zit6/cmd/setpoint` | 收到位姿前不发推力（`current_pose_ready`）；状态按 60 Hz tick 门控（status 10 / thr 30） |
| 5 | `basic_motion` | `/zit6/state/{pos,vel,status}` | 收到状态后开始更新 `self.pose`；**未收到时会话仍启动**，动作会因拿不到位姿而失败/超时 |
| 6 | `vision`（`enable_ai`） | `sim_mode:=true` 时订阅 `/auv/*_cam/stitched` | 采不到图会按退避重试（`read_failures` 指数退避，上限 0.5 s），不阻塞其它节点 |
| 7 | `position`（`enable_ai`） | `/perception/detection/*` + `/basic_motion/pose_info` | **两者都有**才会产出 `/perception/objects`；缺位姿时静默不出结果 |
| 8 | `navigator`（`enable_nav`） | `/basic_motion/pose_info` | `navigate_to` 在收到第一个位姿前**拒绝**并提示 `no pose yet on /basic_motion/pose_info` |
| 9 | `task_runner`（`enable_task`） | BasicMotion action server | `main()` 里等 action server 最多 15 s；随后按 `debug_mode` 决定是否自动跑 `config/tasks.json`（**非 debug 模式启动即跑**） |
| — | `camera_relay` | Stonefish 的 `/sim/*_cam/*` | 无输入也能起（100 Hz 定时器空转），有图才开始拼接 |
| — | `laser_sim` | Stonefish 的 `/auv/laser_scan` | 无输入也能起；收到扫描就发一帧 `/sim/sensor/laser_points`（未命中的射线直接丢弃） |
| — | `laser_map`（`uv_mapping`，**不在任何预设里**，用手起） | `/sim/sensor/laser_points` + `/zit6/state/pos` | 无位姿时仍计数并告警；`live` 模式要求位姿与条纹时间戳之差 ≤ `max_pose_gap`（超了就不放进地图）。默认 `monitor` 只打印记录期 QA，不发布任何话题 |
| — | `hw_manager` ⏸ | 真实 MCU（`/zit6/state/zithbt`） | SIL 不启动（`sim_bringup` 不含它）；HIL/REAL 经 `uv_hm/hm_launch.py` 启动，心跳超时进 `DEGRADED` |
| — | `agent`（`uv_agent`，仅 `enable_llm_agent:=true`） | `/basic_motion/pose_info` + `/skill/execute` server | 启动即等"位姿新鲜 + `skill_server` 就绪"（`startup_timeout_s`，默认 30 s，超时 mission 记 `startup timeout`）；`auto_start:=true` 且 `mission` 非空才开决策循环。**不直接控船**：动作只经 `/skill/execute` |
| — | `skill_server`（`uv_agent`，仅 `enable_llm_agent:=true`） | `basic_motion` action server + `/basic_motion/pose_info` | 运动技能要求三者同时成立：`actuation_enabled` 为真、odom 原点已设（`start` 技能成功后才 `origin_valid=True`）、位姿年龄 ≤ `pose_max_age_s`；否则 `rejected`/`not_ready` |
| — | `agent_supervisor`（`uv_agent`，仅 `enable_llm_agent:=true`） | `/agent/heartbeat` + `/basic_motion/{hold,estop,clear_estop}` + `/task/stop` | 从没见过 agent 心跳时不动；`/agent/heartbeat` 老化 > `heartbeat_timeout_s` 才触发一次 FAILSAFE（hold → estop → task stop），然后锁存到 `/agent/resume` |

**`basic_motion` 是单点**：它是唯一动作入口，也是唯一的 `PoseInfo` 发布者。
它没起来 ⇒ `position`/`navigator`/`task_runner` 全部拿不到位姿。
**`nav_sim` 是 SIL 的状态单点**：它没起来 ⇒ `basic_motion` 拿不到位姿（`mcu_sim` 也收不到
`/sim/sensor/*`，但 PID 会先在 `current_pose_ready` 上停住，不会乱发推力）。

## 4. 失效影响面（SIL）

| 挂掉的节点 | 直接后果 | 还能验证什么 |
|---|---|---|
| `stonefish_simulator` | 没有 `/auv/*`，转发层无输入 | 无（除静态检查） |
| `odom_sim` / `imu_sim` | 没有 `/sim/sensor/{odom,imu}` ⇒ `nav_sim` 与 `mcu_sim` 都失去输入，位姿与推力一起停 | 相机链路、`dvl_sim`/`pressure_sim` 的转发 |
| `dvl_sim` | 没有 `/sim/sensor/dvl`（当前无消费者） | 其余全部 |
| `pressure_sim` | 没有 `/sim/sensor/pressure`（当前无消费者） | 其余全部 |
| `nav_sim` | 无 `/zit6/state/{pos,vel}`，`basic_motion` 拿不到位姿；HIL 下无 `sim/nav` 注入 | `dvl_sim` 转发、相机链路、静态检查 |
| `mcu_sim` | 无 `/auv/thrusters_cmd`、无 `/zit6/state/{status,thr,zithbt}`、无参数服务 | `nav_sim` 的状态话题仍可观测（但没人被驱动） |
| `camera_relay` | 无 `/auv/*_cam/*` ⇒ `vision`（`sim_mode`）采不到图 | 控制闭环、导航（无目标时） |
| `laser_sim` | 无 `/sim/sensor/laser_points` ⇒ `laser_map` 收不到数据（也只是它自己的 QA 停摆）；控制/感知链路完全不受影响 | 其余全部 |
| `laser_map` | 无 `/mapping/bathymetry`（仅 `live` 模式有）；`monitor` 模式下它挂掉对整栈零影响 | 其余全部（建图是旁路，不在控制回路里） |
| `basic_motion` | `position`/`navigator`/`task_runner` 全部失能；`/zit6/cmd/setpoint` 无发布者 | `vision` 仍能发检测（`/perception/detection/*` 照常） |
| `vision` | 无检测 ⇒ `position` 无输入 ⇒ 无 `/perception/objects` | 控制闭环、导航（无目标时） |
| `position` | 无 `/perception/objects` ⇒ `navigator`/`task_runner` 的物体相关任务失能 | 控制闭环、巡线（`line_follower` 直接订阅检测） |
| `navigator` | 无 `/nav/path`；`task_runner` 的 `navigate` 任务失败 | 其余动作 |
| `task_runner` | 无 `/task/status`；竞争任务不执行；`/task/execute` 无服务端 | 手动发动作 |
| `agent`（可选栈） | 无 `/agent/heartbeat` ⇒ `agent_supervisor` 在 `heartbeat_timeout_s` 后 FAILSAFE（hold/estop/task stop，**船会停**）；mission 不推进 | 手动动作、感知、导航全部不受影响（agent 不在控制回路里） |
| `skill_server`（可选栈） | `/skill/execute` 无服务端 ⇒ agent 的每个运动技能超时失败（agent 连续 2 次失败会调 `hold`，3 次停止 mission）；**手动** `basic_motion` 不受影响 | 手动动作、感知、导航 |
| `agent_supervisor`（可选栈） | 失去第二道防线（`hw_manager`→MCU 的第一道仍在）；agent 心跳照发 | 全部（它只订阅/调用别人） |

## 5. 校验机制与豁免

`scripts/check_docs_contract.py --check` 会做八类比对（参数/launch 参数/节点/话题/依赖/README
+ 两类 launch 一致性），其中"launch 引用 vs manifest 声明"就是把 §2 的 D1–D4 变成可发现项。
**已知缺口不应让校验永远红**，因此约定：

- 缺口写在**本文件 §2 的表格**里，表格带 `豁免` 列（值为 `已知` 即跳过失败）；
- 新增缺口必须先登记再豁免，否则 `--check` 失败；
- 修复后把 `已知` 改成 `已修`（或删行），校验自动要求它真的不再出现。
