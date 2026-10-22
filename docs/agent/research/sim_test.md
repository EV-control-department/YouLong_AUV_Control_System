# 仿真接入 / 测试 / 可观测性与 Agent 开发验证工作流（调研）

> 任务：共享任务板 `task-4`（调研小队，只读源码）。调研日期：2026-10-20。
> 目的：为「AUV 相机视觉 + 技能调用 LLM Agent（暂定新包 `uv_agent`）」计划书提供**可引用的事实基线**：
> 仿真怎么起、哪些场景能闭环、离线回放/评测有什么、GUI 与视频流、新包如何合规接入、测试体系、推荐验证工作流。
>
> **标注约定**（全文）：
> - 【代码事实】= 读源码/`.scn`/launch 得到，可复核；
> - 【实测】= 本次调研或仓库已入库快照/devlog 的**运行结果**（注明日期/模式）；
> - 【文档说法】= 文档里写了但本次未运行验证，可能与代码有滞后；
> - 【未验证】/【推测】= 没有证据或无法在本沙箱验证，写进计划书时要保留这个标签。
>
> 关于本文件本身的契约：按任务分工本文件是本次**唯一允许写入**的文件，
> 因此**没有**同步 `docs/README.md` 索引。`scripts/check_docs_contract.py --check` 的
> `readme` 检查要求 `docs/**/*.md` 都被 `docs/README.md` 提到 —— 本文件入库后该检查会失败一条，
> **登记留给汇总/集成人**（见 §9 缺口 G1）。

---

## 0. 结论先行（给计划书直接用的 12 条）

1. **唯一 SIL 入口**是 `ros2 launch uv_sim_bringup sim_bringup.py`（`workspace_sim`），
   引擎 + `uv_sim` 8 节点 + 上层 5 个包按 `enable_*` 编排；实机唯一入口是
   `ros2 launch uv_bringup real_bringup.py`（`workspace_auv`）【代码事实】。
2. **无头（console）模式能跑物理/控制/线激光，但没有任何相机图像**：console 引擎拒绝含
   `<sensor type="camera">` 的场景，需要先用
   `workspace_sim/tools/strip_vision_sensors.py` 生成去相机场景副本
   （`*_headless.scn` 是 **gitignore 的生成物**，干净检出没有）【代码事实/文档说法】。
3. 本沙箱**无 GPU、无相机链路**：`/dev/dri` 与 `/dev/nvidia*` 不存在、`nvidia-smi` 无法与驱动通信
   【实测】。因此「agent 看真实图像→决策」的闭环**必须去有 GPU 的机器**；
   本机能做的是离线单测、文档契约、无头 SIL 控制闭环、以及在**已录好的 bag** 上做离线回放评测。
4. **最合适的默认闭环场景是 `wuurc_murc_2026_auv.scn`**（`sim_bringup` 的默认 `scenario_desc`）：
   它 include `xunyun_fixed.scn`（XUNYUN + 4 路相机 + 线激光），场内含起点框、三块地面箭头、
   ArUco 墙标、主流水管 + 污染/泄漏标记、三个彩色 sector 框、任务采集框、golf ball 信标、basket
   【代码事实（.scn）】。**次选** `sauvc_2026_finals.scn`（导航门红/绿柱、橙色 flare、目标 mat、红蓝桶、
   RGB 浮标、RGB golf ball），同样 include XUNYUN【代码事实（.scn）】。
5. 场景里**没有机器可读的类别/真值标注**：物体语义只存在于 `<static name=...>`、`look`/`texture`
   与注释里；YOLO 类别 ID 在 `position.py:CLASS_NAMES`（0 arrow … 8 yellow_sector）
   【代码事实】。agent 的评测真值要么用 YOLO 检测结果，要么自己解析 `.scn`（建议写小工具，未实现）。
6. **离线回放基础设施只有「先例」，没有现成的 agent 评测器**：当前树没有 bag、没有 episode 工具；
   `workspace_auv/uv_recordings/` 是空目录（且不被 git 跟踪）【实测/代码事实】。
   可复用的先例是 `uv_mapping/replay.py`（`rosbag2_py` + mcap → `metrics.json`）与
   `test_replay.py`（测试里真写/读 mcap）；**另一分支**曾有完整 `uv_record` 录制/回放“session”栈
   （raw JPEG + go2rtc + mcap + recover/player），当前主线没有【git 历史】。
7. **GUI 不是远程监控器**：`visualization/auv_visualizer.py` 是栈外 PySide6 程序，
   订阅 `PoseInfo`/`/perception/objects`/`/task/status`/`/sim/sensor/laser_points`/
   `/perception/annotated/*`，并**向 `/zit6/cmd/setpoint` 发机体推力遥控**；
   它的 4 路标注图面板**当前没有发布者**（缺口 B5）。相机画面走 `vision` 的
   go2rtc（`1984`）/本地 MJPEG（`8090`），仓库里 go2rtc 二进制**未下载**（只有下载脚本）【代码事实/实测】。
8. **新包接入是“契约先行”的**：节点定义归 `uv_agent` 自己的 `launch/agent_launch.py`，
   `sim_bringup.py`/`real_bringup.py` 只 `include(...)` + `when=enable_*`；
   新增话题必须同时改 `docs/interfaces/topic_contract.md` **和**
   `workspace_sim/src/uv_sim/test/test_node_split.py:EXPECTED_ADDED_ENDPOINTS`
   （该测试扫描**整棵源码树**，新包加话题必红）【代码事实】。
9. **命名撞车警告**：`real_bringup.py` 已有 `enable_agent`（= micro-ROS agent），
   `hil_bringup.py`/`hm_launch.py` 也有；`uv_agent` 建议用 `enable_llm_agent` 之类的**新**开关，
   不要复用 `enable_agent`【代码事实】。
10. **现有测试体系 4 套 347 例**（uv_sim 171 / uv_control 37 / uv_task 48 / uv_mapping 91），
    本沙箱实测 **347 passed**（需把 `ROS_HOME`/`ROS_LOG_DIR` 指到可写目录）；`check_docs_contract.py --check`
    实测通过（51 参数 / 16 入口 / 78 话题端点 / 12 包）【实测】。agent 至少要补：纯函数单测、
    mock ROS 节点测试、launch/文档契约（自动覆盖）、以及一条**bag 回放端到端**。
11. **推荐接入点**：`uv_agent`（ament_python，放 `workspace_auv/src/`）→ 节点 `agent`，
    观测 `/auv/{front,down}_cam/stitched` + `/basic_motion/pose_info`（可选 `/perception/*`），
    动作只走 `/basic_motion` Action（**绝不直接写 `/zit6/cmd/setpoint`**），技能可选走
    `/task/exec`（`debug_mode:=true` 才可用、异步、返回 `Executing task`）；默认
    `actuation_enabled:=false`（影子模式）最安全【代码事实 + 设计建议】。
12. **推荐最小验证路径**：`L0` 文档/单测（无 ROS）→ `L1` 无头 SIL 控制闭环（mocked 图像 + 真实
    运动/位姿）→ `L2` 已录 bag 离线回放（shadow 决策评测）→ `L3` GPU SIL 相机闭环 → `L4` 实机
    （`deploy.sh` + `real_bringup`）；每步命令/判据见 §8。

---

## 1. 仿真入口怎么起

### 1.1 入口全景（T4 起的编排规则）

| 入口 | 工作区 | 模式 | 启动内容 | 关键 launch 参数 |
|---|---|---|---|---|
| `uv_sim_bringup/launch/sim_bringup.py` | workspace_sim | **SIL（验收路径）** | 引擎 + `uv_sim`（8 节点）+ control + perception + 可选 nav/task | `scenario_desc`、`headless`、`simulation_rate`、`window_res_*`、`rendering_quality`、`enable_mcu/motion/ai/nav/task`、`debug_mode`、`laser_attenuation_c` |
| `uv_sim_bringup/launch/hil_bringup.py` | workspace_sim | HIL ⏸ | 同 SIL，`hil_mode:=true` + `uv_hm` | 同 SIL + `enable_agent`、`serial_dev`、`serial_baud` |
| `uv_bringup/launch/real_bringup.py` | workspace_auv | REAL ⏸ | `uv_hm` + control + perception + 可选 nav/task | `enable_agent`（=micro-ROS agent）、`enable_motion/ai/nav/task` |
| `uv_sim/launch/bridge_launch.py` | workspace_sim | SIL/HIL | SIL 8 节点 / HIL 6 节点 | `hil_mode`、`pid_config_file`、`laser_attenuation_c` |
| `stonefish_ros2/launch/stonefish_simulator{,_nogpu}.launch.py` | workspace_sim | SIL/HIL | 引擎本身（被 include，不重定义） | GPU 6 参 / console 3 参 |

证据：`docs/interfaces/launch_entries.md`；`workspace_sim/src/uv_sim_bringup/launch/sim_bringup.py:generate_launch_description`；
`workspace_sim/src/uv_sim/launch/bridge_launch.py:generate_launch_description`；
`workspace_auv/src/uv_bringup/launch/real_bringup.py:generate_launch_description`。

**编排规则（硬规则，代码与测试强制）**：

1. **节点定义归各包**：系统预设里不出现 `Node(...)`，只有 `include(...)` + `condition`
   （`workspace_auv/src/uv_bringup/uv_bringup/launch_common.py:arg/include`；
   `docs/interfaces/launch_entries.md` §3；`test_launch_contract.py`）。
2. **`enable_*` 门控只在预设**：包级 launch 不自带同名开关，避免“起不起”有两个作者
   （`launch_common.py:include` 的 docstring 明说）。
3. **引擎参数由预设透传**：`uv_sim_bringup/uv_sim_bringup/stonefish_common.py:engine` 按 `headless`
   选 console/GPU 引擎自带的 launch。
4. **`workspace_auv` 不含任何仿真依赖（不变式 I6）**：
   `workspace_sim/src/uv_sim/test/test_launch_contract.py:test_workspace_auv_has_no_simulation_dependencies`
   用 AST 扫描 `workspace_auv/src/**/*.py`，出现 `import uv_sim`/`Node(package='uv_sim')`/
   `get_package_share_directory('uv_sim')` 等即失败。**`uv_agent` 放 workspace_auv ⇒ 不能 import 仿真包**。

### 1.2 launch 参数（以源码为准，默认值已与 `docs/node_parameters.md` 对拍）

`sim_bringup.py`（`arg()` 声明，13 个）：

| 参数 | 默认 | 作用 | 备注 |
|---|---|---|---|
| `scenario_desc` | `wuurc_murc_2026_auv.scn` | 场景文件名（`Data/` 内，或绝对路径） | 默认含相机 ⇒ console 模式不能直接用 |
| `headless` | `false` | `true`=console 引擎（无窗口、**无相机图像**） | console 拒绝含相机的场景 |
| `simulation_rate` | `100.0` | 物理步进率 | **必须 >0**；`0` 会让仿真循环停住、什么话题都不发 |
| `window_res_x/y`、`rendering_quality` | 2560/1440/high | 仅 GPU 模式 | 引擎启动参数 |
| `enable_mcu` | `true` | include `uv_sim/bridge_launch.py`（8 节点） | 关掉=只有引擎 |
| `enable_motion` | `true` | include `uv_control/control_launch.py`（`basic_motion`） | 运动唯一入口 |
| `enable_ai` | `true` | include `uv_perception/perception_launch.py`（`vision`+`position`，`sim_mode:=true`） | headless 验收建议 `false` |
| `enable_nav` | `false` | `navigator` | 需要 `basic_motion` + START 才有位姿 |
| `enable_task` | `false` | `task_runner` | **非 debug 启动即自动跑 `tasks.json`** |
| `debug_mode` | `false` | 转发给 `task_launch.py`：开 `/task/exec`（按名跑单条任务） | 只在 `enable_task:=true` 时有意义 |
| `laser_attenuation_c` | `0.0` | 线激光水体衰减 [1/m]，透传 `laser_sim` | 0=关闭，0.2=沿岸 ≈4m，0.5=浑水 ≈2.2m |

`bridge_launch.py`：`hil_mode`（唯一 SIL/HIL 旋钮，`false` 起 8 节点 / `true` 起 6 节点）、
`pid_config_file`（空=包内 `config/sim_pid.yaml`）、`laser_attenuation_c`。
**不要给 `bridge_launch` 加第二个“模式”开关**——`test_node_split.py` 把
`hil_mode`/`pid_config_file` 钉死为模式参数，新增非模式参数要显式登记（`NON_MODE_LAUNCH_ARGUMENTS`）。

`perception_launch.py`：`sim_mode`、`model_path`、`enable_gortc`（headless 验收设 `false`）。
`task_launch.py`：`debug_mode`。`map_launch.py`（`uv_mapping`，**不在任何预设里**）：`map_mode`/`map_leaf_size`/`output_dir`。

### 1.3 启动顺序与就绪判据（无阶段延迟，靠“等数据”对齐）

`sim_bringup.py` **不做分阶段延迟**（无 `TimerAction`）【代码事实，已 grep】；所有节点同时启动，
各自等输入。就绪判据（`docs/architecture/node_dependency.md` §3 的代码事实汇总）：

| 顺序 | 节点 | 依赖 | 就绪判据 |
|---|---|---|---|
| 1 | `stonefish_simulator(_nogpu)` | 场景/mesh/（GPU 模式需 GL） | 打印 `Ready for running...`，开始发 `/auv/*`（GPU 还发 `/sim/*_cam/*`） |
| 2 | `odom_sim`/`imu_sim`/`dvl_sim`/`pressure_sim` | `/auv/*` | 收到即转发，不缓存、不改时间戳 |
| 3 | `nav_sim` | `/sim/sensor/{odom,imu}` | SIL：60 Hz 定时器发 pos(30)/vel(60) |
| 4 | `mcu_sim` | `/sim/sensor/*` + `/zit6/cmd/setpoint` | 收到位姿前不发推力（`current_pose_ready`） |
| 5 | `basic_motion` | `/zit6/state/{pos,vel,status}` | 收状态后更新位姿；**没状态也会启动**，动作会失败/超时 |
| 6 | `vision`（`enable_ai`） | `/auv/*_cam/stitched` | 采不到图按退避重试，不阻塞别人 |
| 7 | `position`（`enable_ai`） | `/perception/detection/*` + `/basic_motion/pose_info` | 两者都有才出 `/perception/objects` |
| 8 | `navigator`（`enable_nav`） | `/basic_motion/pose_info` | 没位姿时 `navigate_to` **拒绝规划**（响应里看不到原因，只在日志） |
| 9 | `task_runner`（`enable_task`） | `/basic_motion` action server | 等 server ≤15 s；非 debug 模式随即自动跑任务列表 |
| — | `camera_relay` | `/sim/*_cam/*` | 无输入也能起（100 Hz 定时器空转） |
| — | `laser_sim` | `/auv/laser_scan` | console 也能跑（纯 CPU 射线求交） |

**给 agent 的实际就绪判据**（计划书建议，当前代码没有现成门控；roadmap 的 O5“就绪门控”仍是开放项）：

- 观测侧：`ros2 topic hz /auv/front_cam/stitched` 有数（GPU）且 `/basic_motion/pose_info` 有数；
- 动作侧：`ros2 action list` 有 `/basic_motion` 且 `ros2 action info` 显示 server；
- 安全侧：`/zit6/state/pos` 30 Hz 有数、`/zit6/state/status` 有数；
- **未验证**：现有代码没有“等所有依赖就绪再放行 agent”的机制，建议 agent 自己实现
  `startup_timeout` + 缺输入即 `idle`（不要假设启动顺序）。

### 1.4 GPU / headless 的能力差（本沙箱限制，必须写进计划书）

| 能力 | GPU SIL | console(headless) | 本沙箱 |
|---|---|---|---|
| 物理 + PID + 运动 | ✅ | ✅ | ✅（但本次按任务要求**未启动**仿真） |
| `/auv/*` 传感器 | ✅ | ✅（除相机） | ✅ |
| 4 路相机图像 `/sim/*_cam/*`、`/auv/*_cam/*` | ✅ | ❌（引擎拒绝含相机场景） | ❌ |
| `vision`/`position` 出检测 | ✅（需 `.pt` + ultralytics） | ❌（无图） | ❌ |
| 线激光 `/sim/sensor/laser_points` | ✅ | ✅（CPU 射线） | ✅ |
| `camera_relay` 拼接 | ✅（有输入才出图） | 起得来但无数据 | ❌ |
| go2rtc 视频流 | ✅（需二进制；**仓库未带**） | 可起但无图 | ❌ |

本沙箱实测证据：`/dev/dri` 不存在、`/dev/nvidia*` 不存在、`nvidia-smi` 报
“couldn't communicate with the NVIDIA driver”；`DISPLAY=:1` 存在但**不能**证明 OpenGL 可用。
【实测，2026-10-20】。另：`ultralytics`/`torch`/`cv2`/`cv_bridge`/`PySide6` 均已安装，
模型权重在本机 `workspace_auv/src/datas/WUURC2026_sim_719.pt` 与 `WUURC2026simSegment.pt`
（`*.pt` 被 gitignore，**干净检出没有权重**）【实测】。

> ⚠️ console 场景的生成是**必需前置**：`canyon_vision_dvl_headless.scn`、
> `xunyun_fixed_headless.scn` 等 `*_headless/_down_only/_one_cam.scn` 都在 `.gitignore`
> （`.gitignore` 的 “Generated debug scene variants” 段）。命令：
> `python3 workspace_sim/tools/strip_vision_sensors.py <源场景> <目标场景> [--retarget 旧include=新include] [--keep-camera down_cam]`
> （`workspace_sim/tools/strip_vision_sensors.py:strip_camera_sensors/main`）。
> 世界场景是两层的：`xunyun_fixed.scn` 是**载具**（相机在载具里），世界场景用
> `<include file="xunyun_fixed.scn">` 引用它 ⇒ 要生成**两个**文件并 `--retarget`。

### 1.5 环境准备（本沙箱实测有效的命令形态）

```bash
# 本沙箱的坑：环境里预置了另一个 checkout（/home/origin/AUV2026）的 ROS overlay。
# 先清掉残留，再 source 本仓库两层 overlay，否则 ros2 pkg list 会混入旧包。
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/jazzy/setup.bash
source workspace_auv/install/setup.bash
source workspace_sim/install/setup.bash

# 本沙箱 $HOME/.ros 只读：rclpy 初始化会因写日志失败而抛异常。
# 官方 .gitignore 里也登记了 /.ros_tmp/ 这个“HOME 不可写”的用法。
export ROS_HOME=/tmp/dsh_ros_home ROS_LOG_DIR=/tmp/dsh_ros_home/log
```

构建提醒（T5/devlog 已记录）：`colcon build`（不带 `--symlink-install`）会把包**拷贝**进
`install/`，源码改动不再即时生效；Python 改动调试期建议 `--symlink-install`。
msg/srv/action 与 C++ 必须重新 build。**本次调研未执行任何 build 或 launch。**

---

## 2. 场景清单：哪些场景适合 agent 闭环调试

### 2.1 场景文件全景（`workspace_sim/src/stonefish_ros2/Data/`）

**git 跟踪的 15 个 `.scn`**；另有 6 个 gitignore 的生成变体在本机存在（干净检出不保证有）。

| 场景 | 载具 / 相机 | 世界内容 | 对 agent 的用途 | 备注 |
|---|---|---|---|---|
| **`wuurc_murc_2026_auv.scn`**（`sim_bringup` 默认） | include `xunyun_fixed.scn`：XUNYUN + 前视双目 20 Hz 1280×960 + 下视双目 30 Hz 1920×1080 + 线激光 | WUURC/MURC 2026 任务场：起点框+红圆、3 块地面箭头、西墙 ArUco 标、主流水管+污染/泄漏标记、黄/绿/红三 sector 框（含黑色 code 条）、任务采集框、白 golf ball 信标、basket | **首选**：有“看标识/箭头→决策→运动”的任务结构 | 池深 2.0 m；AUV 起始 `(10.5,-2.8,0.1)`、yaw=90°（朝东）；物体多在池底 z≈1.87~1.99 |
| **`sauvc_2026_finals.scn`** | include `xunyun_fixed.scn`（`robot_name` 写作 GIRONA500，但话题名不依赖它） | SAUVC finals：起点框、导航门（左红右绿柱）、橙色 flare、目标 mat、红/蓝桶、红黄蓝浮标/golf ball | **次选**：经典 SAUVC 视觉任务 | AUV 起始 `(0.70,0,0.50)`；导航门在 x=16。**2026-10-20 GPU 实测**：include 漏传 `robot_orientation` 会解析失败，补上后加载成功；agent mock 已过导航门（本仓库 `mvp_status.md` §2.7） |
| `canyon_vision_dvl.scn` | include `xunyun_fixed.scn` | 30×30 m 峡谷地形（`canyon.obj`），**无任务物体** | 视觉/里程计/线激光建图；**不是**任务语义场景 | AUV 起始 `(5.5,-9.5,6.2)`；头注释里有旧入口命令（已过时，勿照抄） |
| `underwater_xunyun.scn` | include `xunyun_fixed.scn` | 海底平面 + 1 个黄色浮球 + 缆绳 | 动力学/控制/相机基础 | 起始 `(0,0,0)` |
| `sauvc_pool.scn` | include `girona500auv_full.scn`（GIRONA500） | SAUVC 训练场：起点/资格门/导航门/flares/桶 | 仅在“用 Girona 载具”时 | 相机话题同名可接 `camera_relay`，但外参/分辨率与 XUNYUN 不同 |
| `sauvc_2026_qualification.scn` | GIRONA500 | 资格赛：起点区+资格门 | 同上 | |
| `sauvc_2026_finals_with girona.scn` | GIRONA500 | finals 场 | 同上 | 文件名含空格，命令行要引号 |
| `underwater_test.scn` / `console_test.scn` / `simple.scn` | Girona/无 | 简单物理测试（管、多物体、箱） | 引擎/物理冒烟，不适合 agent | |
| `xunyun_fixed.scn` | XUNYUN 载具本体（4 相机 + 线激光 + 传感器） | **无世界物体** | 不是“场景”，只作为 include 的载具 | 被 A1-5 的 4 个场景 include |
| `xunyun.scn` | 旧 XUNYUN（无相机） | 无 | 历史 | 新场景应 include `xunyun_fixed.scn` |
| `girona500auv_full.scn`、`girona500auv_full copy.scn`、`girona500auv_console.scn` | GIRONA500（4 相机） | 载具本体 | 仅在 Girona 场景使用 | |
| 生成物（gitignored）：`canyon_vision_dvl_headless.scn`、`canyon_down_only.scn`、`canyon_one_cam.scn`、`xunyun_fixed_headless.scn`、`xunyun_down_only.scn`、`xunyun_one_cam.scn` | 去相机/减相机变体 | 同源场景 | **console 模式必须用 `*_headless`** | 用 `strip_vision_sensors.py` 重新生成 |

【代码事实：逐文件读 `.scn` 的 `<include>`/`<sensor>`/`<static>`；`docs/roadmap.md` A1-5 说含
`xunyun_fixed.scn` 的 4 个场景：`canyon_*` 与 `sauvc_2026_finals` 已在 GPU 有头模式运行时加载验证（2026-10-20）；`wuurc_murc_2026_auv` 仍未验证。

### 2.2 场景里“物体类别/位置”怎么定义

- **位置**：`<static name=... type="box|cylinder|sphere|model">` 的
  `<world_transform rpy="..." xyz="..."/>`，世界系即 **NED**（x=北、y=东、z=下，z=0 水面，正 z 更深）
  【代码事实；`workspace_sim/stonefish_notes.md` §2】。`<include file="xunyun_fixed.scn">` 用
  `<arg name="robot_position" value="x y z">` 定位载具。
- **语义**：**没有** category/class 字段。语义藏在 `name`（如 `YellowSectorCodeA`、
  `PipelineMarkerLeak01`、`ArrowTaskToArUcoHeadShaft`）与 `look`/`texture`
  （如 `yellow_marker` → `yellow_triangle.png`、`aruco_tag` → `aruco_4x4_id4.png`、
  `OIP_floor_tiled.png`）【代码事实】。`.scn` 的 `<look>` 定义见
  `wuurc_murc_2026_auv.scn` 的 `<looks>`，材质/摩擦在 `<materials>`。
- **检测类别 ID**：YOLO 模型决定，映射写在
  `workspace_auv/src/uv_perception/uv_perception/position.py:CLASS_NAMES`：
  `0 arrow / 1 basket / 2 green_sector / 3 pipe / 4 red_sector / 5 square / 6 start / 7 triangle / 8 yellow_sector`；
  多实例类别 `MULTI_INSTANCE_CLASSES={0,7,5}`（arrow/triangle/square）。`vision` 另发
  `/perception/aruco/ids`（ArUco 不是 YOLO 类别）【代码事实】。**场景 XML 与 class_id 之间没有自动化绑定**。
- **真值来源（给评分用）**：引擎不把物体列表发到 ROS。可选：
  ① `/auv/odometry`（引擎真值位姿，30 Hz，带 header）；
  ② 解析 `.scn` 的 static + world_transform 得到物体中心（**工具未实现，建议新增 `tools/scene_ground_truth.py`**）；
  ③ 只用“任务成功”判据（是否到达门/是否识别到指定类别），不追求 3D 真值。
- **传感器真值**：`/auv/odometry` 的 pose 是 NED 世界系、twist 是机体系
  （`workspace_sim/stonefish_notes.md` §8 “pose 跟 header、twist 跟 child”）；
  **`/tf` 在仿真里没有数据**（B18，场景未开 `<ros_base_link_transform>`）⇒ agent 不要依赖 TF。

### 2.3 “agent 看相机 → 决策 → 运动”闭环：最小场景 + 最小启动集合

**最小场景（二选一）**：

- **A. 零改场景（推荐先做）**：直接用 `wuurc_murc_2026_auv.scn`。任务语义最全；AUV 从水面出发，
  先下潜到池底视线再决策。控制变量靠“只评估一个子任务”（例如“找黄色 sector 并朝它移动”）。
- **B. 受控最小场景（建议第二步）**：新建一个 **git 跟踪**的 `Data/agent_eval.scn`：
  `<include file="xunyun_fixed.scn">` + 1 个平面底 + 1~2 个目标（如
  `NavGateLeftRed`/`NavGateRightGreen` 两个 box + 1 个 golf ball），目标位置写死、可解析成真值。
  约束：必须 include `xunyun_fixed.scn`；**不要**动 `xunyun_fixed.scn` 本身
  （`test_scene_sensors.py` 钉死其 DVL/IMU/相机几何）；新场景**不要**声明新 ROS 话题
  （场景 topic 只在契约里登记 `xunyun_fixed.scn` 的行）。

**最小启动集合（GPU SIL，有相机图像）**：

```bash
# 终端 A：引擎 + 仿真硬件 + 运动（不启 AI/nav/task，agent 自己看图）
ros2 launch uv_sim_bringup sim_bringup.py \
    scenario_desc:=wuurc_murc_2026_auv.scn \
    enable_motion:=true enable_ai:=false enable_nav:=false enable_task:=false
# 终端 B：agent（新包，尚无此命令 —— 假设的入口，用于计划书）
ros2 launch uv_agent agent_launch.py            # 或 ros2 run uv_agent agent
```

- 若 agent 需要现成的检测/3D 结果，把 `enable_ai:=true`（`vision`+`position`）；
  `position` 还需要 `/basic_motion/pose_info`（`basic_motion` 起来且发过 START 才有 odom 原点）。
- **不启 `enable_task`**：非 debug 模式会立刻自动执行 `config/tasks.json`，与 agent 抢
  `/basic_motion`（抢占语义已有，但会让调试不可复现）。

**最小启动集合（无头 SIL，无相机）**：

```bash
# 先有去相机场景（gitignore 生成物；干净检出需现场生成）
python3 workspace_sim/tools/strip_vision_sensors.py \
    workspace_sim/src/stonefish_ros2/Data/xunyun_fixed.scn \
    workspace_sim/src/stonefish_ros2/Data/xunyun_fixed_headless.scn
python3 workspace_sim/tools/strip_vision_sensors.py \
    workspace_sim/src/stonefish_ros2/Data/wuurc_murc_2026_auv.scn \
    workspace_sim/src/stonefish_ros2/Data/wuurc_murc_2026_auv_headless.scn \
    --retarget xunyun_fixed.scn=xunyun_fixed_headless.scn

ros2 launch uv_sim_bringup sim_bringup.py headless:=true \
    scenario_desc:=wuurc_murc_2026_auv_headless.scn \
    enable_motion:=true enable_ai:=false enable_nav:=false enable_task:=false
```

- 无头能测：运动技能调用、超时/抢占/打断、位姿跟踪、`task_runner` 逻辑、agent 的
  **决策日志与状态机**（图像输入用 mock/replay 注入，见 §3.3）。
- 无头**不能**测：任何依赖像素的决策（YOLO/箭头/ArUco/门）。

### 2.4 场景层面的缺口

| 缺口 | 影响 |
|---|---|
| 默认场景 `wuurc_murc_2026_auv.scn` 的 GPU 运行时加载**未验证**（A1-5 只 2/4；本沙箱无 GPU） | 计划书 GPU 验收第一步就要先跑通它，失败则退回 `canyon_vision_dvl.scn` |
| GPU 模式相机**实测频率入库缺失**（`topic_rates.md` 明说 sil-gpu/sil-HIL 快照欠账） | agent 的图像输入速率只能引用“单眼 ≈9.5 Hz 量级”的历史实测（stonefish_notes §7，T5 前） |
| 场景无对象真值导出 | agent 评测需要新增 `.scn` → JSON 的真值工具（未实现） |
| 生成变体不进 git | 干净检出的 console 验收多一步“生成场景”，CI/新机器容易踩 |

---

## 3. 测试/回放/评测基础设施

### 3.1 现状盘点（诚实版）

| 项 | 状态 | 证据 |
|---|---|---|
| `workspace_auv/uv_recordings/` | **空目录**，git 不跟踪任何文件 | `git ls-files` 无记录；`find` 为空【实测】 |
| bag / mcap 数据 | 仓库内**没有**任何 bag（历史提交里出现过 `rosbag2_2026_05_18*`，已不在当前树） | `find . -name '*.mcap'` 无结果【实测】 |
| episode 录制/回放工具 | 当前树**没有**；`uv_mapping` 只有测绘用的 `map_replay` CLI（离线重建） | `workspace_auv/src/uv_mapping/uv_mapping/replay.py:read_bag/evaluate` |
| 感知/agent 回归数据集 | 无（`vision` 的 `save_dataset` 默认 false，可抓图但非回归框架） | `docs/node_parameters.md` §vision；`vision.py:SAVE_DATASET` |
| 历史先例（**不在当前分支**） | 另一分支曾有完整 `uv_record` session 录制栈（raw JPEG/go2rtc/mcap/recover/player） | `git show origin/robotcup-cruising-edge:workspace_auv/src/uv_record/README.md`【git 历史】 |
| 线激光离线评测先例 | `map_replay`：读 mcap→指标→`metrics.json`/`npz`/`png`，测试里真写读 mcap | `replay.py`；`workspace_auv/src/uv_mapping/test/test_replay.py` |

**结论**：agent 的“离线回放评测”**要从零搭一层**，但不需要发明落盘格式——
选 **rosbag2/mcap**（`rosbag2_py` 在 `/opt/ros/jazzy` 里可直接 import，本沙箱实测 ✅）。
建议直接复用 `uv_mapping` 的三个模式：
①“记录足够统计量的原始数据，决策事后做”（devlog 2026-10-13 的核心决定）；
②`--pose all` 式“同一份记录做多假设对比”；
③`metrics.json` 机器可读、可对比历史 run。

### 3.2 现有工具清单（都能在无 GPU 沙箱跑，除注明外）

| 工具 | 作用 | 备注 |
|---|---|---|
| `scripts/check_docs_contract.py --check` | 8 类源码级文档契约校验（参数/launch 参数/节点/话题/依赖/README + launch targets/refs） | 实测通过：51 参数/16 入口/78 话题端点/12 包；`--update` 生成 inventory |
| `scripts/dump_interfaces.sh [--rates] [--mode sil-console] [--out DIR]` | 运行中栈的 topics/services/actions/QoS/Hz 快照 | 需要一个**正在运行**的栈；入库快照 `docs/interfaces/snapshots/2026-10-10_sil-console/` |
| `workspace_sim/tools/strip_vision_sensors.py` | 生成去相机/减相机场景变体（console 用） | console 模式必需 |
| `workspace_sim/tools/derive_extrinsics.py --check` | 场景 ↔ 外参文档对拍 | 无 ROS |
| `workspace_sim/tools/check_dvl_geometry.py` | DVL 波束几何/α 敏感度 | 无 ROS |
| `workspace_sim/tools/dump_tf_tree.py [--self-test]` | TF 树核对；**当前健康状态就是 exit 1 + no TF**（B18） | console 可跑，不必 GPU |
| `workspace_sim/tools/check_dvl_frame.py` | DVL 机体系速度端到端（需 SIL 在跑） | 本次未跑 |
| `src/datas/*.pt` | YOLO 权重（gitignore，本机有） | GPU 才能用 |
| `visualization/auv_visualizer.py` | 栈外 GUI（PySide6） | 需显示环境；见 §4 |

### 3.3 agent 离线评测可行方案（无 GPU 也能做）

分三层，从轻到重；**都需要先在有 GPU 的机器上录一次带图像的 bag**（这是硬依赖）。

**L2a 纯离线（无 ROS，CI 友好）**：给定预先抽好的帧目录（JPEG/PNG）+ 一个**mock LLM/policy**，
跑 agent 的 “observation → decision → skill call” 纯函数链，输出 `decisions.jsonl`。
判据：schema 合法、技能参数在允许域、决策延迟预算、重复帧幂等。参考测试风格：
`workspace_auv/src/uv_control/test/test_basic_motion_contract.py`（离线、不跑栈）。

**L2b bag 回放 + shadow 决策（无 GPU、无物理引擎）**：

```bash
# 在有 GPU 的机器上录（话题按需裁剪；图像话题很大，见 §3.4）
ros2 bag record -o /tmp/agent_eval/bag \
    /auv/front_cam/stitched /auv/down_cam/stitched \
    /basic_motion/pose_info /zit6/state/pos /zit6/state/vel \
    /perception/detection/front_left /perception/objects \
    /zit6/cmd/setpoint --include-hidden-topics

# 在无 GPU 机器上回放（rosbag play 不需要引擎/渲染）
ros2 bag play /tmp/agent_eval/bag --rate 1.0
# 另开终端：agent 以 shadow 模式（actuation_enabled:=false）只记录决策、不下发动作
ros2 run uv_agent agent --ros-args -p actuation_enabled:=false
```

判据：每帧都有决策或明确的“跳过”原因（可复盘）；决策与记录里的 `/zit6/cmd/setpoint`
序列对比（若 agent 要模仿 task_runner）、与真值位姿对比（若 agent 要导航）。
注意：`--include-hidden-topics` 才能录到 action 的 `_action/feedback` 等隐藏话题（`ros2 bag record --help` 实测支持）；
**回放时的 QoS** 与真栈不同，大图 RELIABLE 话题上 `ros2 topic hz` 会低估，需用写者侧计数/时间戳间隔【文档说法/实测口径见 stonefish_notes §7】。

**L2c 回放 + 控制桩（有物理、无渲染）**：console SIL 起引擎 + `uv_sim` + `basic_motion`，
`ros2 bag play` 只回放**图像话题**到 `/auv/*_cam/stitched`，agent 正常出动作。
这样 agent 的“动作→位姿变化”是**真物理**，而“图像”是回放注入的（固定输入、可复现）。
未验证：`camera_relay` 的发布者与 `ros2 bag play` 的发布者并存会形成“一个话题两个写者”，
**建议回放时把 `enable_mcu:=true` 但用 `enable_ai:=false`，且不启动 `camera_relay` 不行**
——`camera_relay` 属于 `bridge_launch.py`。可行做法是回放时把 `uv_sim/bridge_launch.py` 起起来后
**不喂引擎相机**（console 本来无图），此时 `camera_relay` 不发布，bag play 是唯一写者 ✅。
这条路径需要实际跑一次确认（本次未跑）【未验证】。

### 3.4 录制建议（数据量 + 可复盘性）

- 图像很大：前视 stitched 2560×960 bgr8 ≈ 7.4 MB/帧，下视 3840×1080 ≈ 12.4 MB/帧，且
  Stonefish 的相机 publisher 是 **RELIABLE depth 10**（`camera_relay.py:create_publisher`，
  `docs/interfaces/topic_rates.md` §3 实测全 RELIABLE+VOLATILE）⇒ 直接 `ros2 bag record`
  原图会很大、且慢消费者会积压。
- 建议：录**降采样后的 JPEG/CompressedImage**（例如 5 fps、长边 ≤1280）作为 agent 评测输入；
  需要复现 agent 视角时再回放。`vision` 的 `save_dataset` 已有“整幅拼接原图 q95、每相机 5 fps”的
  现成抽帧逻辑可参考（`vision.py` 数据集段；默认关）。
- 同时录：`/basic_motion/pose_info`、`/zit6/state/*`、`/perception/*`、`/task/status`、
  agent 自己的 `decisions.jsonl`（带 bag 时间戳）。**agent 日志必须是机器可读**（见 §7.3）。

---

## 4. 可视化 GUI 与视频流

### 4.1 `visualization/auv_visualizer.py`（栈外 PySide6，不是 colcon 包）

- 运行：`python3 visualization/auv_visualizer.py`（需 source 过工作区；依赖
  `visualization/requirements.txt` = `PySide6>=6.0` + rclpy/uv_msgs/zit6_interfaces）。
- 订阅（`ROS2Node.__init__`）：
  `/basic_motion/pose_info`（位姿）、`/perception/objects`（物体/射线）、`/task/status`（任务进度）、
  `/sim/sensor/laser_points`（线激光条纹+海床剖面）、`/perception/annotated/{front,down}_{left,right}`
  （4 路标注图，**全局无发布者，缺口 B5**）；`_poll_nodes` 每 2 s 拉一次节点列表。
- 发布：`/zit6/cmd/setpoint`（`ControlPanel` → `publish_force()`，`control_key=0x12`=机体 FORCE，
  按钮按住发 ±力、松开发 0）。**它是 `/zit6/cmd/setpoint` 的第二个写者**（`basic_motion` 之外），
  契约里已登记“与 basic_motion 争用同一话题”。
- 能显示：2D 地图（AUV 位姿/目标、物体与射线、线激光条纹历史）、海床剖面、节点树、任务状态、
  当前位姿/目标、检测物体表、力遥控面板、4 路标注图（**当前永远“等待…”**）。
- **没有真正的急停**：松开按钮=0 力；没有 latch/锁存、没有“停船”专用按钮、没有确认对话框。
  安全停船要用 `/task/stop`（取消当前 goal 并置停）或取消 action goal；SIL 下 `basic_motion`
  的打断语义会先发“目标=当前位姿”的原地保持（`docs/interfaces/service_action_contract.md` §2）。
- **不适合远程/无头**：Qt 需要显示；本沙箱 `DISPLAY=:1` 存在但无 GPU，**未尝试启动**。
- **agent 调试建议**：GUI 用作“位姿/任务/线激光”旁路观察；**相机画面看 go2rtc**，不要指望 GUI 的图像面板。

### 4.2 视频流（go2rtc / 本地 MJPEG）

- `vision` 节点自动启动 `go2rtc` 并注册流：`front`/`down`（原始拼接）、`front_annotated`/`down_annotated`
  （YOLO 带框）；HTTP 端口 `gortc_http_port=1984`；本地 MJPEG 源 `mjpeg_port=8090`（浏览器可直接看
  `http://<设备IP>:8090/front`）。实机模式图像**不封装成 ROS Image** 进 DDS，只走 MJPEG→go2rtc；
  仿真 `sim_mode:=true` 时从 `/auv/*/stitched` 取图，也走同一 MJPEG/go2rtc 路径【代码事实：
  `vision.py:ENABLE_GORTC/GORTC_HTTP_PORT/VISION_MJPEG_PORT`；`workspace_auv/src/uv_perception/GO2RTC.md`】。
- **当前仓库不带 go2rtc 二进制**：`third_party/go2rtc/` 只有 `download_go2rtc.sh` 与 `.gitignore`；
  用 `bash third_party/go2rtc/download_go2rtc.sh` 下载，或 `export GO2RTC_BIN=/opt/go2rtc/go2rtc`；
  找不到时 `vision` 只告警，检测继续跑【代码事实/实测】。
- 远程访问：同网段浏览器访问 `http://<AUV/PC IP>:1984/stream.html?src=front`（设备 IP 由现场网络决定）。
  没有鉴权、没有 TLS（go2rtc 默认）；计划书要写“只在可信网络内使用”。
- **headless/无相机时没有视频流**（console 无图；`enable_gortc:=false` 可静音）。

---

## 5. `uv_agent` 的接入方式与编排规则

### 5.1 推荐包结构与入口（新包，需新建）

- 位置：`workspace_auv/src/uv_agent/`（ament_python；**不能**依赖任何 `uv_sim`/`stonefish_ros2` 符号 —— I6）。
  理由：agent 是上层应用，SIL 与 REAL 共用；`workspace_sim` 只是 overlay。
- 结构（与现有包惯例一致：`package/__init__.py` 空、逻辑在 `package/module.py`）：
  `uv_agent/agent.py`（ROS 节点 + `main()`）、`uv_agent/policy.py`（LLM/策略接口，纯逻辑可 mock）、
  `uv_agent/skills.py`（技能 schema + BasicMotion goal 构造）、`uv_agent/episode_log.py`（决策/轨迹落盘）、
  `launch/agent_launch.py`（**节点定义归本包**）、`test/`。
- `setup.py` 的 `console_scripts` 增一个入口（如 `agent = uv_agent.agent:main`，
  名字建议避免与现有 16 个入口冲突），并加 `setup.cfg` 的
  `[install] install_scripts=$base/lib/uv_agent` / `[develop] script_dir=$base/lib/uv_agent`
  （缺少它 `ros2 run`/launch 找不到可执行 —— 见 `test_node_split.py` 对 uv_sim 的同类教训）。
- `launch/agent_launch.py` 只声明本包节点与节点级选项（如 `actuation_enabled`、`image_topic`）。

### 5.2 预设编排（`sim_bringup.py` / `real_bringup.py` 只 include，不定义节点）

```python
# 计划书建议的写法（与现有 sim_bringup.py 完全同构）
arg('enable_llm_agent', 'false', 'Enable the camera-LLM agent node (shadow by default)'),
include('uv_agent', 'agent_launch.py',
        arguments={'actuation_enabled': LaunchConfiguration('actuation_enabled')},
        when='enable_llm_agent'),
```

- **不要复用 `enable_agent`**：`real_bringup.py`/`hil_bringup.py`/`hm_launch.py` 里
  `enable_agent` = micro-ROS agent，复用会让人按错按钮、也会让文档契约里出现同名歧义【代码事实】。
- 默认 `enable_llm_agent:=false` 且节点默认 `actuation_enabled:=false`（影子模式），
  让“起 agent”与“agent 能动船”是两个显式决定（安全）。
- `hil_bringup.py` 当前 ⏸，不必 include agent；若加，保持同一套 `enable_*` 命名。
- 若要给 `uv_agent` 自己的 action/service（不建议一上来就加），同样走包级 launch。

### 5.3 新增话题/参数/节点时**必须**同步的文档与测试（否则 CI 直接红）

`scripts/check_docs_contract.py --check` 的 8 类检查会扫**全树**（含新包）：

| 你加了什么 | 必须同一次改动更新 | 校验 |
|---|---|---|
| ROS 参数（`declare_parameter`） | `docs/node_parameters.md`（含默认值；参数名/默认值对拍） | `parameters` |
| launch 参数（`DeclareLaunchArgument`/`arg()`） | `docs/node_parameters.md` 的 launch 段 | `launch-args` |
| 新可执行（`console_scripts`） | `docs/node_parameters.md` 的“所有可执行节点”表 | `nodes` |
| 新话题发布/订阅 | `docs/interfaces/topic_contract.md`（话题/类型/方向/发布者/订阅者/模式/**file:symbol 证据**） | `topics` |
| 新包依赖 / 启动顺序 | `docs/architecture/node_dependency.md`（依赖表/图/就绪顺序） | `dependencies` |
| 新 launch 文件/入口 | `docs/interfaces/launch_entries.md`（入口表） | `launch-targets`/`launch-refs`（文档里 `ros2 launch pkg file.py` 必须真实存在） |
| `docs/**/*.md` 新文档 | `docs/README.md` 索引 | `readme` |
| **任何新话题端点** | `workspace_sim/src/uv_sim/test/test_node_split.py:EXPECTED_ADDED_ENDPOINTS` | pytest（扫描全树，不登记即失败） |

> **特别注意**：`test_node_split.py::test_topic_contract_additions_are_deliberate` 是**全树**范围；
> 它注释里明说“新包加话题会在这里失败，这是有意的；正确修法是同时扩展白名单与契约，而不是放松断言”。
> 所以 `uv_agent` 的任何 `/agent/*` 话题都要“契约 + 白名单”一起改。

### 5.4 推荐接口选型（观测/动作）

| 方向 | 话题/接口 | 用途 | 注意 |
|---|---|---|---|
| 观测 | `/auv/front_cam/stitched`、`/auv/down_cam/stitched`（`sensor_msgs/Image`, bgr8） | 给 LLM 的原始图像 | 大图 RELIABLE；sim 只有 GPU 有；实机是 stitched 双目并排 |
| 观测 | `/basic_motion/pose_info`（`uv_msgs/PoseInfo`） | 位姿/原点/目标（**无 frame 字段**） | 完整栈实测 ≈15.6 Hz（B20，不是文档说的 30 Hz）；odom z 相对 START |
| 观测 | `/perception/detection/{front,down}_{left,right}`、`/perception/objects`、`/perception/aruco/ids` | 结构化感知（若 `enable_ai`） | `enable_ai` 才有；`/perception/annotated/*` **无发布者** |
| 观测 | `/zit6/state/{pos,vel,status,thr}` | 状态/控制层级/布防 | `/zit6/state/pos` 无 header（接收时刻打戳）；SIL 与实机语义有保真差（`/vel`） |
| 观测 | `/sim/sensor/laser_points`（PointCloud2） | 线激光条纹（**console 也能有**） | 传感器系 z≡0，向下单线；可作为无头模式的“非图像观测” |
| 观测 | `/task/status`（`uv_msgs/TaskStatus`, 1 Hz） | 任务进度/错误 | 只反映 `task_runner` |
| 动作 | **`/basic_motion` Action**（`uv_msgs/action/BasicMotion`） | 唯一运动入口（START/SET/WMOVE/BMOVE/WTRAVEL/BTRAVEL/速度/推力/STAY） | **必须发 START 一次**；重复 START 会移动深度基准；超时/取消/抢占会原地保持 |
| 动作 | `/task/exec`（`ExecTask`，`debug_mode:=true`） | 复用竞赛技能（`follow_line`/`arrow_surface`/`get_sample`…，清单以 `task_runner.py:task_map` 为准） | **异步**：立即返回 `Executing task: ...`，完成看 `/task/status`；并发 exec 被拒绝；非 debug 返回 `ExecTask service only available in debug mode` |
| 动作 | `/task/stop`（`std_srvs/Trigger`） | 中断任务列表并取消当前 goal | 2026-10-12 修好后确实会停船 |
| ❌ 禁止 | `/zit6/cmd/setpoint` 直发 | 旁路 `basic_motion` 的“单一写者/收尾/抢占”保障 | GUI 已是一个例外写者；agent 不要再加一个 |
| ❌ 禁止 | `/zit6/cmd/light` 直发 | 与指示灯状态机冲突 | 用 `task_runner` 的接口/技能 |

### 5.5 其它接入硬规则（计划书要写进“合规”一节）

1. **单一写者**：`/zit6/cmd/setpoint` 只应 `basic_motion` 写；agent 通过 Action 间接写。
   仿真里 GUI 的力遥控面板是既有例外（契约已登记），不要让 agent 也用。
2. **`workspace_auv` 无仿真依赖（I6）**：agent 的 launch/代码不得 import/引用 `uv_sim`/`stonefish_ros2`；
   需要“仿真/实机差异”用参数（如 `sim_mode`）表达，不要 include 仿真包。
3. **就绪门控**：agent 自己等输入（pose + image + action server），不要假设 bringup 顺序；
   给 `startup_timeout`，超时后进入 idle 并告警（不要盲动）。
4. **超时 + 收尾**：每个动作必须带 `timeout`；被 cancel/抢占后 `basic_motion` 会先原地保持再返回；
   agent 必须处理 `success=false, message in {"motion timeout","cancelled","superseded"}`。
5. **能力边界**：agent 只能发 BasicMotion/服务调用；**不要**自己算 PID、不要发 `ZitSetpoint`。
6. **重发 START 有副作用**：`start()` 每次重写 odom 原点（含 z！）——agent 只在 episode 开头发一次。

---

## 6. 现有测试体系与 agent 应放的测试

### 6.1 现有 4 套测试（共 347 例，本沙箱实测全绿）

| 套件 | 例数 | 主要内容 | 运行命令（两工作区 source 后） |
|---|---|---|---|
| `workspace_sim/src/uv_sim/test/` | **171** | 场景↔传感器契约、odometry 坐标、PID 单源、入口完整性、相机 offset、TF、launch 契约/分层、T5 拆分（节点集合/话题面/I2）、nav_sim 角色、DVL 波束、拼接、线激光、文档契约、`test_node_split` 全树话题面 | `python3 -m pytest workspace_sim/src/uv_sim/test/ -q` |
| `workspace_auv/src/uv_control/test/` | **37** | `cmd_type` 名从 action 派生、`axes` 融合、步进常量↔文档、序列化/抢占/打断、速度/推力/STAY/feedback、**非零原点**坐标 | `... uv_control/test/ -q` |
| `workspace_auv/src/uv_task/test/` | **48** | 任务清单校验（未知任务名/坏 JSON）、取消 API 形状、指示灯纯函数+两条互斥发射路径+首次告警+`SKIPPED` 交还+每任务 `OCCUPIED` | `... uv_task/test/ -q` |
| `workspace_auv/src/uv_mapping/test/` | **91** | NED/FRD 符号、rpy 顺序、外参双向对拍、点云解码、地形误差机制、噪声地板、滚动窗口、**真写/读 mcap 的 CLI 端到端**、`laser_map` 节点 | `... uv_mapping/test/ -q` |

**本次实测**（2026-10-20，本沙箱，无 GPU，未启动仿真）：

```bash
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/jazzy/setup.bash
source workspace_auv/install/setup.bash
source workspace_sim/install/setup.bash
export PYTHONDONTWRITEBYTECODE=1 ROS_HOME=/tmp/dsh_ros_home ROS_LOG_DIR=/tmp/dsh_ros_home/log
mkdir -p "$ROS_LOG_DIR"
python3 -m pytest workspace_sim/src/uv_sim/test workspace_auv/src/uv_control/test \
                   workspace_auv/src/uv_task/test workspace_auv/src/uv_mapping/test \
                   -q -p no:cacheprovider
# ⇒ 347 passed in 8.38s
```

> 不加 `ROS_HOME` 重定向时，涉及 ROS 节点初始化的用例会因 `$HOME/.ros` 只读而
> `RuntimeError: Failed opening file .../python3_*.log`（本沙箱实测）。这既是沙箱限制，
> 也是 CI 建议：**给测试工作区一个可写 ROS_HOME**。

### 6.2 静态/契约校验（无 ROS，CI 第一道关）

```bash
python3 scripts/check_docs_contract.py --check   # 本沙箱实测 OK：51 参数/16 入口/78 话题端点/12 包
python3 workspace_sim/tools/derive_extrinsics.py --check
python3 workspace_sim/tools/check_dvl_geometry.py
python3 workspace_sim/tools/dump_tf_tree.py --self-test
python3 -m pytest workspace_sim/src/uv_sim/test/test_launch_contract.py -q
python3 -m pytest workspace_sim/src/uv_sim/test/test_docs_contract.py -q
```

### 6.3 `uv_agent` 应放哪些测试（按层，建议计划书直接采用）

| 层 | 测什么 | 怎么测 | 是否需要 ROS/GPU |
|---|---|---|---|
| 纯函数 | 技能 schema 校验、决策 JSON 解析/修复、prompt 构造、episode 日志格式、图像缩放/编码 | pytest，无 rclpy | 否 |
| mock ROS | agent 节点在“假 BasicMotion action server + 假图像发布者”下产出预期 goal/日志 | rclpy in-process（参考 uv_control/uv_task 测试：直接实例化节点、调回调、假 server） | 否（本地 DDS ok） |
| 契约 | 新话题必须登记（`test_node_split` 白名单 + `topic_contract`）、launch target 存在、workspace_auv 无仿真依赖 | 现有测试自动覆盖 | 否 |
| 文档 | `check_docs_contract.py --check` | 现有 checker 自动覆盖 | 否 |
| 回放 e2e | 真写一个小 mcap（合成图像/位姿）→ agent 离线评测 CLI → 断言决策序列/metrics | 仿 `uv_mapping/test/test_replay.py`（rosbag2_py 写 mcap） | 否 |
| GPU SIL 冒烟 | 最少 1 条“看到目标→动到目标”的脚本化 episode | 手动/半自动，留 GPU 会话；结果入 devlog | **是** |

**反模式**：不要在单测里起完整 `sim_bringup`（慢、依赖 GPU、不确定）；不要把 GPU/实机测试塞进 CI；
不要给新话题开“白名单例外”却不加契约行；不要依赖 `task_runner` 的自动启动。

---

## 7. 可观测性与安全

### 7.1 运行期可观测信号

| 信号 | 位置 | 用途 |
|---|---|---|
| `/rosout`/终端日志 | 所有节点 `output='screen'`；`--log-level debug` 可加详 | 首选排查入口 |
| `/task/status`（1 Hz） | `uv_msgs/TaskStatus`：status/idx/total/name/error | 任务级进度；agent 若复用 `/task/exec` 靠它判完成 |
| `/zit6/state/status` | `mcu_sim`/MCU：布防/模式/电池/错误 | agent 发动作前应检查 armed |
| 状态指示灯 | `/zit6/cmd/light`（`1=红 2=绿 3=黄 0=灭`），规范 `docs/interfaces/indicator_light.md` | 现场唯一不靠屏幕的通道；**当前任务侧未迁移**，默认 `OCCUPIED` 兼容态 |
| `/basic_motion` feedback | 0.5 Hz：distance_remaining/velocity/control_level | 动作执行中细粒度状态；`PoseInfo` 另有 target |
| `/basic_motion/pose_info` | 含 origin + robot + target | 复盘“命令 vs 实际” |
| `ros2 topic hz/bw`、`camera_relay log_rates:=true` | 运行中 | **`hz` 在大图 RELIABLE 话题上会低估**（stonefish_notes §7）；以写者侧计数/时间戳间隔为准 |
| 引擎服务 | `/stonefish_ros2/respawn_robot`、`enable_currents` 等（`service_action_contract.md` §9） | 跑崩后复位，不必重启全栈 |

### 7.2 安全约束（agent 上实机前必须逐条过）

1. **只有一个运动写者**：`/zit6/cmd/setpoint` 由 `basic_motion` 写；agent 只用 Action。
   GUI 力遥控是既有例外（契约登记），现场使用时人机不能同时“抢”。
2. **START 语义**：不发 START ⇒ 动作被拒；**重复 START 会移动 odom 原点/深度基准**
   （`basic_motion.start()` 每次重写 origin；`docs/interfaces/service_action_contract.md`）⇒
   agent 只在 episode 开始发一次，不要“保险起见”重发。
3. **超时/打断/收尾**：速度/推力命令到时/被 cancel/被抢占都会先“目标=当前位姿”再返回；
   agent 自己也要有最大推理延迟 + 动作超时，避免命令悬空。
4. **`task_runner` 自动开跑**：`enable_task:=true` 且非 `debug_mode` ⇒ 启动即执行 `tasks.json`，
   船会自己动。agent 调试期保持 `enable_task:=false`（默认）或用 `debug_mode:=true`。
5. **`/task/exec` 是异步的**：返回 `Executing task` 不代表完成；并发 exec 被拒；
   停止用 `/task/stop`。把它当“技能调用”时必须轮询 `/task/status` 或记录超时。
6. **不要用 `/perception/annotated/*`**（无发布者）；不要在无 GPU 环境期待图像。
7. **实机/仿真边界**：SIL 的 PASS ≠ MCU 固件 PASS（`docs/architecture/sim_real_boundary.md` §3）；
   SIL 的 `/zit6/state/vel` 与实机语义有保真差，不要用它推断实机速度特性。

### 7.3 agent 决策日志/轨迹记录建议（必须可复盘）

沿用仓库的“`metrics.json` 机器可读、可对比历史 run”先例（`uv_mapping/replay.py`），建议每个
episode 一个目录：

```
/tmp/agent_eval/<run_id>/
  bag/                 # rosbag2（或录制裁剪后的图像话题）
  decisions.jsonl      # 每行：{t, frame_id, pose, observation_ref, thought/action, skill, params, result, latency_ms}
  summary.json         # {run_id, scenario_desc, git_commit, params, goal, success, metrics, limits}
  interface_snapshot/  # scripts/dump_interfaces.sh --mode sil-gpu 的输出（可选）
  agent.log            # 节点日志（agent 自己 tee 或 rosout 转存）
```

硬要求：
- **时间基准统一到 bag 时间**（记录 `ros::Time`/接收时刻，不要只用 `time.time()`）；
- 每条决策关联**帧引用**（bag 时间戳/帧号），保证“当时看到了什么”可回放；
- `summary.json` 带 `git rev-parse HEAD`、`scenario_desc`、参数快照（与 `laser_map` QA summary
  含外参快照同一思路）；
- 失败也要落盘（`result=timeout/…`），否则无法统计成功率。

---

## 8. Agent 开发-验证推荐工作流

> 原则：**每一步都有自己的判据，且都能在“本机（无 GPU）”或“GPU 机”上明确归属**；
> 不要跳过 L1 直接上 L3（无 GPU 时也做不了 L3）。

### L0 静态与单元（本机可跑，CI 必跑）

| 项 | 命令 | 判据 | 依赖 |
|---|---|---|---|
| 文档契约 | `python3 scripts/check_docs_contract.py --check` | exit 0 | 无 |
| 现有 4 套测试 | §6.1 命令 | 347 passed（agent 加入后只增不减） | source 两工作区 + 可写 `ROS_HOME` |
| agent 纯函数单测 | `python3 -m pytest workspace_auv/src/uv_agent/test/ -q` | 全绿；schema/日志格式/策略 mock | 无 |
| launch 契约 | `python3 -m pytest workspace_sim/src/uv_sim/test/test_launch_contract.py ...` | 全绿（自动覆盖新入口） | 无 |

### L1 无头 SIL 控制闭环（本机**可**跑；mocked/replay 图像）

- 入口：
  ```bash
  ros2 launch uv_sim_bringup sim_bringup.py headless:=true \
      scenario_desc:=wuurc_murc_2026_auv_headless.scn \
      enable_motion:=true enable_ai:=false enable_nav:=false enable_task:=false
  ros2 run uv_agent agent --ros-args -p actuation_enabled:=true \
      -p image_source:=mock   # 假设参数：用 mock/静态图或空观测
  ```
  （`uv_agent` 尚不存在；`*_headless.scn` 需先按 §2.3 生成）
- 判据：START 成功；`SET/BMOVE` 的一组动作 `success=true`；`/zit6/state/pos` 收敛到目标；
  `/basic_motion` 无 timeout；agent 在无图像时进入“仅位姿/仅命令”模式且日志完整。
- 依赖：console 引擎 + `uv_msgs` 等（**无 GPU**）。
- 可再加：`/task/exec` 技能冒烟（`debug_mode:=true`），验证“技能名/参数/超时/失败返回”。

### L2 离线回放评测（本机可跑，但**需要先有 GPU 机录的 bag**）

- 录制（GPU 机）：§3.3 的 `ros2 bag record`（建议先降采样/抽帧）。
- 回放（本机）：`ros2 bag play <bag>` + `ros2 run uv_agent agent --ros-args -p actuation_enabled:=false`。
- 判据：`decisions.jsonl` 每条有帧引用与结果；`summary.json` 指标可对比（成功率/延迟/技能参数合法性）；
  同一 bag 重跑决策**可复现**（温度/随机性要固定或记录 seed）。
- 依赖：`rosbag2_py`（Jazzy 自带）；**不需要**引擎/GPU。

### L3 GPU SIL 相机闭环（必须在 GPU 机器）

```bash
ros2 launch uv_sim_bringup sim_bringup.py \
    scenario_desc:=wuurc_murc_2026_auv.scn \
    enable_motion:=true enable_ai:=true enable_nav:=false enable_task:=false
# 校验相机链路（另开终端）：
ros2 topic hz /auv/front_cam/stitched          # 应 >0（hz 会低估，最好看 camera_relay 的 log_rates）
ros2 run uv_sim camera_relay --ros-args -p log_rates:=true   # 或直接看 bringup 终端
# agent
ros2 launch uv_agent agent_launch.py
```

- 判据：图像话题有数据（写者侧速率/时间戳间隔）；YOLO 模型加载成功（`vision` 日志
  `YOLO model loaded` 或 `/perception/detection/*` 有数据）；agent 决策→BasicMotion→位姿变化闭环；
  录制一段 bag + `decisions.jsonl` 入 devlog/评测集。
- 依赖：GPU + X/GL；`*.pt`（gitignore，需单独提供）+ ultralytics；go2rtc 可选。
- **注意**：本节命令**未在本沙箱执行**（无 GPU）；`wuurc_murc_2026_auv.scn` 的 GPU 加载也是 A1-5 未验证项之一。

### L4 实机（有硬件时；当前 ⏸）

- 部署：`scripts/deploy.sh [--dry-run] [--git-changed]`（rsync 到 `nvidia@192.168.16.10:~/YouLong_AUV_Control_System`，
  **只同步文件、不 build**；远端需自己 `colcon build`）【代码事实：`scripts/deploy.sh`】。
- 启动：`ros2 launch uv_bringup real_bringup.py`（`enable_ai:=true` 时 `sim_mode:=false`，V4L2 采集）。
  `uv_agent` 接入后加自己的 `enable_llm_agent`。
- 分阶段：①agent `actuation_enabled:=false` 影子模式看流/日志；②人工 `/task/stop` 兜底；
  ③小动作（`STAY`/短 `BMOVE`）验证；④任务片段；⑤全任务。
- 判据：go2rtc/MJPEG 流可用；`/basic_motion/pose_info` 有数；`/zit6/state/status` 已布防；
  每个动作有超时且失败可解释；现场有手动 `Ctrl+C`/`/task/stop` 兜底。
- 限制：HIL/REAL 端到端**当前不参与验收**（`docs/architecture/sim_real_boundary.md` §1/§4）；
  `real_bringup.py` 的运行时验证未做过（文档明说只静态核查）。

---

## 9. 缺口清单（按优先级，给计划书当“风险/前置工作”）

| # | 缺口 | 影响 | 建议 |
|---|---|---|---|
| G1 | 本文件入库后 `docs/README.md` 未登记（`readme` 检查会红一条） | CI 文档契约 | 汇总人把 `docs/agent/research/sim_test.md` 加进 `docs/README.md` |
| G2 | 本机无 GPU/相机链路 | 视觉闭环无法在本机验证 | L3 必须安排 GPU 机；本机只做 L0-L2 |
| G3 | console 场景变体是 gitignore 生成物 | 干净检出的无头验收多一步 | 在 README/计划书里固化生成命令；CI 里现生成 |
| G4 | `canyon_vision_dvl.scn` 与 `sauvc_2026_finals.scn` 的 GPU 有头加载已实测（2026-10-20）；`wuurc_murc_2026_auv.scn` 仍未验证 | wuurc 场景可能仍需修 include args | 跑 wuurc 前先看 parser log；SAUVC 场景已可用 |
| G5 | GPU 相机频率/QoS 无入库快照（`topic_rates.md` 欠 sil-gpu） | agent 图像速率/延迟预算无实测依据 | L3 上跑 `scripts/dump_interfaces.sh --rates --mode sil-gpu` 入库 |
| G6 | 无 episode 录制/回放工具；`uv_recordings` 空 | 离线评测要从零搭 | 复用 `uv_mapping` 的 rosbag2/mcap 先例；可参考另一分支 `uv_record` 设计（不在主线） |
| G7 | 场景无对象真值导出 | agent 评测只能靠 YOLO/人工 | 新增 `.scn → JSON` 真值小工具（或先在自定义 `agent_eval.scn` 里手写真值） |
| G8 | `/perception/annotated/*` 无发布者（B5） | GUI 图像面板空白 | agent 调试改用 go2rtc/MJPEG；若要让 GUI 看图需新增发布者（会触发契约/测试更新） |
| G9 | `/basic_motion/pose_info` 完整栈 ≈15.6 Hz（B20） | 决策循环的位姿新鲜度预算 | agent 不要按 30 Hz 假设；必要时用 `/zit6/state/pos`（29.9 Hz，无 header） |
| G10 | `enable_agent` 命名歧义（micro-ROS agent vs LLM agent） | 误操作/文档混乱 | 新开关用 `enable_llm_agent`（或类似），文档写清 |
| G11 | 无 GPU 时 go2rtc 也没意义；仓库未带 go2rtc 二进制 | 远程看图需先下载/部署 | 部署清单加 `download_go2rtc.sh`；无网环境提前拷贝 |
| G12 | `docs/agent/` 目录此前为空；仓库 agent 记忆文件（`.github/agents/*`、`.claude/commands/*`）已被标注过期（roadmap B6） | 新 agent 接入时“旧记忆”会误导 | `uv_agent` 的 README/计划书写明“现行权威=本仓库 docs/ 体系”；不要参考 `.github/agents/` 旧包名 |
| G13 | 沙箱环境预置了另一 checkout 的 ROS overlay | `ros2` 命令可能混入旧包 | 所有验证命令先 `unset` 再 source（§1.5） |
| G14 | 文档里节点数有滞后（`sim_real_boundary.md` §4 仍写 7 节点；`node_parameters.md` bridge 段写 5/7） | 阅读者可能误判 | 计划书引用时以代码（8 SIL/6 HIL）为准；顺手修正留给汇总 |

---

## 10. 证据锚点索引与调研边界

### 10.1 关键证据锚点（path:symbol，无行号）

- 入口/编排：`workspace_sim/src/uv_sim_bringup/launch/sim_bringup.py:generate_launch_description`、
  `workspace_sim/src/uv_sim_bringup/launch/hil_bringup.py`、
  `workspace_auv/src/uv_bringup/launch/real_bringup.py:generate_launch_description`、
  `workspace_auv/src/uv_bringup/uv_bringup/launch_common.py:arg/include`、
  `workspace_sim/src/uv_sim_bringup/uv_sim_bringup/stonefish_common.py:engine/resolve_simulation_data/scenario_check`。
- 仿真节点：`workspace_sim/src/uv_sim/launch/bridge_launch.py:generate_launch_description`、
  `workspace_sim/src/uv_sim/uv_sim/camera_relay.py:CameraRelayNode`、
  `workspace_sim/src/uv_sim/uv_sim/nav_sim.py`、`mcu_sim.py`、`laser_sim.py`。
- 引擎参数/headless：`workspace_sim/src/stonefish_ros2/launch/stonefish_simulator.launch.py`、
  `.../stonefish_simulator_nogpu.launch.py`、`workspace_sim/tools/strip_vision_sensors.py:strip_camera_sensors/main`、
  `workspace_sim/stonefish_notes.md` §1/§7/§8。
- 场景：`workspace_sim/src/stonefish_ros2/Data/wuurc_murc_2026_auv.scn`（`<looks>`、`StartFrame*`、
  `ArrowTaskTo*`、`ArUcoMarkerCode`、`YellowSector*`/`GreenSector*`/`RedSector*`、`PipelineMarker*`、
  `PipelineBasket*`、`SignalBeaconGolfBall`、`<include file="xunyun_fixed.scn">`）、
  `.../sauvc_2026_finals.scn`（`NavGate*`、`OrangeFlare*`、`TargetMat`、`Drum*`、`CommFlare*`、`GolfBall*`）、
  `.../canyon_vision_dvl.scn`、`.../xunyun_fixed.scn:<sensor name="front_cam_left">` 等。
- 感知：`workspace_auv/src/uv_perception/uv_perception/vision.py:VisionNode/_load_model/_submit_image`、
  `vision.py:GORTC_HTTP_PORT/VISION_MJPEG_PORT`、
  `workspace_auv/src/uv_perception/uv_perception/position.py:CLASS_NAMES/MULTI_INSTANCE_CLASSES`、
  `workspace_auv/src/uv_perception/GO2RTC.md`、`workspace_auv/docs/perception.md`。
- 接口契约：`docs/interfaces/topic_contract.md` §1/§2/§3/§4/§5/§7/§7.5/§9、
  `docs/interfaces/service_action_contract.md` §2/§6/§7/§8、
  `docs/interfaces/launch_entries.md`、`docs/node_parameters.md`、`docs/interfaces/topic_rates.md`。
- 回放先例：`workspace_auv/src/uv_mapping/uv_mapping/replay.py:read_bag/evaluate/main`、
  `workspace_auv/src/uv_mapping/test/test_replay.py:write_bag`、`workspace_auv/docs/laser_mapping.md` §6。
- GUI/视频：`visualization/auv_visualizer.py:ROS2Node/ControlPanel/VisualizerGUI`、
  `workspace_auv/src/uv_perception/GO2RTC.md`。
- 测试/契约：`workspace_sim/src/uv_sim/test/test_node_split.py:EXPECTED_ADDED_ENDPOINTS/test_topic_contract_additions_are_deliberate`、
  `workspace_sim/src/uv_sim/test/test_launch_contract.py`、`workspace_sim/src/uv_sim/test/test_docs_contract.py`、
  `workspace_auv/src/uv_control/test/test_basic_motion_contract.py`、
  `workspace_auv/src/uv_task/test/test_task_runner_validation.py`、`test_indicator_light.py`、
  `workspace_auv/src/uv_mapping/test/test_replay.py`、`scripts/check_docs_contract.py:CHECKS/main`、
  `scripts/dump_interfaces.sh`、`scripts/deploy.sh`。
- 环境/边界：`docs/architecture/sim_real_boundary.md`、`docs/architecture/system_architecture.md`、
  `docs/architecture/node_dependency.md`、`docs/roadmap.md`（I1-I7、A1-5、O5）、
  `devlog/2026-10-13_status.md`（T8 的 rosbag/离线评测方法论）、`.gitignore`（生成场景/权重/数据集）。

### 10.2 本次调研的验证边界

**实际执行过**（只读/无副作用）：
- `python3 scripts/check_docs_contract.py --check` ⇒ OK（51 参数 / 16 入口 / 78 话题端点 / 12 包）；
- 4 套 pytest ⇒ 347 passed（`ROS_HOME=/tmp/...`；`PYTHONDONTWRITEBYTECODE=1`）；
- 环境探针：`/dev/dri`、`/dev/nvidia*`、`nvidia-smi`、`DISPLAY`、ROS/包解析、`rosbag2_py` 可导入、
  `ultralytics/torch/cv2/cv_bridge/PySide6` 可导入、`src/datas/*.pt` 存在但被 gitignore；
- git 只读查询：`uv_recordings` 无跟踪、`uv_record` 在 `origin/robotcup-cruising-edge` 分支、
  `devlog`/`roadmap` 的实测记录。

**未执行（按任务约束/环境限制）**：
- 没有启动任何仿真/引擎/GPU 程序、没有 build、没有 source 后跑 `ros2 launch`；
- 因此：GPU SIL 的相机链路、console 场景加载、go2rtc、GUI 启动、`wuurc_murc_2026_auv.scn` 运行时
  加载**都未验证**；`uv_agent` 尚不存在，所有相关命令都是“计划书建议形态”。

**给计划书的一句话**：本仓库的仿真/文档/测试底座足以支撑“契约先行 + 无头控制闭环 + bag 离线评测”
的 agent 开发方式；**唯一必须外置的资源是“有 GPU 的相机链路”与“带图像的 episode 数据”**，
二者都应在计划书里作为显式前置（GPU 机、录制流程、数据落盘规范），而不是假设本机可跑。
