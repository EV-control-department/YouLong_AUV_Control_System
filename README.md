# YouLong AUV Control System

无人自主水下航行器（AUV）控制系统，基于 ROS 2 Jazzy 构建，面向 SAUVC 竞赛。

## 架构

### 系统栈（自底向上）

| 层       | 包                       | 说明                                                        |
| -------- | ------------------------ | ----------------------------------------------------------- |
| 仿真     | `stonefish_ros2` (C++) | Stonefish 1.6 水下物理仿真，无 GPU 模式                     |
| 硬件管理 | `uv_hm`                | SIM：级联 PID + 推力分配 → 6 推进器；实机：hw_manager 占位 |
| 运动控制 | `uv_control`           | 运动 API：SET / WMOVE / BMOVE / TRAVEL                      |
| 感知     | `uv_perception`        | YOLO 目标检测 + 单目射线求交 3D 定位                        |
| 导航     | `uv_nav`               | A* 路径规划 + 避障路径跟踪                                  |
| 任务     | `uv_task`              | JSON 竞赛任务顺序执行                                       |

### 工作区结构

双工作区分治，仿真与控制解耦：

```
YouLong_AUV_Control_System/
├── workspace_auv/        # AUV 控制栈（无仿真依赖）
│   └── src/
│       ├── uv_control/     # 运动控制
│       ├── uv_hm/          # 硬件管理
│       ├── uv_perception/  # 感知
│       ├── uv_dvl_mitigation/ # 视觉-DVL 故障抑制
│       ├── uv_nav/         # 导航
│       ├── uv_task/        # 任务执行（config/tasks.json）
│       ├── uv_agent/       # 可选视觉大模型 Agent 层
│       ├── uv_mapping/     # 线激光建图
│       ├── uv_bringup/     # 启动文件
│       ├── uv_msgs/        # 自定义消息格式
│       ├── zit6_interfaces/# ZIT6 协议定义
│       └── datas/          # 历史内置模型权重
├── workspace_sim/        # 仿真覆盖层（依赖 workspace_auv）
│   └── src/
│       ├── stonefish_ros2/ # Stonefish 仿真器
│       ├── uv_sim/         # 仿真桥接与水下光学/DVL 降级节点
│       └── uv_sim_bringup/ # 仿真启动预设
├── docs/                 # 设计文档（含 tasks_json_and_pool_debug_guide.md）
├── scripts/              # 契约校验、deploy.sh 部署与 benchmark 脚本
├── visualization/        # Workbench 监控与可视化工具
├── youlong/              # 运行日志与实验记录
└── local_assets/         # 本地非源码资产（已 gitignore：权重/CAD/PDF/辨识数据/旧日志）
```

## 构建与运行

```bash
# AUV 控制栈
cd workspace_auv
colcon build --symlink-install && source install/setup.bash
ros2 launch uv_bringup real_bringup.py

# 仿真栈（需要先 source workspace_auv）
cd workspace_sim
colcon build && source install/setup.bash
ros2 launch uv_sim_bringup sim_bringup.py
```

### SAUVC 2027 Stonefish 场景

在仓库根目录加载工作区后，可分别启动决赛和资格赛。示例关闭默认视觉识别模型，保留仿真相机与运动控制接口。

```bash
source /opt/ros/jazzy/setup.bash
source workspace_auv/install/local_setup.bash
source workspace_sim/install/local_setup.bash

# 决赛
ros2 launch uv_sim_bringup sim_bringup.py \
  scenario_desc:=sauvc_2027_finals.scn simulation_rate:=240.0 enable_ai:=false

# 资格赛
ros2 launch uv_sim_bringup sim_bringup.py \
  scenario_desc:=sauvc_2027_qualification.scn simulation_rate:=240.0 enable_ai:=false
```

两个场景均使用巡云 AUV、50 × 25 m 泳池和 NED 坐标。决赛从水面起始框内出发，包含底置红绿条纹门、橙色障碍杆、绿垫上的四个开口桶、三色信标杆及其动态高尔夫球，以及带水下蓝标的 2 × 2 m 上浮框。资格赛从 A 道墙边的水下练习点出发，可练习完整穿门、掉头和返穿。尺寸依据 [SAUVC 2027 规则书 2027.4.1](https://sauvc.org/rulebook/) 第 7–9 节。

场景采用 2 m 平底水深、一组固定的道具坐标和固定在水面的上浮框。决赛入口内的 `drum.scn` 和 `flare.scn` 引用带有摆放参数，可直接修改训练布局。三色杆用可沿航向倾倒的单轴底铰近似，碰杆和碰球事件接入现有的 `/sim/flare_contacts`。红桶内的 pinger 为几何外壳。投取球机构、声学信号和裁判计分需由对应的车辆或任务模块提供。

## 一键部署到 AUV 电脑

项目提供了基于 `rsync` 的部署脚本，默认同步到 `nvidia@192.168.16.10:~/YouLong_AUV_Control_System`：

```bash
# 首次使用前确认本机和目标机已安装 ssh、rsync，并配置好 SSH 登录
chmod +x scripts/deploy.sh
./scripts/deploy.sh
```

为了真正做到一键执行，建议先配置 SSH 公钥登录；部署脚本不会保存 SSH 密码：

```bash
ssh-copy-id nvidia@192.168.16.10
ssh nvidia@192.168.16.10
```

脚本默认不会同步 `.git`、ROS 2 的 `build/install/log` 和 Python 缓存。建议首次部署先执行预览：

```bash
./scripts/deploy.sh --dry-run
```

如果只想按文件内容 checksum 检查并部署指定文件：

```bash
./scripts/deploy.sh --checksum --dry-run \
  workspace_auv/src/uv_perception/uv_perception/vision.py
./scripts/deploy.sh --checksum \
  workspace_auv/src/uv_perception/uv_perception/vision.py
```

也可以同时指定多个文件或目录：

```bash
./scripts/deploy.sh --checksum \
  workspace_auv/src/uv_perception/uv_perception/vision.py \
  workspace_auv/src/uv_perception/config
```

`--checksum` 会让 rsync 读取本地和远端文件内容进行比较，只传输内容不同的文件。
指定路径时不能同时使用 `--delete`。

也可以直接让 Git 生成部署文件列表。部署当前工作区相对 `HEAD` 的修改：

```bash
./scripts/deploy.sh --git-changed --checksum --dry-run
./scripts/deploy.sh --git-changed --checksum
```

部署某个提交范围内的文件：

```bash
./scripts/deploy.sh --git-range HEAD~1..HEAD --checksum
```

Git 删除的文件不会被选择性部署删除；如需删除远端多余文件，请确认后对整个项目使用 `--delete`。

如需让远端目录与本地完全一致，可显式启用删除模式：

```bash
./scripts/deploy.sh --delete
```

目标地址、目录、SSH 端口和私钥可通过环境变量覆盖：

```bash
DEPLOY_HOST=192.168.16.10 \
DEPLOY_PATH='~/YouLong_AUV_Control_System' \
SSH_KEY=~/.ssh/auv \
./scripts/deploy.sh
```

## 项目状态

> ⚠️ **本项目处于早期开发阶段。以下内容反映当前已知状态，不完整且可能过时。**

### ✅ 已确认可用

- **basic_motion 节点** — 运动控制核心逻辑已审查和修正（单位一致性、掩码系统清理），内部使用 Action Server 对外暴露接口
- **仿真侧节点（`uv_sim`，T5 拆分后 7 个）** — `odom_sim`/`imu_sim`/`dvl_sim`/`pressure_sim` 转发、
  `nav_sim` 状态组装、`mcu_sim` 仿真 MCU、`camera_relay` 相机与拼接：控制数学有拆分前后的
  **数值黄金回归**（`test/data/thrust_golden.json`），全套 `pytest` 绿

### ❓ 待审查/待完善

- **hw_manager (uv_hm)** — STM32 MCU 通信仅占位
- **PID 控制参数** — 参数未调优（唯一事实源是 `uv_sim/config/sim_pid.yaml`）
- **vision (uv_perception)** — YOLO 检测流程，4 通道双目 YOLO + sim/real 模式切换，已仿真验证
- **position (uv_perception)** — 多帧单目射线交会 3D 定位，已仿真验证
- **astar / navigator (uv_nav)** — 路径规划与避障未审查
- **task_runner (uv_task)** — 竞赛任务执行器未审查
- **stonefish 场景和物理参数** — 仿真场景（`underwater_xunyun.scn` 等）未验证
- **坐标系单位一致性** — 除 basic_motion 与 `uv_sim` 外，其他节点的角度/坐标单位未审查
- **HIL / 实机路径** — 当前只做软件在环（SIL），HIL 与实机保留在册但不参与验收（见 `docs/architecture/sim_real_boundary.md`）

## 坐标系约定

- **NED**（北-东-地）。偏航 0° = 北，顺时针为正
- 角度内部存储单位：**度**；仅在与 ZIT6 协议交互的边界处转换弧度（`set_map` / `_pos_cb`）

## 依赖

- ROS 2 Jazzy
- Python 3
- Stonefish 1.6（仅仿真，https://github.com/patrykcieslak/stonefish）
- PyTorch + YOLOv8（仅感知）
