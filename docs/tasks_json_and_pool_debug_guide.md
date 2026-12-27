# `tasks.json` 全参数详解与实机小池调试指南

> 本文档面向 **SAUVC 2027 实机池边调试与赛前配置**，提供：
> 1. 整理后的仓库文件结构速查；
> 2. 实机调试时**三层可活动区域（安全围栏）**的标定方法（含 2×5×1.6 m 小池完整换算示例）；
> 3. **单个任务 / 串联子任务**的实机裁剪、启动、点动与急停流程（含 4 份开箱即用 JSON 模板）；
> 4. `workspace_auv/src/uv_task/config/tasks.json` **全部任务与全部参数**的中文详解手册。
>
> 参数默认值以 `workspace_auv/src/uv_task/config/tasks.json` 及对应 Python 模块源码为唯一真值。

---

## 1. 仓库文件结构速查

### 1.1 顶层目录布局

```text
YouLong_AUV_Control_System/
├── workspace_auv/                 # AUV 控制栈（实机机载，无仿真依赖）
│   └── src/
│       ├── uv_bringup/            # 实机唯一启动入口：real_bringup.py
│       ├── uv_control/            # 运动控制 Action Server：basic_motion
│       ├── uv_hm/                 # 硬件管理与心跳：hw_manager + micro-ROS agent
│       ├── uv_perception/         # YOLO 检测（vision）与 3D 定位（position）
│       ├── uv_dvl_mitigation/     # 视觉-DVL 故障抑制（S5LightGuard / fusion_nav）
│       ├── uv_nav/                # A* 路径规划（navigator）
│       ├── uv_task/               # 任务调度器（task_runner）与 SAUVC 子任务模块
│       │   ├── config/tasks.json  # ★ 赛场默认任务链配置文件
│       │   └── launch/task_launch.py
│       ├── uv_agent/              # 可选视觉大模型 Agent 层（默认关闭）
│       ├── uv_mapping/            # 线激光测绘
│       ├── uv_msgs/               # ROS 2 消息/服务/Action 定义
│       ├── zit6_interfaces/       # ZIT6 下位机协议接口
│       └── datas/                 # 历史内置权重（SAUVC_2027_yolo11n.pt 等）
├── workspace_sim/                 # Stonefish 仿真覆盖层（SIL/HIL，实机不部署）
├── docs/                          # 项目权威文档（本手册所在目录）
├── scripts/                       # 契约校验、部署（deploy.sh）、benchmark 脚本
├── visualization/                 # Workbench 2D/视频监控与测试工具
├── local_assets/                  # ★ 本地非源码资产（已 gitignore，分类收纳）
│   ├── models/sauvc_v3/           # 主推权重 v3_y11n_960_hires_ft_best.pt 等
│   ├── models/sauvc_legacy/       # 早期 SAUVC 权重
│   ├── models/pretrained/         # yolo11n.pt / yolo26n.pt 基础权重
│   ├── docs_ref/                  # 规则书与工程报告 PDF
│   ├── hardware_and_ident/        # 整车 STEP CAD 与运动模型辨识数据
│   └── legacy_runs/               # 历史离线测试输出与旧构建日志
├── datasets/                      # vision save_dataset 落盘目录（已 gitignore）
├── youlong/                       # 运行日志与实验记录
├── start*.sh                      # 一键启动脚本（仿真 / Workbench）
└── README.md
```

### 1.2 实机调试关键文件清单

| 用途 | 路径 | 说明 |
| :--- | :--- | :--- |
| 默认赛场任务链 | `workspace_auv/src/uv_task/config/tasks.json` | 上电自动任务（`debug_mode:=false` 时默认加载） |
| 实机总启动入口 | `workspace_auv/src/uv_bringup/launch/real_bringup.py` | 一键拉起底层、控制、感知、任务 |
| 任务节点独立启动 | `workspace_auv/src/uv_task/launch/task_launch.py` | 支持 `debug_mode:=true` 空闲待命 |
| 主推视觉权重（960px） | `local_assets/models/sauvc_v3/v3_y11n_960_hires_ft_best.pt` | Jetson Orin AGX 请拷 `.pt`/`.onnx` 原生导出 `.engine` |
| 3D 定位与空间围栏 | `workspace_auv/src/uv_perception/uv_perception/position.py` | 含 `class_odom_x_bounds_json` 与 `min/max_world_*` |
| 一键同步到 Orin | `scripts/deploy.sh` | `rsync` 增量同步源码到机载端 |

---

## 2. 实机调试：如何标定可活动区域（三层安全边界系统）

在小水池或新赛场实机下水前，**必须同时检查并配置三层安全边界**。只改 `tasks.json` 目标点而不改边界，极易导致 **势场被池壁斥力顶住不动**、**搜桶/搜门撞墙** 或 **`position.py` 把合法目标当成假阳性直接丢弃**。

### 2.1 坐标系与 `START` 原点约定

1. **机体与世界坐标系（NED）**：
   - `+X`：车头正前方（North）；
   - `+Y`：车体右侧（East）；
   - `+Z`：**竖直向下**（Down，深度越大值越大，水面 `≈ 0 m`）；
   - `Yaw (rz)`：俯视顺时针为正（度，范围 `(-180, 180]`）。
2. **`START` 原点（odom 系）**：
   - 执行 `start` 任务的瞬间，AUV 当前的平面位置与航向被锁存为 **odom 原点 `(0, 0)`、`yaw = 0°`**（深度 Z 仍取压力计绝对水深）。
   - 后续 `tasks.json` 中的所有 `target_x / target_y / bounds_xy / field_bounds_xy` 均在 **odom 系** 中定义。
3. **从物理水池测量到 odom 坐标的换算公式**：
   将 AUV 摆在出发位、机头朝向水池长边（作为 `+X`），用卷尺量出船体中心到四壁的物理距离：
   - 船尾到后壁净距 $L_{\text{back}}$，船头到前壁净距 $L_{\text{front}}$；
   - 船左舷到左壁净距 $W_{\text{left}}$，船右舷到右壁净距 $W_{\text{right}}$；
   - 留出池壁安全余量 $m_{\text{wall}}$（小池建议 `0.25–0.35 m`，赛场建议 `0.50 m`）：
     $$\text{bounds\_xy} = \big[\,-L_{\text{back}} + m_{\text{wall}},\;\; L_{\text{front}} - m_{\text{wall}},\;\; -W_{\text{left}} + m_{\text{wall}},\;\; W_{\text{right}} - m_{\text{wall}}\,\big]$$
   - 道具的 odom 坐标：正前方距离为 $+\Delta x$，右侧偏置为 $+\Delta y$，左侧偏置为 $-\Delta y$。

```text
物理池壁 (2m × 5m 示例，AUV 在 X_phys=0.8m, Y_phys=0.0m 执行 start)
Y_odom = -1.0m (左壁) ──────────────────────────────────────────────
                      │                                             │
   后壁 (-0.8m)       │  [AUV start (0,0)] ─── 2.9m ──▶ [蓝桶 (2.9,0)] │ 前壁 (+4.2m)
                      │                                             │
Y_odom = +1.0m (右壁) ──────────────────────────────────────────────
   安全可活动矩形 bounds_xy ≈ [-0.5, +3.7, -0.7, +0.7]
```

### 2.2 第一层：`tasks.json` 导航围栏（势场 / 切线规划）

在 `field_navigate`、`approach_blue_drum`、`bump_flare`、`reacquire_ball`、`surface_in_square` 中：

- **`bounds_xy`（`field_navigate`）/ `field_bounds_xy`（其余任务）**：
  直接指定 **odom 系** 矩形围栏 `[xmin, xmax, ymin, ymax]`。**它的优先级高于 `pool_bounds_map` / `field_pool_bounds_map`**。实机小池调试**强烈建议显式填写 `bounds_xy` / `field_bounds_xy`**，避免 `map_to_odom` 转换或默认 50×25 m 赛场坐标带来偏差。
- **`robot_radius_m` / `field_robot_radius_m`**（默认 `0.45` / `0.50 m`）：
  切线规划器（`tangent_graph`）会把 `bounds_xy` 再向内缩进 `robot_radius_m`。
- **`wall_repulsion_range_m` / `field_wall_repulsion_range_m`**（默认 `1.4 m`）：
  注意！在 2 m 宽的小池中，左右池壁各 `1.4 m` 的斥力范围会完全重叠。因此 **2 m 窄池调试时，要么把 `use_field_nav` 设为 `false`（走直线定点），要么将 `field_wall_repulsion_range_m` 缩到 `0.30–0.40 m`、`field_robot_radius_m` 设为 `0.30 m`**。

### 2.3 第二层：各任务内部搜索范围与深度红线

即使关闭了势场，子任务内部的“搜目标动作”也会主动移动或下潜。下水前必须检查下表参数：

| 任务 | 水平活动范围限制参数 | 深度红线 / 安全参数 | 小池必调建议 |
| :--- | :--- | :--- | :--- |
| `dive_calibrate` | 原地，仅微摆头 `yaw_sweep_deg` | `target_depth`（硬钳位不超深） | `target_depth: 0.55–0.70` |
| `pass_gate` | `gate_x_bounds`、`search_min_y`、`search_max_y`、`search_sweep`、`search_expand`、`pass_distance` | 沿用进入深度 | 小池收紧 `search_min_y/max_y` 与 `search_sweep`，缩短 `pass_distance` |
| `drop_beacon` | `drum_line_scan_enabled`、`drum_line_scan_span_m`、`down_search_radius`、`down_search_step` | `align_depth`、`drop_depth`、`down_search_depth` | **必须设 `drum_line_scan_enabled: false`**（7 m 横扫在 2 m 池会撞墙）；`down_search_radius: 0.5` |
| `reacquire_ball` | `down_search_radius`、`down_search_step`、`arrive_tol_m` | `transit_depth`、`align_depth`、`hover_depth`、`down_search_depth`、`actuate_servo` | 机械臂展开末端比机体低 `~0.33 m`，`hover_depth` 从 `0.70–0.75 m` 起步；首次标偏置设 `actuate_servo: false` |
| `bump_flare` | `min_flare_x`、`spiral_max_radius`、`retreat_distance` | `transit_depth`、`bump_depth` | 缩紧 `spiral_max_radius` 与 `retreat_distance` |
| `surface_in_square` | `target_x`、`target_y` | `transit_depth`、`surface_depth` | 确认 `surface_depth >= 0.05` 防推进器空转 |

### 2.4 第三层：`position.py` 感知空间围栏（小池实机头号大坑！）

`uv_perception/position.py` 默认内置了 **SAUVC 2027 50×25 m 赛场规则围栏**，在三角化 3D 坐标时会硬性剔除超出范围的物体：

- **`class_odom_x_bounds_json` 默认值**：
  - `0`（蓝桶）& `4`（红桶）：`[18.0, 26.0]`
  - `2`（绿门柱）& `3`（红门柱）：`[10.0, 14.0]`
  - `6`（橘黄旗）：`[4.0, 8.0]`
  - `1, 5, 7`（三色立标）：`[12.5, 22.0]`
- **`min_world_x / max_world_x / min_world_y / max_world_y / min_world_z / max_world_z` 默认值**：
  `x ∈ [-2.0, 52.0]`、`y ∈ [-14.5, 14.5]`、`z ∈ [-0.3, 2.8]`。

**后果**：如果你在 **2×5×1.6 m 小池** 里把蓝桶放在 `odom_x = 2.9 m`，而没有覆盖 `class_odom_x_bounds_json`，`position.py` 会把所有蓝桶 3D 定位全部拒收！

**实机小池覆盖方法**（推荐拆终端启动 `perception` 以便随时调围栏与权重）：

```bash
# 终端 1：先起底盘控制与硬件管理，暂不起自带 AI 和自动任务
ros2 launch uv_bringup real_bringup.py enable_ai:=false enable_task:=false

# 终端 2：单独启动视觉检测（指定 960px 权重，或导出的 .engine 配合 imgsz:=960）
ros2 run uv_perception vision --ros-args \
  -p sim_mode:=false \
  -p model_path:=/home/nvidia/YouLong_AUV_Control_System/local_assets/models/sauvc_v3/v3_y11n_960_hires_ft_best.pt \
  -p imgsz:=960

# 终端 3：单独启动 3D 定位，清空赛场 odom_x 限制并收紧为小池物理包络
ros2 run uv_perception position --ros-args \
  -p class_odom_x_bounds_json:='{}' \
  -p min_world_x:=-1.5 -p max_world_x:=5.5 \
  -p min_world_y:=-1.5 -p max_world_y:=1.5 \
  -p min_world_z:=-0.2 -p max_world_z:=1.6
```

> ⚠️ **TensorRT `.engine` 注意事项**：Ultralytics `.engine` 文件的 `overrides` 不包含 `imgsz`，若在 Orin AGX 上加载 960px `.engine`，**务必显式传入 `-p imgsz:=960`**，否则 `vision.py` 会回退到 `640`。

### 2.5 2×5×1.6 m 小池完整标定示例

假设水池净尺寸 `长 5.0 m × 宽 2.0 m × 水深 1.6 m`：
1. **布置**：AUV 放在池尾中线（距后壁 `0.8 m`，距左右壁各 `1.0 m`），机头正对前壁执行 `start`；蓝桶放在前方 `2.9 m` 处（物理距后壁 `3.7 m`，距前壁留 `1.3 m` 净空）。
2. **坐标换算**：
   - 出发点：`odom = (0.0, 0.0)`
   - 蓝桶位置：`target_x = 2.9, target_y = 0.0`（测横向对准时可摆到 `±0.20 m`）
   - `field_bounds_xy`（留 `0.3 m` 墙距）：`[-0.5, 3.9, -0.7, 0.7]`
   - 深度规划：巡航/搜索 `0.55–0.65 m`，投球 `drop_depth = 0.80 m`，抓球 `align_depth = 0.60 m` → `hover_depth = 0.75 m`（机械臂展开约下探 `0.33 m`，末端在 `1.08 m` 水深附近，离 `1.6 m` 池底留足余量）。

---

## 3. 如何完成“单个任务”或“某几个串联任务”的实机调试

### 3.1 推荐启动流程（安全、免反复重启底层）

> ⚠️ 注意：`real_bringup.py` 在 `enable_task:=true` 且 `enable_llm_agent:=false` 时，会自动传 `debug_mode:=false`，导致 `task_runner` 一启动就立刻执行默认 `tasks.json` 满场跑！
> **实机分段调试务必把 `task_runner` 拆出来以 `debug_mode:=true` 启动。**

```bash
# 终端 1（或复用上面的实机底盘终端）：启动控制与感知，关闭自动任务
ros2 launch uv_bringup real_bringup.py enable_task:=false

# 终端 2：以 debug_mode:=true 启动 task_runner（加载后原地待命，不会自动执行 tasks.json）
ros2 launch uv_task task_launch.py debug_mode:=true
```

### 3.2 三种触发与调试方式

#### 方式 A（最推荐）：另存独立调试 JSON + `/task/run` 绝对路径

把调试配置保存为独立文件（如 `/tmp/tasks_drop_only.json` 或 `~/debug_tasks/tasks_reacquire.json`），**不要直接污染主 `tasks.json`**，通过 `/task/run` 服务下发：

```bash
# 启动指定 JSON 任务链（注意 task_name 必须是绝对路径）
ros2 service call /task/run uv_msgs/srv/RunTask \
  "{start: true, task_name: '/home/nvidia/debug_tasks/tasks_drop_only.json'}"

# 实时查看进度与黑板状态
ros2 topic echo /task/status
ros2 topic echo /task/mission_state

# 随时急停（立即取消当前 Action 并停止后续任务）
ros2 service call /task/stop std_srvs/srv/Trigger
```

#### 方式 B：直接编辑主 `tasks.json`（适合赛场最终定稿）

编辑 `workspace_auv/src/uv_task/config/tasks.json` 后：
- 若工作区是用 `colcon build --symlink-install` 构建的，修改立即生效；
- 若未用 `--symlink-install`，`task_runner` 实际读的是 `install/` 下的拷贝，需要重编：`colcon build --packages-select uv_task --symlink-install`。

#### 方式 C：单条命令点动 `/task/exec`

在 `debug_mode:=true` 下可不写 JSON 文件，直接点动任意单条任务（例如先 `start`，再 `setz`，再测单个动作）：

```bash
# 1. 初始化原点
ros2 service call /task/exec uv_msgs/srv/ExecTask \
  "{task_name: 'start', params_json: '{}', timeout: 5.0}"

# 2. 下潜定深 0.65m
ros2 service call /task/exec uv_msgs/srv/ExecTask \
  "{task_name: 'setz', params_json: '{\"z\": 0.65}', timeout: 25.0}"

# 3. 退离折返（如转 180 度回起点）
ros2 service call /task/exec uv_msgs/srv/ExecTask \
  "{task_name: 'setxyzrz', params_json: '{\"x\": 0.2, \"y\": 0.0, \"z\": 0.65, \"rz\": 180.0}', timeout: 40.0}"
```

### 3.3 裁剪任务链时的前置依赖与黑板规则

1. **必须以 `start` 开头**：否则 `basic_motion` 会拒绝运动（`odom origin not set`）。
2. **紧跟 `setz`（或 `dive_calibrate`）**：确保 AUV 先下潜到安全工作深度（DVL 盲区外且摄像头入水）再执行水平机动。
3. **单独调试 `reacquire_ball`（前面没有 `drop_beacon`）**：
   `reacquire_ball` 默认从黑板 `mission_state['dropped_drum_odom']` 读取目标桶坐标。单测抓球时黑板为空，**必须显式填入 `fallback_target_x`、`fallback_target_y` 和 `align_class_id: 0`**，否则会回退搜索全图或报错跳过。
4. **单独调试 `bump_flare`（前面没有 `read_apriltag_order`）**：
   不要依赖黑板 `flare_order`，直接写死 `flare_color`、`flare_class_id`、`target_x`、`target_y`（若保留 `order_index`，在黑板无 `flare_order` 时会自动使用显式 `flare_color`/`target_x/y`）。

### 3.4 四份开箱即用 JSON 调试模板

#### 模板 1：2×5×1.6 小池单测扔球（`tasks_small_pool_drop.json`）

```json
{
  "tasks": [
    {
      "name": "start",
      "params": {}
    },
    {
      "name": "setz",
      "params": {
        "z": 0.60
      }
    },
    {
      "name": "approach_blue_drum",
      "params": {
        "drum_class_id": 0,
        "min_confidence": 0.30,
        "target_x": 2.90,
        "target_y": 0.0,
        "search_depth": 0.60,
        "lift_depth": 0.60,
        "lift_before_dist": 1.2,
        "align_trigger_dist": 1.8,
        "max_drum_offset_from_preset": 1.5,
        "forward_overshoot_m": 0.6,
        "forward_max_dist_m": 3.5,
        "yaw_scan_enabled": true,
        "scan_trigger_dist": 1.8,
        "yaw_scan_angle_deg": 25.0,
        "use_field_nav": false,
        "approach_timeout": 90.0
      }
    },
    {
      "name": "drop_beacon",
      "params": {
        "align_class_id": 0,
        "align_depth": 0.60,
        "drop_depth": 0.80,
        "drop_offset_x": 0.30,
        "drop_offset_y": -0.045,
        "drop_settle_s": 1.0,
        "servo_id": 1,
        "angle_rad": 1.5708,
        "servo_reset_delay": 3.0,
        "servo_reset_angle": 0.0,
        "down_search_enabled": true,
        "down_search_radius": 0.5,
        "down_search_step": 0.35,
        "down_search_depth": 0.50,
        "down_search_timeout": 35.0,
        "drum_line_scan_enabled": false,
        "drop_post_open_wait_s": 3.0
      }
    }
  ]
}
```

#### 模板 2：2×5×1.6 小池单测抓球（`tasks_small_pool_reacquire.json`）

> 首次下水建议保持 `"actuate_servo": false` 先标定永磁铁投影偏置 `align_offset_x/y` 和安全深度，确认不顶池底后再改为 `true`。

```json
{
  "tasks": [
    {
      "name": "start",
      "params": {}
    },
    {
      "name": "setz",
      "params": {
        "z": 0.60
      }
    },
    {
      "name": "reacquire_ball",
      "params": {
        "transit_depth": 0.60,
        "align_depth": 0.60,
        "hover_depth": 0.75,
        "align_class_id": 0,
        "fallback_class_id": 4,
        "fallback_target_x": 2.90,
        "fallback_target_y": 0.0,
        "arrive_tol_m": 0.35,
        "transit_timeout_s": 90.0,
        "use_field_nav": false,
        "align_offset_x": 0.0955,
        "align_offset_y": -0.0889,
        "down_search_enabled": true,
        "down_search_radius": 0.5,
        "down_search_step": 0.35,
        "down_search_depth": 0.50,
        "down_search_timeout": 35.0,
        "pre_align_settle_s": 0.8,
        "hold_after_align_s": 2.0,
        "actuate_servo": false,
        "servo_id": 2,
        "servo_deploy_angle_rad": -1.45,
        "servo_stow_angle_rad": 0.0,
        "servo_reset_delay_s": 3.0
      }
    }
  ]
}
```

#### 模板 3：2×5×1.6 小池扔球 + 折返 + 抓球串联（`tasks_small_pool_drop_and_grab.json`）

> 流程：`start` → 下潜 → 接近蓝桶 → `drop_beacon` 投球（自动把桶坐标写入黑板 `dropped_drum_odom`）→ 抬升退回 `X=0.3 m` 并转头模拟离开区域 → `reacquire_ball` 自动读黑板返航对准抓球 → `setz` 浮出确认。

```json
{
  "tasks": [
    {
      "name": "start",
      "params": {}
    },
    {
      "name": "setz",
      "params": {
        "z": 0.60
      }
    },
    {
      "name": "approach_blue_drum",
      "params": {
        "drum_class_id": 0,
        "min_confidence": 0.30,
        "target_x": 2.90,
        "target_y": 0.0,
        "search_depth": 0.60,
        "lift_depth": 0.60,
        "lift_before_dist": 1.2,
        "align_trigger_dist": 1.8,
        "max_drum_offset_from_preset": 1.5,
        "forward_overshoot_m": 0.6,
        "forward_max_dist_m": 3.5,
        "use_field_nav": false
      }
    },
    {
      "name": "drop_beacon",
      "params": {
        "align_class_id": 0,
        "align_depth": 0.60,
        "drop_depth": 0.80,
        "drop_offset_x": 0.30,
        "drop_offset_y": -0.045,
        "drop_settle_s": 1.0,
        "servo_id": 1,
        "angle_rad": 1.5708,
        "servo_reset_delay": 3.0,
        "servo_reset_angle": 0.0,
        "down_search_enabled": true,
        "down_search_radius": 0.5,
        "down_search_step": 0.35,
        "down_search_depth": 0.50,
        "drum_line_scan_enabled": false,
        "drop_post_open_wait_s": 3.0
      }
    },
    {
      "name": "setxyzrz",
      "params": {
        "x": 0.30,
        "y": 0.0,
        "z": 0.60,
        "rz": 180.0
      }
    },
    {
      "name": "wait",
      "params": {
        "duration": 1.0
      }
    },
    {
      "name": "reacquire_ball",
      "params": {
        "transit_depth": 0.60,
        "align_depth": 0.60,
        "hover_depth": 0.75,
        "align_class_id": -1,
        "fallback_class_id": 4,
        "arrive_tol_m": 0.35,
        "transit_timeout_s": 90.0,
        "use_field_nav": false,
        "align_offset_x": 0.0955,
        "align_offset_y": -0.0889,
        "down_search_enabled": true,
        "down_search_radius": 0.5,
        "down_search_step": 0.35,
        "down_search_depth": 0.50,
        "pre_align_settle_s": 0.8,
        "hold_after_align_s": 2.0,
        "actuate_servo": true,
        "servo_id": 2,
        "servo_deploy_angle_rad": -1.45,
        "servo_stow_angle_rad": 0.0,
        "servo_reset_delay_s": 3.0
      }
    },
    {
      "name": "setz",
      "params": {
        "z": 0.25
      }
    }
  ]
}
```

#### 模板 4：单测过门或单测撞单杆最小裁剪模板

```json
{
  "tasks": [
    {
      "name": "start",
      "params": {}
    },
    {
      "name": "setz",
      "params": {
        "z": 0.70
      }
    },
    {
      "name": "pass_gate",
      "params": {
        "gate_x_bounds": [1.5, 4.0],
        "search_min_y": -0.6,
        "search_max_y": 0.6,
        "search_sweep": 0.5,
        "pass_distance": 2.5,
        "fallback_gate_y": 0.0,
        "blind_pass_on_fail": false
      }
    }
  ]
}
```

---

## 4. `tasks.json` 全任务、全参数中文详解手册

### 4.1 全局基础约定（YOLO 类别、黑板、AprilTag）

#### YOLO 类别 ID 映射（`SAUVC_2027_yolo11n.pt` / `v3_y11n_960_hires_ft_best.pt` 8 类）

| `class_id` | 类别名 | 物理对象 | 偏好相机 |
| :---: | :--- | :--- | :--- |
| `0` | `blue_drump` | 蓝桶（加分投球/抓球目标） | 下视 / 远距前视 |
| `1` | `blue_stick` | 蓝色立标 | 前视 |
| `2` | `gate_green_stick` | 绿色导航门柱 | 前视 |
| `3` | `gate_red_stick` | 红色导航门柱 | 前视 |
| `4` | `red_drump` | 红桶（3 只，基础分/扫线锚点） | 下视 / 远距前视 |
| `5` | `red_stick` | 红色立标 | 前视 |
| `6` | `yellow_flag` | 橘黄色障碍立标（需避让） | 前视 |
| `7` | `yellow_stick` | 黄色立标 | 前视 |

#### 任务黑板（`/task/mission_state`）与 AprilTag 映射

| 黑板字段 | 写入方 | 消费方 | 含义 |
| :--- | :--- | :--- | :--- |
| `gate_passed` | `pass_gate` | `read_apriltag_order` | 是否已过门 |
| `apriltag_id` / `flare_order` | `read_apriltag_order` | `bump_flare` | 读取到的 Tag ID (0~5) 及撞杆颜色顺序 |
| `bumped_flare_cids` | `bump_flare` | `FieldNavigator` | 已撞完的立标类别 ID（后续航渡不再排斥） |
| `dropped_drum_odom` / `dropped_drum_color` | `drop_beacon` | `reacquire_ball` | 实际投球桶的 odom 坐标与颜色 |
| `ball_reacquired` | `reacquire_ball` | 监控/日志 | 重捕获是否完成 |

AprilTag 36h11 解码表：`0→[red,yellow,blue]`、`1→[red,blue,yellow]`、`2→[yellow,red,blue]`、`3→[yellow,blue,red]`、`4→[blue,red,yellow]`、`5→[blue,yellow,red]`。

---

### 4.2 基础运动与工具任务速查

| 任务名 | `params` 示例 | 说明 |
| :--- | :--- | :--- |
| `start` | `{}` | 将当前位置设为 odom `(0,0)`、航向设为 `0°`（必为首条任务） |
| `setx` / `sety` / `setz` / `setrz` | `{"z": 0.85}` / `{"rz": 0.0}` | 单轴绝对定位（odom 系，`rz` 单位度） |
| `setxy` / `setxyz` / `setxyrz` / `setxyzrz` | `{"x": 1.0, "y": 0.0, "z": 0.8, "rz": 0.0}` | 多轴绝对定位 |
| `bmovex/y/z/rz/xy/xyz` | `{"dx": 1.0}` | 机体系增量移动（先不转头直接平移） |
| `wmovex/y/z/rz/xy/xyz` | `{"dx": 1.0, "dy": 0.5}` | 世界系（odom）增量移动 |
| `btravelx/y/z/xy/xyz`、`wtravel*` | `{"dx": 2.0, "dy": 1.0}` | **先转头朝目标方向，再前向直行**（长距比 `move` 快） |
| `bvelocity` / `wvelocity` / `bforce` / `wforce` | `{"vx": 0.3, ...}` | 开环/速度控制（不阻塞等待到位） |
| `stay` / `navigate` / `wait` | `{"duration": 2.0}` | 原地悬停 / 绝对导航 / 延时等待（秒） |

---

### 4.3 公共嵌入势场参数组（`use_field_nav` + `field_*`）

`approach_blue_drum`、`bump_flare`、`reacquire_ball`、`surface_in_square` 均内嵌了 `FieldNavigator`，当 `use_field_nav: true` 时使用以下统一参数（在 `field_navigate` 任务本身中去掉 `field_` 前缀）：

| 参数名 | 类型 | `tasks.json` 默认值 | 含义与调参建议 |
| :--- | :--- | :--- | :--- |
| `use_field_nav` | bool | `true` | 是否启用在线避障规划；**2×5 m 小池建议 `false`** |
| `field_planner_mode` | str | 源码默认 `'tangent_graph'` | `'tangent_graph'`（多圆切线最短路）\| `'quartic'`（负四次方势场）\| `'hpf'`（调和势场） |
| `field_step_dist_m` | float | `2.4` | 前瞻步长 [m]；小池若开启势场建议缩至 `0.5–0.8` |
| `field_robot_radius_m` | float | `0.5` | AUV 安全膨胀半径 [m]（含船体半宽与安全余量） |
| `field_adaptive_inflation` | bool | `true` | 是否按定位误差/质素自适应增大障碍物半径 |
| `field_k_sigma` | float | `1.6` | 不确定度膨胀倍数 |
| `field_max_extra_inflate_m` | float | `0.45` | 自适应额外膨胀上限 [m] |
| `field_repulsion_power` | float | `4.0` | 短程斥力衰减指数（仅 `quartic` 模式生效） |
| `field_repulsion_range_m` | float | `1.6` | 障碍物斥力截断净空 [m] |
| `field_wall_repulsion_range_m` | float | `1.4` | 池壁斥力截断净空 [m]（2 m 池必须缩小至 `0.3–0.4`） |
| `field_bounds_xy` | list[4] | 未写（源码 `None`） | **odom 系池壁硬边界 `[xmin, xmax, ymin, ymax]`**（优先级高于 `field_pool_bounds_map`） |
| `field_pool_bounds_map` | list[4] | `[0.0, 50.0, -12.5, 12.5]` | map 系赛场池壁 `[xmin, xmax, ymin, ymax]`，自动转 odom |
| `field_min_obstacle_quality` | float | `0.15` | 纳入避障的最低 `localization_quality`（过滤单射线鬼影） |
| `field_obstacle_max_age_s` | float | `12.0` | 障碍物缓存有效时长 [s] |
| `field_stall_timeout_s` | float | `6.0` | 航行停滞触发脱困兜底的超时 [s] |
| `field_yaw_mode` | str | `'tangent'` | `'tangent'`（朝路径切线转头前推）\| `'keep'`（锁定进入时航向） |
| `field_ignore_bumped_flares` | bool | 源码 `true` | 自动忽略黑板中已撞完的立标（防离杆画大弧） |

---

### 4.4 九大 SAUVC 2027 竞赛任务逐参数详解

#### 1) `dive_calibrate`（下潜 + 时间戳自校准，`time_sync_calibrator.py`）

| 参数名 | 类型 | 默认值 | 含义与调参建议 |
| :--- | :--- | :--- | :--- |
| `target_depth` | float | `0.85` | 目标下潜深度 [m]，同时是校准全过程**最大深度硬红线** |
| `target_yaw` | float | `0.0` | 校准结束后的目标航向 [deg] |
| `dive_timeout_s` | float | `35.0` | 下潜 `SET` 超时 [s] |
| `dive_calib_enabled` | bool | `true` | 是否在下潜过程做垂向速度-光流互相关校准 |
| `min_dive_delta_m` | float | `0.45` | 启用下沉校准所需的最小下潜行程 [m]（浅水自动降级跳过） |
| `yaw_calib_enabled` | bool | `true` | 到位后是否原地微摆头做角速度-光流校准 |
| `yaw_sweep_deg` | float | `10.0` | 原地微摆头幅度（`+sweep → -sweep → target_yaw`）[deg] |
| `yaw_step_timeout_s` | float | `8.0` | 单段摆头超时 [s] |
| `settle_after_dive_s` | float | `0.3` | 下沉到位后开始摆头前的稳定延时 [s] |
| `min_corr` | float | `0.65` | 采信互相关结果的最小归一化相关系数 `|r|` |
| `min_offset_s` | float | `-0.2` | 合法相机-位姿时间偏置下限 [s] |
| `max_offset_s` | float | `0.3` | 合法时间偏置上限 [s] |
| `default_offset_s` | float | `0.0` | 浑水/无纹理校准失败时的安全回退偏置 [s] |

#### 2) `field_navigate`（独立势场避障转场，`field_navigator.py`）

除公共势场组（去掉 `field_` 前缀的 `win_size_m`、`resolution_m`、`robot_radius_m`、`adaptive_inflation`、`k_sigma`、`max_extra_inflate_m`、`repulsion_power`、`repulsion_range_m`、`wall_repulsion_range_m`、`pool_bounds_map`、`step_dist_m`、`replan_period_s`、`min_obstacle_quality`、`obstacle_max_age_s`、`stall_timeout_s`、`yaw_mode`、`bounds_xy`、`planner_mode`）外，还包括：

| 参数名 | 类型 | 默认值 | 含义与调参建议 |
| :--- | :--- | :--- | :--- |
| `target_x` | float | `8.22` | 目标点 odom X [m] |
| `target_y` | float | `4.55` | 目标点 odom Y [m] |
| `target_z` | float | `0.85` | 目标深度 [m]（`null` 表示保持当前深度） |
| `arrive_tol_m` | float | `0.45` | 判定到达目标点的距离容差 [m] |
| `timeout_s` | float | `120.0` | 整体导航超时 [s] |
| `end_yaw_deg` | float | `0.0` | 到达后回正的目标航向 [deg]（交接给 `pass_gate`） |
| `win_size_m` | float | `16.0` | 局部滑窗边长 [m] |
| `resolution_m` | float | `0.25` | 栅格分辨率 [m] |
| `replan_period_s` | float | `0.35` | 滚动重规划周期 [s] |
| `min_obstacle_conf` | float | `0.35` | 纳入障碍物的最低 YOLO 置信度 |
| `goal_clear_radius_m` | float | `0.9` | 目标点周围免排斥半径 [m]（防止目标自身把船推开） |
| `stall_min_move_m` | float | `0.2` | 停滞判定最小净位移 [m] |
| `ignore_class_ids` | list | `[0, 4, 2, 3]` | 忽略不作为障碍物的类别（桶与门柱） |
| `prior_obstacles` | list | 源码 `()` | 可选先验虚拟障碍圈列表 `[{"x":..,"y":..,"radius":..,"class_id":6}]` |
| `stop_on_class_ids` | list | 源码 `()` | 前视看到指定类别达标即提前交接结束 |

#### 3) `pass_gate`（导航穿门，`gate_passer.py`）

**① 类别与感知滤波**

| 参数名 | 类型 | 默认值 | 含义与调参建议 |
| :--- | :--- | :--- | :--- |
| `gate_class_id` | int | `-1` | 单一门类别 ID；`-1` 表示用红/绿双门柱组合 |
| `gate_red_class_id` | int | `3` | 左红门柱主类别 ID |
| `gate_green_class_id` | int | `2` | 右绿门柱主类别 ID |
| `gate_red_alias_ids` | list | `[5]` | 远距红门柱易被误检为 `red_stick(5)` 时的别名列表 |
| `gate_green_alias_ids` | list | `[7]` | 远距绿门柱别名列表（`yellow_stick(7)`） |
| `gate_x_bounds` | list[2] | `[9.0, 14.8]` | 门柱合法 odom X 区间 [m]，过滤后方立标干扰；**小池必改** |
| `require_both_posts` | bool | `false` | `true`=必须同时见两柱；`false`=允许单柱+门宽推断 |
| `min_confidence` | float | `0.3` | 门柱最低检测置信度 |
| `filter_window` | int | `12` | 找门滑动窗口帧数 |
| `filter_min_hits` | int | `3` | 窗口内至少命中帧数 |
| `initial_observe_s` | float | `0.6` | 开始搜索前原地观察时长 [s] |

**② 转头扫视与横向搜索**

| 参数名 | 类型 | 默认值 | 含义与调参建议 |
| :--- | :--- | :--- | :--- |
| `yaw_scan_enabled` | bool | `true` | 横移前是否先原地左右转头找门 |
| `yaw_scan_angle_deg` | float | `45.0` | 转头扫视幅度 [deg] |
| `yaw_scan_hold_s` | float | `1.5` | 每个偏航角停留观察时长 [s] |
| `yaw_scan_timeout` | float | `18.0` | 转头扫视超时 [s] |
| `yaw_scan_min_hits` | int | `2` | 转头期确认找到门的最少命中帧数 |
| `search_sweep` | float | `2.5` | 首轮左右横移幅度 [m] |
| `search_expand` | float | `2.5` | 每轮递增横移幅度 [m] |
| `search_rounds` | int | `3` | 横移搜索总轮数 |
| `search_step` | float | `0.35` | 横移前瞻步长 [m] |
| `search_step_period` | float | `0.1` | 横移循环周期 [s] |
| `search_arrive_tol` | float | `0.2` | 到达横移端点的容差 [m] |
| `search_min_y` / `search_max_y` | float | `-8.0` / `8.0` | 搜索世界系 Y 上下限 [m]；**小池必收紧** |
| `search_timeout` | float | `45.0` | 搜索阶段超时 [s] |
| `search_retry_advance_m` | float | `1.5` | 整轮未见门时前移重搜步长 [m]（`0` 禁用） |
| `search_retry_max_advances` | int | `3` | 最多前移重搜次数 |
| `search_retry_move_timeout` | float | `35.0` | 前移重搜单次移动超时 [s] |
| `min_pass_distance` | float | `2.5` | 扣除前移量后的保底穿门前移距离 [m] |

**③ 缓存恢复、盲穿兜底与静态卡尔曼滤波**

| 参数名 | 类型 | 默认值 | 含义与调参建议 |
| :--- | :--- | :--- | :--- |
| `memory_max_entries` / `memory_max_age_s` | int / float | `120` / `30.0` | 门观测缓存条数与有效期 [s] |
| `return_to_seen_enabled` / `return_move_timeout` | bool / float | `true` / `15.0` | 丢门时是否折返上次见门位置及超时 [s] |
| `align_backoff_m` | float | `0.7` | 折返仍丢门时的后退扩视野距离 [m] |
| `blind_pass_on_fail` | bool | `true` | 对准失败时是否启用盲穿兜底 |
| `blind_pass_yaw_deg` | float | `0.0` | 盲穿时强设的航向角 [deg] |
| `fallback_gate_y` | float | `4.55` | 盲穿先验门中心 Y [m] |
| `blind_pass_min_count` / `blind_pass_max_std_m` | int / float | `3` / `0.25` | 盲穿采信视觉估计的最小点数与最大标准差 [m] |
| `use_static_kalman` | bool | `true` | 是否用逆方差加权静态卡尔曼融合门中心 |
| `kf_base_std_m` / `kf_dist_coeff` | float | `0.08` / `0.0001` | 测距方差模型 `base_std^2 + coeff * d^4` |
| `kf_gate_min_m` / `kf_gate_sigma` / `kf_reset_streak` | float/float/int | `0.8` / `3.0` / `5` | 离群新息门限与连续离群重置阈值 |

**④ 圆滑对门、门前对准与直穿参数**

| 参数名 | 类型 | 默认值 | 含义与调参建议 |
| :--- | :--- | :--- | :--- |
| `smooth_approach_enabled` | bool | `true` | 是否启用“提前锁门→斜向靠近→边横移边转正”圆滑对门 |
| `smooth_early_lock_min_count` / `smooth_early_lock_wait_s` | int / float | `2` / `2.5` | 提前锁门所需观测数与原地等待时长 [s] |
| `smooth_advance_step_m` / `smooth_advance_max_steps` | float / int | `0.45` / `12` | 朝门推进单步距 [m] 与最大步数 |
| `smooth_max_bearing_deg` | float | `40.0` | 推进阶段允许最大偏航角 [deg] |
| `smooth_transition_dist_m` | float | `3.5` | 距门小于此值开始边横移边转正 [m] |
| `smooth_blend_steps` / `smooth_blend_interval_s` | int / float | `6` / `0.25` | 转正插值步数与步间间隔 [s] |
| `smooth_step_timeout` / `smooth_pre_align_yaw_deg` | float | `12.0` / `0.0` | 单步超时 [s] 与预备穿门航向 [deg] |
| `gate_half_width` | float | `0.75` | 门半宽 [m]（标准门宽 1.5 m → 0.75 m） |
| `red_pole_on_left` / `allow_single_pole_align` | bool | `true` / `true` | 红柱在左侧(-Y)与单柱推断开关 |
| `align_pre_settle_s` / `align_settle_s` | float | `0.0` / `0.0` | 对准前后停稳延时 [s] |
| `align_observations` / `align_min_observations` | int | `60` / `5` | 精对准观测次数与丢目标保底观测次数 |
| `align_interval` / `align_ema_alpha` | float | `0.05` / `0.2` | 观测间隔 [s] 与 Y 目标 EMA 系数 |
| `align_max_missing_s` / `align_timeout` | float | `4.0` / `30.0` | 允许连续丢门时长 [s] 与对准总超时 [s] |
| `pass_distance` / `pass_timeout` | float | `4.5` / `90.0` | 穿门前移距离 [m] 与穿门超时 [s] |
| `pass_align_while_moving` / `pass_stream_step_m` | bool / float | `true` / `2.2` | 边穿门边修 Y 开关及流式步长 [m] |
| `pass_pre_align_enter_err_m` / `pass_pre_align_exit_err_m` / `pass_pre_align_max_hold_s` | float | 源码 `0.35` / `0.22` / `10.0` | 门前 3.5 m 内横向偏差过大时暂停前移居中防撞柱 |

#### 4) `read_apriltag_order`（过门后回看 AprilTag，`apriltag_order_reader.py`）

| 参数名 | 类型 | 默认值 | 含义与调参建议 |
| :--- | :--- | :--- | :--- |
| `tag_x` / `tag_y` | float | `0.4` / `0.0` | AprilTag 牌在 odom 系的预期坐标 [m] |
| `search_depth` | float | `0.85` | 回游读牌深度 [m] |
| `pre_wait_s` | float | `1.5` | 过门后等待裁判放牌时长 [s]（实机可加到 `10–15 s`） |
| `in_place_wait_s` | float | `0.4` | 掉头后先在原地观察读牌时长 [s] |
| `stop_x` | float | `1.2` | 最远回游停止 X [m] |
| `timeout_s` | float | `165.0` | 总读牌超时 [s] |
| `min_hits` | int | `3` | 同一 Tag ID 最少投票命中帧数 |
| `return_mode` | str | `'bypass_side'` | `'bypass_side'`（先横移绕门再回，防擦门柱）\| `'repass_center'`（沿门中线穿回） |
| `bypass_side_offset_m` | float | `2.2` | `bypass_side` 模式下先横移离开门柱的偏移量 [m] |
| `repass_clear_dist_m` | float | `2.8` | `repass_center` 模式下穿回确保出清门面的距离 [m] |
| `orange_flag_x` / `orange_flag_y` | float | `5.2` / `-4.0` | 橘黄障碍旗先验 odom 坐标 [m] |
| `orange_clearance_m` | float | `2.6` | 避让橘黄旗的安全走廊横向距离 [m] |
| `advance_step_m` / `step_period_s` | float | `1.8` / `0.25` | 边面向 Tag 边靠近的流式步长 [m] 与周期 [s] |
| `turn_timeout_s` | float | `18.0` | 掉头超时 [s] |
| `scan_angle_deg` | float | `22.0` | 抵达 `stop_x` 仍未见牌时的左右微扫角度 [deg] |
| `default_order` | list | `['red','yellow','blue']` | 超时未识别时的兜底撞杆顺序 |

#### 5) `approach_blue_drum`（接近蓝桶，`drum_approacher.py`）

除公共势场组（`use_field_nav` 及 12 个 `field_*`）外，还包括：

| 参数名 | 类型 | 默认值 | 含义与调参建议 |
| :--- | :--- | :--- | :--- |
| `drum_class_id` / `min_confidence` | int / float | `0` / `0.3` | 目标桶类别（0=蓝桶）及最低置信度 |
| `target_x` / `target_y` | float | `22.66` / `-8.88` | 预设蓝桶 odom 坐标 [m]；**小池必改** |
| `search_depth` / `lift_depth` | float | `0.85` / `0.8` | 搜桶深度与过桶抬升防撞深度 [m] |
| `lift_before_dist` | float | `2.0` | 全程未见桶时，距预设目标多远开始抬升 [m] |
| `align_trigger_dist` | float | `2.8` | 距桶多近后停船做精密 Yaw 对准 [m] |
| `cruise_yaw_ema` / `max_yaw_step_deg` | float | `0.2` / `8.0` | 远距巡航航向平滑系数与单帧跳变限制 [deg] |
| `max_drum_offset_from_preset` | float | `4.0` | 视觉 3D 估计相对预设点的最大允许偏差 [m] |
| `stop_before_drum` | float | `0.0` | 相对桶中心提前停船距离 [m]（`0`=停正上方） |
| `filter_window` / `filter_min_hits` | int | `10` / `3` | 确认看到蓝桶的滑动窗口与最少命中数 |
| `advance_step` / `step_period` / `arrive_tolerance` | float | `1.6` / `0.1` / `0.25` | 推进步长 [m]、循环周期 [s]、到达容差 [m] |
| `approach_timeout` / `depth_timeout` / `final_move_timeout` | float | `180` / `45` / `120` | 接近/调深/最后直行超时 [s] |
| `forward_lookahead_m` | float | `1.8` | 锁 Yaw 直推下视找桶的前瞻步长 [m] |
| `forward_watch_down` / `down_confirm_hits` | bool / int | 源码 `true` / `2` | 锁 Yaw 直推时由下视看到蓝桶即刻刹车 |
| `forward_overshoot_m` / `forward_max_dist_m` | float | 源码 `2.0` / `9.5` | 直推最大超出裕量与硬上限距离 [m] |
| `align_pre_settle_s` / `align_observations` / `align_interval` | float/int/float | `0.0` / `20` / `0.1` | 停稳等待 [s]、精密对准次数与间隔 [s] |
| `align_ema_alpha` / `align_max_missing_s` / `align_timeout` | float | `0.25` / `2.5` / `30.0` | 对准 Yaw 平滑、丢目标容忍与超时 |
| `yaw_scan_enabled` / `scan_trigger_dist` | bool / float | `true` / `3.0` | 近距未见桶时原地左右张望找桶 |
| `yaw_scan_angle_deg` / `yaw_scan_hold_s` / `yaw_scan_min_hits` / `yaw_scan_timeout` | float/float/int/float | `40` / `1.2` / `2` / `10` | 张望幅度、停留、命中数与超时 |
| `position_override_enabled` | bool | `true` | 允许 `/perception/objects` 高质量定位突破 `max_drum_offset_from_preset` |
| `position_override_min_quality` / `position_override_min_obs` / `position_override_max_offset` / `position_override_max_age` / `position_override_agree_radius` | float/int/... | `0.45`/`6`/`8.0`/`5.0`/`1.5` | 覆盖先验的质量、观测数、最大偏置、有效期与一致性半径门限 |

#### 6) `drop_beacon`（下视精对准与投球，`task_runner.py`）

| 参数名 | 类型 | 默认值 | 含义与调参建议 |
| :--- | :--- | :--- | :--- |
| `align_class_id` | int | `0` | 下视双目对准目标类别（`0`=蓝桶，`<0` 跳过对准直接投） |
| `align_depth` | float | `0.7` | 下视对准深度 [m]（浅池需抬高以扩大桶视野） |
| `drop_depth` | float | `0.95` | 投球下潜深度 [m]（贴近桶口防侧流吹偏） |
| `drop_offset_x` / `drop_offset_y` | float | `0.3` / `-0.045` | **投球机构相对机体系中心偏置 [m]**（池底标尺实测标定） |
| `drop_settle_s` | float | `1.0` | 下潜到 `drop_depth` 后开仓前原地稳态时长 [s] |
| `servo_id` / `angle_rad` | int / float | `1` / `1.5708` | 投球舵机号（`1`）及开仓角度 [rad]（90°） |
| `servo_reset_delay` / `servo_reset_angle` | float | `3.0` / `0.0` | 开仓后延时收回 [s] 与收回角度 [rad] |
| `drop_post_open_wait_s` | float | `3.5` | 开仓后原地悬停等球落稳时长 [s]（防尾流吹走球） |
| `down_search_enabled` | bool | `true` | 下视失锁时是否小半径兜底搜桶 |
| `down_search_radius` / `down_search_step` | float | `2.5` / `1.2` | 兜底搜桶最大半径与步长 [m]（**小池必改 `0.5`/`0.35`**） |
| `down_search_depth` / `down_search_min_hits` | float / int | `0.5` / `2` | 搜桶深度 [m]（抬高扩视野）与最少命中数 |
| `down_search_timeout` / `down_search_arrive_tol` / `down_search_hold_s` | float | `60.0` / `0.35` / `0.0` | 搜桶超时、航点容差与悬停观察时长 |
| `drum_line_scan_enabled` / `drum_line_scan_span_m` / `drum_line_scan_timeout_s` | bool/float/float | `true` / `7.0` / `55.0` | 沿红桶线扫蓝桶开关与跨度（**2 m 池必须 `false`**） |
| `fallback_align_class_id` / `fallback_min_quality` | int / float | `4` / `0.35` | 蓝桶实在找不到时降级投红桶(4)的最低定位质量 |

#### 7) `bump_flare`（三色立标顺序撞击，`flare_bumper.py`）

除公共势场组（`use_field_nav` 及 12 个 `field_*`）外，还包括：

**① 目标调度与高度**

| 参数名 | 类型 | 默认值 | 含义与调参建议 |
| :--- | :--- | :--- | :--- |
| `order_index` | int | `0`（依次 `0,1,2`） | 从黑板 `flare_order` 读取第几个颜色 |
| `flare_targets` | dict | `{blue, red, yellow}` | 三色立标预设字典，按 `flare_order[order_index]` 自动切换 `class_id` 与 `target_x/y` |
| `flare_color` / `flare_class_id` | str / int | `'red'` / `5` | 未用黑板顺序时的显式颜色与类别（蓝1/红5/黄7） |
| `target_x` / `target_y` | float | `17.21` / `5.36` | 显式目标立标 odom 坐标 [m] |
| `transit_depth` / `bump_depth` | float | `0.85` / `1.15` | 远距巡航深度与撞标深度 [m] |
| `min_confidence` / `min_flare_x` | float | `0.28` / `12.5` | 最低置信度与过滤门柱的最小 odom X [m] |
| `allow_any_stick_fallback` | bool | `true` | 近距目标颜色漏检时是否允许任意竖直杆类别兜底 |

**② 接近、3 m 定点观测与精对准**

| 参数名 | 类型 | 默认值 | 含义与调参建议 |
| :--- | :--- | :--- | :--- |
| `align_trigger_dist` / `scan_trigger_dist` | float | `3.0` / `3.0` | 停船下潜观测与触发搜索的距离 [m] |
| `look_hold_s` / `look_min_hits` | float / int | `1.2` / `2` | 看向先验/预测坐标时的停留时长与命中阈值 |
| `tracked_min_quality` / `tracked_max_age_s` / `tracked_yaw_min_diff_deg` | float | `0.15` / `120.0` / `8.0` | 采信 `/perception/objects` 预测坐标的质量、有效期与转向触发角 |
| `max_flare_offset_from_preset` | float | `4.5` | 视觉 3D 估计相对预设点的最大偏差 [m] |
| `align_while_moving` / `advance_step` | bool / float | `true` / `1.6` | 边走边对准开关与推进步长 [m] |
| `align_pre_settle_s` / `align_observations` / `align_min_observations` | float/int/int | `0.0` / `25` / `10` | 停稳等待 [s]、观测次数与丢标保底观测数 |
| `align_interval` / `align_ema_alpha` | float | `0.12` / `0.2` | 观测间隔 [s] 与 Yaw 平滑系数 |

**③ 撞击执行、三路撞击确认、螺旋兜底与脱离**

| 参数名 | 类型 | 默认值 | 含义与调参建议 |
| :--- | :--- | :--- | :--- |
| `bump_overshoot` | float | `0.45` | 撞击穿透余量 [m] |
| `bump_servo_enabled` / `bump_servo_gain` | bool / float | `true` / `0.25` | 撞击途中弱视觉闭环锁中开关与 EMA 增益 |
| `unseen_confirm_enabled` / `unseen_confirm_dist_m` / `unseen_center_norm_x` | bool / float / float | `true` / `1.0` / `0.35` | 实机判据：正中消失后继续前冲 `1.0 m` 仍不见即判撞倒 |
| `jerk_confirm_enabled` / `jerk_ratio_thresh` / `jerk_window_s` | bool / float / float | `true` / `8.0` / `1.0` | 动力学判据：减速度突变超过 1s 均值 8 倍即判撞上 |
| `jerk_min_decel` / `jerk_min_prev_speed` / `jerk_min_speed_drop` | float | `0.18` / `0.08` / `0.09` | 防误报的最小减速度、前速与骤降门限 |
| `stall_confirm_enabled` / `contact_detect_dist` / `contact_stall_s` | bool / float / float | `true` / `0.9` / `1.2` | 物理停滞判据：近距受阻持续 `1.2 s` 判撞上 |
| `retreat_distance` / `lift_clear_on_hit` | float / bool | `1.2` / `true` | 撞完倒车脱离距离 [m] 与确认撞上后是否抬升越过标杆 |
| `spiral_fallback_enabled` / `spiral_start_radius` / `spiral_max_radius` / `spiral_radius_step` / `spiral_angle_step_deg` / `spiral_timeout` / `spiral_waypoint_timeout` | bool/float... | `true` / `0.3` / `1.2` / `0.35` / `45.0` / `45.0` / `8.0` | 未确认物理接触时的渐扩螺旋扫撞兜底参数 |

#### 8) `reacquire_ball`（扔球后重捕获抓球，`ball_reacquirer.py`）

除公共势场组（`use_field_nav` 及 12 个 `field_*`）外，还包括：

| 参数名 | 类型 | 默认值 | 含义与调参建议 |
| :--- | :--- | :--- | :--- |
| `transit_depth` / `align_depth` / `hover_depth` | float | `0.85` / `0.7` / `0.95` | 返航深度、下视对准深度、吸球悬停深度 [m]（**小池需浅化**） |
| `align_class_id` / `fallback_class_id` | int | `-1` / `4` | `<0` 自动按黑板 `dropped_drum_color` 选桶（默认 0 蓝桶）；`4` 备选红桶 |
| `fallback_target_x` / `fallback_target_y` | float | 源码 `None` | **单测抓球（无前置 `drop_beacon`）时必填的兜底目标 odom 坐标** |
| `target_min_quality` / `arrive_tol_m` / `transit_timeout_s` | float | `0.25` / `0.45` / `180.0` | 回退 `/perception/objects` 最低质量、到达容差与返航超时 |
| `align_offset_x` / `align_offset_y` | float | `0.0955` / `-0.0889` | **展开态永磁铁相对桶心的机体系偏置 [m]**（实机按池底刻度标定） |
| `down_search_enabled` / `down_search_radius` / `down_search_step` / `down_search_depth` / `down_search_min_hits` / `down_search_timeout` / `down_search_arrive_tol` / `down_search_hold_s` | bool/float... | `true`/`1.5`/`0.75`/`0.5`/`2`/`40.0`/`0.35`/`0.0` | 下视失锁兜底搜桶参数（**小池 `down_search_radius` 缩至 `0.5`**） |
| `pre_align_settle_s` / `hold_after_align_s` | float | `0.8` / `2.0` | 到达后先刹停稳态时长与抓后悬停时长 [s] |
| `actuate_servo` | bool | `true`（源码默认 `false`） | 是否驱动抓球舵机（**首次下水标偏置设 `false`**） |
| `servo_id` | int | `2` | 抓球机械臂舵机号（`servo2` → MCU `0x04`） |
| `servo_deploy_angle_rad` / `servo_stow_angle_rad` | float | `-1.45` / `0.0` | 机械臂展开吸球角度与收回角度 [rad] |
| `servo_reset_delay_s` | float | `3.0` | `>0` 时展开吸球后延时自动收回 [s] |

#### 9) `surface_in_square`（上浮区返航与上浮，`surfacing_zone.py`）

除公共势场组（`use_field_nav` 及 13 个 `field_*`）外，还包括：

| 参数名 | 类型 | 默认值 | 含义与调参建议 |
| :--- | :--- | :--- | :--- |
| `target_x` / `target_y` | float | `6.39` / `-20.81` | 上浮框中心 odom 坐标 [m] |
| `transit_depth` / `surface_depth` | float | `0.85` / `0.1` | 返航巡航深度与上浮目标深度 [m] |
| `pre_surface_settle_s` / `surface_hold_s` | float | `1.0` / `3.0` | 上浮前框下停稳时长与浮出后保持时长 [s] |
| `transit_timeout` | float | `240.0` | 跨池返航上浮区总超时 [s] |
