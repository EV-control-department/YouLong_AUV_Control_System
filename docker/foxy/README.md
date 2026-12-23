# YouLong AUV — ROS 2 Foxy Docker 迁移指南

由于远端仿真 **Xavier AGX (`192.168.10.63`)** 与实机 **Orin AGX** 均为 **ROS 2 Foxy (Ubuntu 20.04, Python 3.8)**，将本机仿真与开发环境迁移到 Foxy Docker 后：
- **本机 ↔ 远端 AGX / 实机** 实现 **100% 原生同版本 Foxy DDS 直连**（彻底消除 Jazzy↔Foxy `std::bad_alloc` 崩溃）；
- 所有 Python 3.8 类型、`float32[]` 严格校验、Foxy `rclpy` API 行为与实机完全一致；
- 编译产物写入独立的 `build_foxy/`、`install_foxy/`、`log_foxy/`，不破坏宿主 Jazzy 构建。

## 空间提醒
当前宿主 `/`（ext4）仅剩约 **`15 GB`**（`/media/origin/新加卷` 为 `ntfs3`，不支持 Docker `overlay2`）。本镜像选用精简版 **`ros:foxy-ros-base`**（比 `foxy-desktop` 省 ~2.5 GB），预计镜像占用 **`~6.5–7.5 GB`**，可勉强装下，但建议顺手清理部分无用缓存留出更多余量。

## 三步完成迁移

### 1. 宿主安装 Docker + NVIDIA Container Toolkit（一次性，需 sudo 密码）
```bash
sudo bash docker/foxy/setup_host.sh
newgrp docker   # 或重新登录桌面会话
```

### 2. 构建 Foxy + Stonefish 1.6.0 + CUDA PyTorch + Ultralytics 镜像
```bash
bash docker/foxy/build.sh
```

### 3. 在容器内编译 `workspace_auv` 与 `workspace_sim`
```bash
bash docker/foxy/run.sh bash docker/foxy/build_workspaces.sh
```

## 日常启动

### 进入交互式容器（自带 GPU + X11 + `--net=host` 原生 Foxy DDS）
```bash
bash docker/foxy/run.sh
```

### 在容器内启动单机仿真
```bash
export ROS_DOMAIN_ID=42
ros2 launch uv_sim_bringup sim_bringup.py \
  scenario_desc:=sauvc_2027_finals_sauv2026.scn \
  enable_task:=true \
  perception_model_path:=/ws/workspace_auv/src/datas/SAUVC_2027_yolo11n.pt \
  perception_down_camera_offset_z:=0.185
```

### 在容器内与远端 Xavier/Orin AGX 做原生 Foxy 分布式仿真
- 本机容器只跑 Stonefish + `uv_sim`：
  ```bash
  export ROS_DOMAIN_ID=42
  ros2 launch uv_sim_bringup sim_bringup.py \
    scenario_desc:=sauvc_2027_finals_sauv2026.scn \
    enable_mcu:=true enable_motion:=false enable_ai:=false enable_task:=false
  ```
- 远端 AGX 直接 `ROS_DOMAIN_ID=42` 原生订阅（如需走 Wi-Fi 传输双目大图，仍可保留 `scripts/distributed_sim_bridge.py` 的 JPEG 压缩通道，控制话题则可原生直连）。

## 已同步完成的 Foxy 兼容性修复
1. `workspace_sim/src/stonefish_ros2/CMakeLists.txt`：增加 `if(COMMAND rosidl_get_typesupport_target)` 分支，同时兼容 Foxy（`rosidl_target_interfaces`）与 Jazzy。
2. `workspace_auv/src/uv_perception/uv_perception/vision.py` 与 `uv_task` 下 8 个文件：补齐 `from __future__ import annotations`（兼容 Python 3.8）。
3. `workspace_auv/src/uv_task/uv_task/task_runner.py`：`_send_action_goal` 强制 `[float(v) for v in target]`（兼容 Foxy 严格 `float32[]` 校验）。
