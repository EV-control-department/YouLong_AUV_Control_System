# SAUVC 精细场景 YOLO11n-seg 训练与接入（2026-10-22）

模型：`workspace_auv/src/datas/SAUVC_yolo11n_seg.pt`，YOLO11n-seg，11 类。
训练在 RTX 4060 Laptop GPU 上完成 50 轮，从 YOLO11n-seg 预训练权重微调。
本次训练用时约 26.5 分钟，不包括场景采集和测试。

## 数据与标注

共 2,200 张 Stonefish 相机原始视图，加 220 张由原始实例真值确认不含目标的背景裁切。
训练 1,694、验证 484、测试 242 张；按布局种子分开，相邻视图和派生裁切不跨集合。
随机化场地布局、水体和太阳方向；相机覆盖正反方向、近远距离、遮挡和截断。
训练原图为 640×480，水平视场 80°；实际 AUV 使用已有的前视/下视内参。

每个可见道具一个实例；红绿门柱独立，黑条纹归各自门柱，横梁/支脚作背景。
新场景中的整个导航门在采集副本中拆成独立标注身份，生产场景模型未重写。
保留 uint16 原始 mask，用细桥连接孔洞/分离轮廓导出 YOLO 单实例多边形。
对极细轮廓保留亚像素宽度，避免远处细杆只剩底座标签。
分割多边形与原始 mask 的重建 IoU 中位数为 1.0，5% 分位约 0.887；
少量极细、遮挡后不连通目标受轮廓桥接/量化影响更大，最小约 0.390。

## 独立测试结果

- 检测框 mAP50：79.46%；mAP50–95：63.39%。
- 实例 mask mAP50：70.88%；mAP50–95：45.42%。
- 测试批处理中的平均模型推理：4.35 ms/图，不等同于四路 ROS 总延迟。

| ID | 类别 | Box AP50 | Mask AP50 |
|---|---|---:|---:|
| 0 | blue_drump | 72.35% | 72.72% |
| 1 | blue_stick | 86.11% | 72.86% |
| 2 | gate_green_stick | 81.16% | 82.35% |
| 3 | gate_red_stick | 82.44% | 75.05% |
| 4 | red_drump | 86.23% | 84.91% |
| 5 | red_stick | 88.46% | 72.23% |
| 6 | yellow_flag | 79.81% | 72.88% |
| 7 | yellow_stick | 80.34% | 67.10% |
| 8 | golf_ball | 99.13% | 82.37% |
| 9 | start_frame | 20.82% | 0.07% |
| 10 | pinger | 97.19% | 97.19% |

起始框（start_frame）分割仍不可可靠使用：mask AP50 接近 0，不能把已训练 11 类等同于每类都已可靠。
该类细环形边界及水面视角仍需针对性数据和单独验证。桶口没有单独标注；整桶 mask 不等于桶口。
`yellow_flag` 是旧模型类别名，本场景对应橙色粗障碍物。

## 感知接入

- 所有实例显示 mask 和类别名称。
- 杆类使用 mask 中部中心线提供像素视线，其他道具保留框中心定义。
- 巡线阈值/几何处理按 `pipe` 类别名触发，不再把 SAUVC 的 class 3 红门柱当成管道。
- `/perception/instance_geometry` 输出可见面积、截断、中心线等诊断；已有 Detection 接口保留。
- 新增 golf_ball 的多实例关联；pinger 优先下视。
- 未取得有效位姿前不生成定位射线，避免用默认零坐标生成虚假物体位置。
- 新入口启用 basic_motion 的位姿发布，但不启动 Agent 自主任务。

## 运行与复现

```bash
bash scripts/sauvc_dataset/run_sim.sh
```

独立 ROS 域 98；前视标注流 `http://127.0.0.1:8091/front_annotated`，
下视标注流 `http://127.0.0.1:8091/down_annotated`。
Ctrl+C 清理本次启动的进程；不会按全局进程名杀死其他 ROS 域。

完整采集、训练和验收命令见 [操作说明](../../scripts/sauvc_dataset/README.md)。
感知与标签转换相关回归测试：22 项通过；`uv_perception` 已重新构建。

本机原始数据、统计、训练曲线和完整测试结果在 `datasets/sauvc_segment_v1/`，未纳入 Git。
权重为本机产物，也由 Git 忽略；复制到其他电脑时需单独带上。

## 实际相机验收

使用原精细场景和现有 AUV，沿真实 `Stonefish -> camera_relay -> vision` 链路输出，
通过仿真 respawn 服务分别把艇放到门前和蓝桶上方。
这验证识别接入，不是自主导航、穿门或投球测试。
最终结果见 `datasets/sauvc_segment_v1/runtime/live_verification.json`，
截图为同目录 `live_gate_seg.jpg`、`live_blue_drum_seg.jpg`。

最终复验通过：前视同帧红/绿门柱配对 24 帧；下视左右目各 22 次蓝桶 mask。
四路检测消息与有效位姿输入均正常，仿真识别预览保持运行。
没有用这些识别计数宣称自主穿门、投球或三维定位精度已验证。

## 整套自主任务入口

`./start.sh --restart` 现默认启动精细原场景、YOLO11n-seg、在线 Agent 和 8099 面板。
场景由 `scripts/sauvc_dataset/prepare_runtime.py` 组合，沿用无机身遮挡的下视相机；类别映射直接读取权重。
专用配置为 `blue_drum_cycle_detailed_profile.yaml` 和 `safety_limits_blue_drum_cycle_detailed.yaml`，
使用约米级的门/障碍/蓝桶位置提示，而非旧场景坐标。原精细池底约 1.2m，搜索深度 0.75m、
穿门深度 0.78m（比守卫深度上限浅 2cm），下视观察深度 0.2m。蓝桶粗略搜索区 (24,-5)，误差 2m。
可用 `MODEL_PATH`、`SCENARIO`、`MISSION_PROFILE`、`SAFETY_CONFIG` 覆盖；切回旧场景时应同时使用对应任务与安全配置。
Ctrl+C 或 `./start.sh --stop` 清理该 ROS 域下的整套系统。独立识别入口仍不启动自主任务。
