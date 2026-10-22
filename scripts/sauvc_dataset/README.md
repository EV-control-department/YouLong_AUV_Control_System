# SAUVC 精细场景实例分割

每个物理道具作为独立实例。类别 0–7 与已有 SAUVC 权重兼容：

| ID | 类别 | 标注对象 |
|---|---|---|
| 0 | blue_drump | 蓝桶，包含可见内壁、外壁与底面 |
| 1 | blue_stick | 蓝色细杆，含底座 |
| 2 | gate_green_stick | 绿门柱，包含黑色条纹 |
| 3 | gate_red_stick | 红门柱，包含黑色条纹 |
| 4 | red_drump | 每只红桶各一个实例 |
| 5 | red_stick | 红色细杆，含底座 |
| 6 | yellow_flag | 橙色粗障碍物，保留旧模型类别名 |
| 7 | yellow_stick | 黄色细杆，含底座 |
| 8 | golf_ball | 每颗球各一个实例 |
| 9 | start_frame | 起始框，保留内部孔洞 |
| 10 | pinger | 桶内声源外壳，仅可见几何 |

门横梁和门柱支脚作背景；细杆自己的底座属于细杆。没有对泳池、建筑和扶梯训练类别。

## 生成、采集和训练

在仓库根目录、可访问本机 CUDA / X11 的终端中运行：

```bash
source /opt/ros/jazzy/setup.bash
source workspace_sim/install/setup.bash
source workspace_auv/install/local_setup.bash
export DISPLAY=:1 XAUTHORITY=/run/user/1000/gdm/Xauthority
export XDG_RUNTIME_DIR=/run/user/1000 ROS_DOMAIN_ID=97
export ROS_LOG_DIR=/tmp/youlong-seg-capture-ros
python3 scripts/sauvc_dataset/prepare.py
python3 scripts/sauvc_dataset/capture.py --per-layout 220
python3 scripts/sauvc_dataset/add_backgrounds.py
python3 scripts/sauvc_dataset/train.py --epochs 50 \
  --pretrained /absolute/path/to/yolo11n-seg.pt
```

默认产物在 `datasets/sauvc_segment_v1/`，数据和权重不入 Git。
10 个随机布局按种子拆分：0–6 训练、7–8 验证、9 测试；每布局 220 张。
额外从各集合内部裁出 10% 的纯背景负样本，要求原始实例真值确认裁切区域没有任何目标；
不跨布局划分借用图像。完整版本共 2,420 张（训练 1,694、验证 484、测试 242）。
采集只改变相机位姿，球暂时固定，避免采集期间掉落导致标注漂移。
原始场景资产保持原状。随机化物体布局、光源和 Jerlov；相机覆盖不同距离、方向和截断。
采集分辨率 640×480，水平视场 80°；运行时 AUV 使用原有前视/下视相机内参。

采集使用同位姿 RGB 与 uint16 实例相机，要求时间戳差小于 25 ms。
实例编号根据本机 Stonefish 运行时建立，并用物体世界中心的相机投影独立验证。
换 Stonefish 版本后必须重新核验编号，不能盲用映射。
`masks/` 保留原始实例真值；`labels/` 每实例一行多边形。
孔洞和遮挡形成的不连通部分用细桥连接轮廓；训练前从无损 mask 重导标签并记录重建 IoU。
可见像素少于 16 或无法构成多边形的实例不导出训练标签。

训练固定为 YOLO11n-seg、CUDA、640、batch 12、最多 50 轮，早停 patience 12。
脚本检查标签范围、各划分类别覆盖和跨集合图像重复。
`training_report.json` 记录独立测试结果；`runs/yolo11n_seg/weights/best.pt` 是训练权重。
通过训练与测试后复制为 `workspace_auv/src/datas/SAUVC_yolo11n_seg.pt`。
同目录 `.json` 元数据保存类别、数据统计和测试结果。

## 仿真识别

```bash
bash scripts/sauvc_dataset/run_sim.sh
```

此入口使用精细原场景、现有 AUV 和避开机身遮挡的下视相机，独立 ROS 域 98。
启动仿真、相机转发、位姿发布和感知，不启动自主任务，也不改变现有 Agent 任务配置。
可用 `MODEL_PATH` 指定其他权重，类别映射从权重中读取。

图像流：`http://127.0.0.1:8091/front_annotated` 与 `/down_annotated`。
本入口用 `YOULONG_MJPEG_PORT=8091`、`YOULONG_GORTC_HTTP_PORT=1985`，避开普通入口的端口。

ROS 检测仍发布到 `/perception/detection/{front,down}_{left,right}`。
全部类别显示分割 mask；杆类的像素视线取 mask 中部中心线，桶保留框中心定义。
`/perception/instance_geometry` 发布每帧类别、面积、截断和中心线质量等几何信息。
该新诊断话题不替代 Agent 原有观察接口，现有定位使用 Detection 的 pixel_x/pixel_y。
巡线特例只作用于类别名称 `pipe`，不再把 SAUVC 的 class 3 红门柱当作管道。
未收到有效位姿前，position 不积累射线或输出以默认零坐标计算的位置。
球按最多三个同类实例关联；原有红桶关联规则保留。
整桶 mask 不等同于桶口检测，检测成绩也不证明自主穿门/投球成功。
