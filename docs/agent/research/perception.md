# 感知/视觉接口事实调研（AUV「相机-视觉 LLM Agent」计划书输入）

> **调研范围**：ROS 2 Jazzy YouLong AUV 控制栈的感知侧（`uv_perception`）及其任务层消费者（`uv_task`），
> 目标是回答「相机图像怎么拿 / YOLO 检测与 3D 定位接口 / `_align_to_class` 到底怎么工作 / 巡线·箭头·ArUco
> 等专用感知 / 标定现状 / AGX 上取图开销」。
>
> **调研方式（重要）**：全程**只读**源码、文档与仓库内权重产物；**未启动** ROS/仿真/GUI，**未 build**，
> **未做任何 YOLO 推理**。唯一写入的文件是本文件。文中「实测」数字均转引仓库内已入库的记录，不是本次测得。
>
> **证据等级标记**（每条关键事实都带标记）：
> - 【代码事实】直接来自源码（本次阅读）。
> - 【产物事实】来自仓库内 `.pt` / 配置等产物静态解析（仅加载元数据，未推理）。
> - 【文档实测】仓库文档/devlog 中明确写下的运行/实测记录（注明出处与时间）。
> - 【静态推导】由代码常量/协议推算，未运行验证。
> - 【未验证推测】无直接证据，仅作风险提示。
>
> **锚点规范**：按仓库文档规范用 `path:symbol`（或 `path:符号/常量`），**不用行号**。

---

## 0. 一页结论（TL;DR，可直接摘进计划书）

1. **图像只有两条路**：仿真下是 ROS 图像话题（`/auv/*_cam/*`，`sensor_msgs/Image`）；**实机下没有任何 ROS
   图像话题**（原始帧留在 `vision` 进程内），实机唯一可拿图的方式是 `vision` 自带的 **本地 MJPEG `:8090`**
   （`/front`、`/down`、`/front_annotated`、`/down_annotated`，JPEG q80）。因此 Agent 取图的**跨模式统一接口是
   MJPEG HTTP 快照**，而不是 DDS 大图。证据：`workspace_auv/src/uv_perception/uv_perception/vision.py:VisionNode.__init__`、
   `vision.py:_process_frame`、`vision.py:_MjpegHandler.do_GET`、`workspace_auv/src/uv_perception/GO2RTC.md`。
2. **`/perception/annotated/*` 是全局缺口（B5）**：GUI 在等它、**没有任何发布者**；它只存在于「MJPEG 标注流」里。
   若计划书要复用这个名字，必须先加发布者（见 §1.3 三种补法及代价）。证据：`docs/interfaces/topic_contract.md §9`、
   `visualization/auv_visualizer.py:_annotated_cb`。
3. **YOLO 输出只有元数据**：`/perception/detection/{front,down}_{left,right}`（`DetectionArray`）+
   `/perception/line/*`（`LineState`）+ `/perception/aruco/ids`；**没有**检测框叠加图话题。
   常量：`conf=0.55`（模块常量，非参数）、pipe 类单独阈值 0.7、输入 `imgsz=640`。证据：`vision.py:_detect`、
   `vision.py:CONFIDENCE`、`workspace_auv/src/datas/WUURC2026_sim_719.pt`（【产物事实】`imgsz=640`）。
4. **类别表是最大的静默风险：仓库内存在 4 套互不一致的 class_id 语义**（两个 `.pt`、`position.CLASS_NAMES`、
   `vision.PIPE_CLASS_ID`/任务默认值/`tasks.json`）。默认权重 `WUURC2026_sim_719.pt` 是 **detect 模型**（不是分割），
   其类别顺序与 `position.CLASS_NAMES` 完全不同；因此默认部署下 `class_name` 会张冠李戴、`LineState` 永远
   `detected=False`。详见 §2.3（这条必须写进计划书的风险章）。
5. **3D 定位只有两条路，且不互相复用**：①`position` 节点多帧单目射线交会 → `/perception/objects`（10 Hz，
   **odom 系**坐标，`instance_id`，**只增不删**）；②`task_runner._triangulate`（下视左右目两射线交会，自己算，
   不读 `/perception/objects`）。①是唯一对外的「物体 3D 坐标」接口，但需要 AUV 运动产生视差、且条目的坐标在
   重新 START 后**仍是旧 odom 原点下的值**（不重置）。证据：`position.py:PositionNode._process_detection`、
   `position.py:_broadcast_objects`、`task_runner.py:_triangulate`。
6. **`_align_to_class` 不是「收敛式对准」，而是「固定 200 次微步推进」**：只看**下视**两路检测，用自行三角化
   （或单目兜底的「机器人位置 +0.1 m」**假点**）得到目标 XY；每轮发一条 `SET`（`timeout=0.02s`，服务端会超时、
   但会继续朝目标走），EMA α=0.08；**没有到达判据**，跑满 200 次后**无条件返回 True**（除非 `/task/stop` 或
   入口搜索失败）。它无法作为「已验证的对准物体能力」直接承诺给计划书。详见 §4。
7. **`_align_to_class` 的几何常量是过期的**：`task_runner` 从 `arrow_surfacer` 导入的下视内参是
   `1280×960, fx≈672.27, cx=640, cy=480`，而实际下视单目图像是 **1920×1080**（`position.CAM_PARAMS`、
   仿真场景、实机录像一致）。该不一致在改分辨率（commit a72852d，2026-09-13）时只同步了 `position.py`，
   **没有同步 `arrow_surfacer.py`/`line_follower.py`/`task_runner`**（【代码事实】+ `git log`），因此下视双目
   2-ray 三角化在像素空间上系统性错误；且仓库内**没有任何测试/GPU 验收记录**覆盖 `follow_line`/`arrow_surface`
   的这段几何。详见 §4.4、§8-R5。
8. **状态新鲜度有已知欠账**：`/basic_motion/pose_info` 设计 30 Hz、完整栈实测 **15.58 Hz**（B20，未修；还有
   p95 约 100–120 ms、最大 0.5–0.65 s 的空洞），而 `position`/`task_runner` 都拿它做 3D 射线/对准的位姿源。
   证据：`docs/interfaces/topic_rates.md §2`、`docs/roadmap.md` B20。
9. **标定为空**：相机内参/畸变系数全部留空 → 去畸变跳过；`position` 的内参是**由 HFOV 现算**（不是标定值），
   外参 offset 是「代码权威、未经实机复测」。证据：`vision.py:_init_undistort`、`position.py:CAM_PARAMS`、
   `docs/frames/extrinsics_reference.md §2`、`docs/frames/frame_convention.md §7`、N1 条。
10. **AGX 取图开销：仓库内没有任何吞吐/耗时实测**（`sil-gpu` 频率快照也仍是欠账）。可给的是成本结构：
    实机每帧固定成本 = V4L2 MJPG 解码 + **无条件**的 JPEG q80 重编码（供 MJPEG 流）+（模型加载后）YOLO 推理；
    12.4 MB/帧的下视拼接图走 DDS 是错误用法（RELIABLE、无 best-effort，慢消费者会积压）。
    具体数字必须上机测（方法见 §1.4）。证据：`docs/interfaces/topic_rates.md §3`、`workspace_sim/stonefish_notes.md`。

---

## 1. 图像从哪来（原始图像接口）

### 1.1 仿真（SIL）——有 ROS 图像话题

| 话题 | 类型/编码 | 分辨率 | 频率（设计/场景） | 发布者 | 订阅者 |
|---|---|---|---|---|---|
| `/sim/front_cam/{left,right}/image_color` | `sensor_msgs/Image`，**rgb8** | 1280×960（单目） | 20 Hz | `stonefish_simulator` | `camera_relay` |
| `/sim/down_cam/{left,right}/image_color` | `sensor_msgs/Image`，**rgb8** | 1920×1080（单目） | 30 Hz | `stonefish_simulator` | `camera_relay` |
| `/auv/front_cam/{left,right}` | 同消息**原样转发**，rgb8 | 1280×960 | 同单目帧率 | `camera_relay` | （无栈内订阅者） |
| `/auv/down_cam/{left,right}` | 同消息原样转发，rgb8 | 1920×1080 | 同单目帧率 | `camera_relay` | （无栈内订阅者） |
| `/auv/front_cam/stitched` | `sensor_msgs/Image`，**bgr8** | **2560×960**（左右并排） | ≤ 单目帧率（见下） | `camera_relay` | `vision`（仅 `sim_mode:=true`） |
| `/auv/down_cam/stitched` | 同上，bgr8 | **3840×1080** | ≤ 单目帧率 | `camera_relay` | `vision`（仅 `sim_mode:=true`） |

- 场景 `specs`：`workspace_sim/src/stonefish_ros2/Data/xunyun_fixed.scn:front_cam_left`（1280×960，hfov 57.19°，
  `rate="20.0"`）、`:down_cam_left`（1920×1080，hfov 87.19°，`rate="30.0"`）。
- 说明：sim 默认场景 `wuurc_murc_2026_auv.scn` 在文件末尾 **`<include file="xunyun_fixed.scn">`**，
  所以相机规格/外参就是 `xunyun_fixed.scn` 的；换场景（如 `canyon_*`）时相机配置与帧率要重新核对。
- 编码：Stonefish 相机图像是 **rgb8**（`workspace_sim/src/stonefish_ros2/src/stonefish_ros2/ROS2Interface.cpp:
  GenerateCameraMsgPrototypes`）；`camera_relay` 用 `cv_bridge` 转 `bgr8` 后再 `np.hstack` 拼接，
  所以 **stitched 是 bgr8、per-eye 是 rgb8**（`workspace_sim/src/uv_sim/uv_sim/camera_relay.py:_stitch_pair`）。
- 拼接频率：T5 起拼接在 **100 Hz 定时器 + dirty 标志**里做，每个新帧对最多拼一次（`camera_relay.py:
  RELAY_PERIOD_SECONDS=0.01`），所以 stitched 话题频率≈单目帧率，不再翻倍。证据：`workspace_sim/stonefish_notes.md §9`
  （"T5 起 `stitched` 的频率含义变了"）。
- **实际帧率远低于场景 rate**：GPU 会话历史实测 `down stitched` 仅 **14.5–16.4 Hz**（2026-09-16 devlog，
  pre-T5 双拼口径）、单眼约 **9.5 Hz**（`workspace_sim/stonefish_notes.md`：raw eye 话题被 RELIABLE+大图压到
  1.93 Hz，由 stitched 19 Hz 反推单眼 9.5 Hz，pre-T5）。**当前 sil-gpu 频率快照仍是欠账**
  （`docs/interfaces/topic_rates.md` 开头与 §1 只入库了 console 快照，console 引擎不渲染相机）。
  ⇒ 计划书里不要写"仿真相机 20/30 Hz 可用"，只能写"设计 20/30 Hz，历史实测约 8–10 Hz，需重测"。
- DDS 陷阱：相机与我们的所有发布者都是 **RELIABLE + VOLATILE**（无一条 best-effort，
  `docs/interfaces/topic_rates.md §3`）。单帧数据量：单目 1280×960×3≈3.69 MB / 1920×1080×3≈6.22 MB，
  stitched ≈7.37 MB / **12.44 MB**（【静态推导】）。Python 订阅者在大图 RELIABLE 话题上会严重丢帧/积压。

### 1.2 实机（REAL）——**没有任何 ROS 图像话题**

- `vision` 在 `sim_mode:=false`（默认，实机 `real_bringup.py` 显式传 `false`）下用 `cv2.VideoCapture` 直接抓
  V4L2：前视 `/dev/video0`、下视 `/dev/video2`（`vision.py:FRONT_CAMERA_DEVICE/DOWN_CAMERA_DEVICE`，
  可用参数 `front_cam_path`/`down_cam_path` 覆盖）。
- 采集请求值：前视 **2560×960**、下视 **3840×1080**（左右目并排，`vision.py:FRONT_CAPTURE_RESOLUTION/
  DOWN_CAPTURE_RESOLUTION`）；四字节码 **MJPG**（`CAP_PROP_FOURCC='MJPG'`，即相机内部 JPEG→USB→OpenCV 解码）；
  **没有设置 `CAP_PROP_FPS`** ⇒ 实机实际帧率由相机/驱动默认值决定（【代码事实】，未实测）。
- 请求分辨率只是请求：首次收帧会回读实际 shape 并与常量比对，不一致打 WARN（`vision.py:_capture_camera_loop`）。
- **帧不进 DDS**：原始/标注帧只更新进程内的 MJPEG 缓存（`_update_stream_frame`/`_update_annotated_stream`），
  ROS 上只有 `DetectionArray`/`LineState`/`Int32MultiArray` 等小消息。证据：`vision.py` 头部 docstring、
  `docs/perception.md`、`workspace_auv/src/uv_perception/GO2RTC.md`。
- 实机可拿到的「图像类」产物只有两个 HTTP 端点（都由 `vision` 提供）：
  - **本地 MJPEG `:8090`**（`_MjpegServer` + `_MjpegHandler`，`ThreadingHTTPServer`，`daemon_threads`）：
    `/front`、`/down`（原始，JPEG **q80**）、`/front_annotated`、`/down_annotated`（画框/画巡线后，JPEG q80；
    `stream_annotated` 参数可关）。注意：`enable_gortc:=false` 会**同时**关掉 MJPEG 服务与 go2rtc
    （`_start_mjpeg_server` 被包在 `if self._enable_gortc:` 里）。
  - **go2rtc `:1984`**（可选子进程）：从 `:8090` 拉流并对外提供 `front/down/front_annotated/down_annotated`
    的 WebRTC/HTTP 页面（`vision.py:_start_gortc`，配置写在 `/tmp/vision_go2rtc_<pid>.yaml`）；
    二进制不在仓库（`third_party/go2rtc/download_go2rtc.sh` 按 `uname -m` 下载 amd64/arm64），
    找不到时只 warn、MJPEG 仍可用（devlog 2026-09-16 有该记录）。
- MJPEG 缓存更新是**无条件**的：实机采集线程每读到一帧就做一次 `cv2.imencode('.jpg', q80)`
  （`_capture_camera_loop`→`_update_stream_frame`），与有没有观众无关。这是"随时能取图"的固定成本（§1.4）。

### 1.3 能否直接给 VLM/Agent 用？以及 `/perception/annotated/*` 缺口怎么补

**能用的图**：
- 仿真：`/auv/{front,down}_cam/{left,right}`（单目 rgb8，最省事）或 `/auv/*_cam/stitched`（bgr8，需自己按
  `mid = w//2` 拆）或同样的 MJPEG。
- 实机：**只有 MJPEG 的 JPEG 字节**。
- 对 VLM 最经济的统一做法：**HTTP GET `http://127.0.0.1:8090/<stream>`，从 multipart 流里取一帧 JPEG**
  （`Content-Type: multipart/x-mixed-replace; boundary=frame`，每帧带 `Content-Length`），直接 base64 交给
  VLM（无需先解码）；需要看检测框时换 `/front_annotated`。仿真/实机同一条代码路径。代价：等下一帧
  （≤1/实际帧率）+ 一次本地 HTTP 传输（JPEG 大小【未实测】，量级几百 KB/帧【未验证推测】）。
  该路径的**唯一代码依据**是 `vision.py:_MjpegHandler.do_GET` 与 `_wait_for_stream_frame`；仓库内**没有**
  Agent 侧客户端、也没有端到端测试。

**`/perception/annotated/{front,down}_{left,right}` 的缺口**（登记为 **B5**，`docs/interfaces/topic_contract.md §9`、
`docs/roadmap.md` B5）：
- 现状：类型 `sensor_msgs/Image`，**订阅者只有 GUI**（`visualization/auv_visualizer.py`，用 `SENSOR_DATA`
  best-effort QoS），**全局无发布者**。`vision` 明确"实机路径不创建/发布 ROS Image"（`vision.py` docstring）。
- 补法（按对现有架构的侵入程度排序）：
  1. **在 `vision` 内加 4 个发布者（推荐给"要填 B5"时用）**：`_process_frame` 里已经画好了
     `annotated_left/annotated_right`（`_draw_boxes` 的返回值），只差 `cv_bridge.cv2_to_imgmsg` + 4 个
     `create_publisher(Image, f'/perception/annotated/{ch}')`。建议用 **best-effort QoS**（匹配 GUI 与
     `docs/interfaces/topic_rates.md §3` 教训）并用参数（如 `publish_annotated_images`，默认 false）控制，
     避免实机默认把大图推上 DDS。代价：实机 4 路 BGR 大图（3.69/6.22 MB×4）按检测帧率走 DDS。
  2. **新增一个独立 relay 节点**（订阅 stitched 或 MJPEG→重发 Image）：不动 `vision`，但多一次解码+一次大图
     DDS，且要自己再画框（否则只是"原图"）；不推荐。
  3. **改 GUI 去读 MJPEG**：只解决可视化，不产生契约话题，Agent 也仍要自己解析 multipart；不推荐作为契约方案。
- **给 Agent 的建议**：不要为了 Agent 去填 B5；Agent 直接读 MJPEG 更便宜（§7 工具表 T1）。若计划书要求"ROS 内
  可订的标注图"，再按补法 1 做，并同步登记 `docs/interfaces/topic_contract.md`。

### 1.4 AGX 上的取图开销（成本结构 + 测法；**仓库内无实测**）

可确证的成本项（【代码事实】/【静态推导】）：

| 路径 | 成本项 | 量级/说明 |
|---|---|---|
| 实机采集 | 2×V4L2 **MJPG 解码** | 2560×960 + 3840×1080 / 帧；`cv2.VideoCapture.read()`（CPU） |
| 实机 MJPEG 服务 | **2×JPEG q80 重编码**（每相机每帧，无条件） | `cv2.imencode`（CPU）；即使无人看流也要付 |
| 实机标注流 | 每相机每"处理完的帧"再 1 次 q80 编码 | `_update_annotated_stream`（`stream_annotated:=false` 可省） |
| YOLO | 每帧 2 次推理（左、右目各一次），**全局一把 `_inference_lock` 串行** | 模型 2.6–2.9 M 参数、`imgsz=640`；两相机共抢这一把锁 |
| 数据采集（可选） | `save_dataset:=true` 时 q95 落盘 5 fps/相机 | 文档给 **≈9.5 MB/s ≈34 GB/小时**（`docs/node_parameters.md`） |
| Agent 取图（MJPEG 快照） | 本地 HTTP + 已有 JPEG 字节 | 无新增编码；若 VLM 直接吃 JPEG，**无需解码** |
| Agent 取图（订阅 DDS 大图） | RELIABLE 大消息传输 + Python `imgmsg_to_cv2` 拷贝 | 7.37/12.44 MB/帧量级；慢消费者会积压（RELIABLE 无 best-effort）；**不建议** |

**结论**：AGX 上「AI 取一张图」本身很便宜（可以复用已编码的 q80 JPEG），昂贵的是 `vision` 常驻的
解码/重编码与 YOLO 推理，以及"把大图塞进 DDS"。如果要给 VLM 传图，建议在 Agent 侧做缩放
（例如长边 ≤1024–1280【未验证推测：VLM 侧 token 成本最优值需实测】），不要直接把 3840×1080 原图给模型。

**建议的测量方法（计划书"验收项"可直接抄）**：
- 相机/检测频率：`ros2 run uv_sim camera_relay --ros-args -p log_rates:=true`（写者侧计数，仿真）；
  `ros2 topic hz` 在大图 RELIABLE 上**不可信**（`stonefish_notes.md`）。
- 单帧图像取图延迟：在 `vision` 的 `_update_stream_frame` 前后打 `time.perf_counter()`；Agent 侧从
  "HTTP GET 开始 → 拿到一整帧 JPEG" 计时。
- CPU/内存：`top -H -p <vision_pid>` / `pidstat`，分别测 `enable_gortc:=true|false`、`stream_annotated:=true|false`、
  `save_dataset:=true|false` 三组开关的差异。
- JPEG 大小/带宽：抓 100 帧算均值（`curl http://127.0.0.1:8090/down` 落盘后 `ls -l`）。
- YOLO：`ultralytics` 自带 benchmark 或对 `_detect` 计时；分前视/下视、单目/双目、GPU/CPU。
- 注意 **无相机的 console 仿真不能验证任何视觉链路**（`docs/roadmap.md` B13：console 引擎拒绝相机；
  本机无 `/dev/dri` 也无法跑 GPU 渲染）——AGX/带 GPU 会话是唯一验证环境。

---

## 2. YOLO 检测接口

### 2.1 节点、通道与话题

- 节点 `vision`（`workspace_auv/src/uv_perception/uv_perception/vision.py`），包 `uv_perception`；
  launch 入口 `workspace_auv/src/uv_perception/launch/perception_launch.py`（同时起 `vision` + `position`）。
- **4 通道 = 2 相机 × 2 目**：仿真输入左右并排的 stitched 图（前视 2560×960、下视 3840×1080），从 `mid=w//2`
  切开，左右两个物理相机各跑一次 YOLO；实机输入同样是左右并排的 V4L2 帧。所以 `left/right` 是**双目两个相机**，
  不是同一幅图的左右半区。
- 输出（只有激活的相机才有）：

| 话题 | 类型 | 说明 |
|---|---|---|
| `/perception/detection/{front,down}_{left,right}` | `uv_msgs/DetectionArray` | 每个处理帧一条（无检测也发空数组，可当心跳） |
| `/perception/line/{front,down}_{left,right}` | `uv_msgs/LineState` | 每个处理帧一条；`detected=False` 表示无 pipe |
| `/perception/aruco/ids` | `std_msgs/Int32MultiArray` | 仅前视激活时；见 §5.2 |
| （无图像话题） | — | 见 §1.3 |

- 消费者（栈内）：`position` 订阅 4 路 detection；`task_runner` 只订阅 **down_left/down_right**；
  `LineFollower`/`ArrowSurfacer` 运行期各自订阅下视两路（+LineState/ArUco）。
  证据：`docs/interfaces/topic_contract.md §5`、`task_runner.py:TaskRunnerNode.__init__`。
- `DetectionArray.camera_name` 实际值是 `"front_left"`/`"front_right"`/`"down_left"`/`"down_right"`
  （`vision.py:_process_frame` 用 `f'{camera}_{left|right}'`）；而 msg 注释写 `"front" or "down"`
  —— **msg 注释与代码不一致**（`workspace_auv/src/uv_msgs/msg/DetectionArray.msg`）。

### 2.2 消息语义与新鲜度

`Detection`（`workspace_auv/src/uv_msgs/msg/Detection.msg`）：
`uint16 class_id`、`float32 confidence`、`pixel_x/pixel_y`（bbox 中心）、`bbox_x1..y2`。
- 只有 bbox，**没有 mask**；分割掩码只在 `vision` 内部用于 `LineState`。
- 检测框坐标属于**该通道单目输入图像**的像素系（前视 1280×960、下视 1920×1080）。
- `DetectionArray.header` 来自输入图 header：仿真下是相机帧 stamp，实机下是采集时刻的节点时钟 stamp
  （`vision.py:_process_work`）——**可以用 `header.stamp` 算数据年龄**。
- 频率【代码事实 + 静态推导】：每个相机每处理一帧发 1 条；而每帧要做 **2 次推理**（左、右目），
  且两相机共用 `_inference_lock`。因此单通道检测频率上限 = min(相机帧率, 1/(2×单次推理耗时))，
  两相机同开时还要互相抢锁。**仓库内没有检测频率实测**（`topic_rates.md` 的 console 快照 `enable_ai:=false`，
  `/perception/*` 未测）。⇒ 计划书写"检测频率未验证，设计上限=图像帧率，实测待补"。
- 单帧积压策略：每相机只保留最新待处理帧（`_pending_work` + `_processing`），旧帧被覆盖丢弃
  （`vision.py:_submit_work`）⇒ **检测/LineState 是"最新帧"语义，可能跳帧，不是逐帧连续**。

### 2.3 模型、类别表、阈值、输入尺寸（**本报告最重要的一节**）

#### 2.3.1 仓库内实际存在的权重（【产物事实】，本次静态加载，未推理）

| 文件 | task | classes（按 class_id 顺序） | 参数量 | 其他 |
|---|---|---|---|---|
| `workspace_auv/src/datas/WUURC2026_sim_719.pt`（`vision.DEFAULT_MODEL_FILENAME` 默认值） | **detect** | 0 yellow_sector, 1 red_sector, 2 green_sector, 3 **arrow**, 4 **start**, 5 **triangle**, 6 **square**, 7 basket, 8 aruco_tag | ≈2.61 M | `imgsz=640`；**无 masks** |
| `workspace_auv/src/datas/WUURC2026simSegment.pt` | segment | 0 **pipe**（仅 1 类） | ≈2.86 M | `imgsz=640`；有 masks |

- `.pt` 在 `.gitignore` 里（`src/datas` 下权重"必须另行提供"，`CLAUDE.md` 约定）⇒ **部署到 AGX 的权重可能不是
  这两份**；仓库内这两份只是当前开发机上的产物。核实命令：`python3 -c "from ultralytics import YOLO; m=YOLO(p); print(m.task,m.names)"`。
- `vision.py` 的 docstring/`LineState` 注释都假设输入是**分割模型**（用 `result.masks.xy` 取 pipe 掩码），
  但**默认文件名指向 detect 模型**。

#### 2.3.2 四套 class_id 语义对照（必须让计划书知道它们不一致）

| class_id | `.pt` 719（默认权重，detect） | `position.CLASS_NAMES`（代码硬编码） | 任务层默认值 / `tasks.json` | `vision.PIPE_CLASS_ID` 假设 |
|---|---|---|---|---|
| 0 | yellow_sector | arrow | `arrow_surface.arrow_class_id=0` | — |
| 1 | red_sector | basket | — | — |
| 2 | green_sector | green_sector | `green_class_id=2` | — |
| 3 | **arrow** | **pipe** | — | `PIPE_CLASS_ID=3`、`_detect` 里字面量 `class_id==3` |
| 4 | **start** | red_sector | `release_sampler` 代码默认 `start_class_id=6`；**`tasks.json` 传 4** | — |
| 5 | triangle | square | `follow_line.square_class_id=5` | — |
| 6 | square | start | — | — |
| 7 | basket | triangle | `follow_line.triangle_class_id=7` | — |
| 8 | aruco_tag | yellow_sector | `yellow_class_id=8` | — |

- **`position.CLASS_NAMES` 与 719 权重完全不同**：默认部署下 `/perception/objects.class_name` 会把
  arrow(3)→"pipe"、start(4)→"red_sector"、triangle(5)→"square"、square(6)→"start"、basket(7)→"triangle"、
  yellow(0)→"arrow" …… 即 **LLM 按 class_name 推理会得到错误标签**。
- `follow_line`/`arrow_surface` 的 class 参数与 `position.CLASS_NAMES` 对齐（triangle=7、square=5、arrow=0、
  sectors 8/2/4），但 `tasks.json` 的 `release_sampler.start_class_id=4` 又与两者都不一致
  （`position.CLASS_NAMES` 里 4=red_sector，719 里 4=start，代码默认 6）。
- `MULTI_INSTANCE_CLASSES = {0,7,5}`（按 `position.CLASS_NAMES` 即 arrow/triangle/square）；若运行时是 719 权重，
  多实例逻辑会作用在 yellow_sector(0) 上、真正的 arrow(3) 反而没有多实例处理。
- `vision.PIPE_CLASS_ID=3`：719 里 3=arrow（⇒ 单独的高置信度 0.7 阈值作用在箭头上）；
  `simSegment.pt` 里 pipe=0（⇒ 该模型下 pipe 永远拿不到 0.7 阈值，`LineState` 也永远不触发，因为代码写死 `==3`）。
- 另外 `_detect` 里 pipe 判定同时用了常量 `PIPE_CLASS_ID` 和字面量 `3`（同一值两处写），改一处会不一致。

⇒ **对计划书的直接要求**：不要把 class_id 写死进 Agent 的 prompt/工具签名；至少要做成运行时从加载的
`model.names` 生成映射（当前链路上**没有任何节点发布权威类别表**，见 §7 缺口 G1）。

#### 2.3.3 阈值/尺寸/参数

| 项 | 值 | 证据 |
|---|---|---|
| 全局置信度阈值 | **0.55**（模块常量，**不是 ROS 参数**；`self._confidence` 未参数化，`docs/perception.md` 已知局限 7） | `vision.py:CONFIDENCE`、`vision.py:VisionNode.__init__` |
| pipe 单独阈值 | **0.7**（低于此值的 class==3 检测被**丢弃**） | `vision.py:PIPE_CONFIDENCE`、`_detect` |
| YOLO 输入尺寸 | **640**（权重内嵌 `args.imgsz=640`，推理调用未显式传 imgsz） | 【产物事实】；`vision.py:_detect` 只传 `conf`/`verbose` |
| 分割掩码最小面积 | `line_contour_min_area` 参数，默认 **200 px²**（只有面积最大的 pipe 轮廓用于 LineState） | `vision.py:_detect` |
| LineState 一维 Kalman | 过程噪声 1.0、测量噪声 3.0（ROS 参数可改）；每个通道一套，图像宽度变化时重建 | `vision.py:_ScalarKalman`、`_LineFilterState` |
| 推理串行 | `threading.Lock`（`_inference_lock`）包住 `self._model(...)` | `vision.py:_detect` |
| 模型缺失时 | 只打 warn「YOLO model not found, detection disabled」，**detection/line 话题完全不发**（`_process_frame` 在 `_detect` 之前 return），但 MJPEG 原图流仍工作 | `vision.py:_load_model`、`_process_frame` |
| 模型路径 | 参数 `model_path`，默认空串 → 依次找 `~/YouLong_AUV_Control_System/workspace_auv/src/datas/WUURC2026_sim_719.pt`、`<repo>/workspace_auv/src/datas/…`、`<repo>/datas/…` | `vision.py:_load_model` |

---

## 3. `position.py` 的 3D 定位（`/perception/objects`）

### 3.1 输入/输出/频率

- 输入：4 路 `DetectionArray` + `/basic_motion/pose_info`（`PoseInfo`）。
- 输出：`/perception/objects`（`uv_msgs/ObjectPositionArray`），**10 Hz**（`create_timer(0.1)`）。
  没有物体时也会以 10 Hz 发**空数组**（可当"position 节点活着"的心跳）。
  证据：`position.py:PositionNode.__init__`、`_broadcast_objects`。
- 坐标系：**odom 系**（`PoseInfo.robot_x/y/z` 所在系；START 时刻为原点、四轴含 yaw 偏移）。
  msg 字段名为 `world_x/world_y/world_z`、注释写"NED North/Depth"，但实际是 odom——
  与 `BasicMotion SET` 的 target 同一坐标系（可**直接**当 SET 目标用），不是 map/经纬系。
  map 系信息在 `PoseInfo.origin_*`（`docs/perception.md` 坐标系一节、`position.py:_process_detection`）。
- `ObjectPosition` 字段（`workspace_auv/src/uv_msgs/msg/ObjectPosition.msg`）：`class_id`、`instance_id`、
  `class_name`（来自硬编码 `CLASS_NAMES`，见 §2.3.2）、`world_x/y/z`、`confidence`（=**最近一次检测的置信度**，
  不是定位置信度，msg 注释误导）、`num_observations`（定位时的射线数，≤`max_history`）。
- 无 `frame_id`：`ObjectPositionArray` 只有 `header.stamp`，没有 frame 字段（msg 定义）；消费者只能假定 odom。

### 3.2 算法要点（多帧单目射线交会）

每来一条 detection：
1. 像素 → 相机射线：`v_cam=[(px-cx)/fx,(py-cy)/fy,1]` 归一化（`position.py:_process_detection`）。
   内参：`fx=fy=width/(2·tan(hfov/2))`，`cx=w/2,cy=h/2`（**由 HFOV 现算，不读标定文件**）。
2. 相机→机体：`optical_to_body @ v_cam`；机体→世界：`R_robot(roll,pitch,yaw) @ v_body`（完整 RPY，
   `_euler_to_rotation_matrix`）；射线原点 = 机器人位置 + `R_robot @ camera_offset`。
   位姿用**与检测帧时间戳对齐**的 `_lookup_pose`（2 s 位姿缓冲、二分查找，最长 150 条）。
3. 射线按 `(class_id, camera_pair∈{front,down}, instance_id)` 累积；新射线与上一条原点距离须
   **≥ MIN_BASELINE=0.1 m** 才加入；超过 `max_history=30` 条按"冗余度/像素权重"剪枝（`_prune_rays`）。
4. 交会：主方法为**两两射线公垂线中点 + 加权**（权重=两像素权重之积 w1·w2），过滤：
   近平行（|cos|>0.9995 跳过）、两射线前向（t1,t2>0）、垂距>5 m 跳过；然后对交点做
   **中位数粗筛（偏离中位数>1.5 m 剔除）+ 加权平均**（`_intersect_rays_pairwise`）。
   若无有效配对，回退**加权最小二乘**（≥2 条射线，`|A|` 条件数 >1e5 拒绝，`_intersect_rays_3d`）。
5. 像素权重：`w=exp(-0.5·(d/σ)²)`，σ=0.5·R_max（R_max=图像对角线半径），下限 0.1。
6. 距离校验：交会点到**机器人当前位姿**距离 < `MAX_DISTANCE=50 m` 才接受；EMA 平滑
   `pos = 0.7·old + 0.3·new`（只对已有物体），写入 `object_memory`。
7. 多实例：`MULTI_INSTANCE_CLASSES={0,7,5}` → 四阶段关联（位置方向匹配 cos>cos50° → 补不完整实例 →
   新建），其余类恒 `instance_id=0`（`_associate_ray`、`angle_match_threshold=50°` 参数）。

### 3.3 关键常量

| 常量/参数 | 值 | 含义 |
|---|---|---|
| `max_history`（参数） | 30 | 每 (class,pair,instance) 的射线历史上限 |
| `angle_match_threshold`（参数） | 50° | 多实例方向匹配阈值 |
| `MIN_BASELINE` | 0.1 m | 新射线与上一条的最小基线 |
| `MIN_RAYS_FOR_INTERSECTION` | 3 | 达到 3 条才开始尝试交会 |
| `MAX_DISTANCE` | 50 m | 超距物体丢弃 |
| 配对过滤 | cos<0.9995、t>0、垂距<5 m | 见上 |
| 中位数离群 | 1.5 m | 粗筛 |
| WLS 条件数 | <1e5 | 回退解接受条件 |
| EMA α | 0.3 | 位置平滑 |
| 广播周期 | 0.1 s（10 Hz） | `create_timer` |
| 位姿缓冲 | 2.0 s / 最多 150 条 | 时间戳对齐用 |
| 像素权重 σ | 0.5·R_max，下限 0.1 | 边缘降权 |

相机几何（`position.py:CAM_PARAMS`，权威值）：

| 通道 | 分辨率 | HFOV | fx=fy | cx,cy | 机体偏移 (x,y,z)/m | `optical_to_body` |
|---|---|---|---|---|---|---|
| front_left / front_right | 1280×960 | 57.19° | ≈1174.09 | 640,480 | (0.23, ∓0.05, 0.076) | `[[0,0,1],[1,0,0],[0,1,0]]` |
| down_left / down_right | **1920×1080** | 87.19° | ≈1008.40 | 960,540 | (-0.13, ∓0.05, 0.0645) | `[[0,-1,0],[1,0,0],[0,0,1]]` |

（`docs/frames/extrinsics_reference.md` §1/§2、`docs/frames/frame_convention.md §7` 与源码一致；
外参仍是"代码权威、未经实机复测"，N1。）

### 3.4 什么时候"不出结果"/不可信（Agent 必读）

- **需要运动视差**：悬停不动时新射线基线 <0.1 m 被丢弃，位置不会更新；单帧/单目**没有**深度
  （`docs/perception.md` 已知局限 4）。
- **至少 3 条射线**才交会；从看到物体到首次输出通常要几帧（"多帧"语义）。
- **物体一旦进入 `object_memory` 就永不删除/过期**（`_broadcast_objects` 每次全量重发；无 TTL、无删除代码）。
  ⇒ LLM 拿到的 objects 里可能有"早就不在视野/已经移走"的历史目标。Agent 必须自己用
  `num_observations`/时间戳/`/perception/objects` 的持续存在性做二次判断（消息本身无 age 字段）。
- **重新发 START 会重定义 odom 原点**，但 `position` 不知道 START、**不清空 `object_memory`** ⇒ 旧条目坐标
  仍是旧原点下的值（新射线以新原点为原点累积，EMA 会混合两套坐标）。⇒ Agent 若需要重发 START，必须把
  `/perception/objects` 当作已失效。
- 位姿新鲜度受 **B20** 影响（PoseInfo 实测 15.58 Hz、最大空洞 0.5–0.65 s）：快速运动时"检测帧时间戳 →
  最近位姿"可能差 0.3 s 量级；按 0.5–1 m/s 折算可达 0.15–0.3 m 量级误差【静态推导】。
- 同一物体会因 `camera_pair` 不同出现**两条**（front/down 各一条），`instance_id` 各自编号；`class_name`
  见 §2.3.2；多实例关联未在实机/多物体验证（`docs/perception.md` 已知局限 6）。
- `confidence` 是最近检测置信度，不是"位置可信度"；`num_observations` 是**最后一次更新时**的射线数。
- **「去最近物体」的现成 helper 是死代码**：`task_runner.py:_move_to_nearest_object_xy`（从
  `/perception/objects` 里挑同 class 最近者、发一条 `SET timeout=15s`）**全仓没有任何调用点**；
  Agent 若要"接近某类物体"，当前没有可复用入口（只能自己按 `/perception/objects` + `basic_motion` 组合，
  或新增技能）。

---

## 4. `_align_to_class` 精确语义（计划书里"对准物体"的实际含义）

实现位置：`workspace_auv/src/uv_task/uv_task/task_runner.py:TaskRunnerNode._align_to_class`
（配套：`._search_for_class`、`._triangulate`、`._stereo_pair`、`._single_eye_estimate`、`._best_down_detection`）。

### 4.1 调用链与前置条件

- 是 **`TaskRunnerNode` 的私有同步方法**（不是 ROS service/action），只能在任务处理器里调用；
  运行在 `task_runner` 的 daemon 执行线程里（`_send_action_goal` 阻塞轮询）。
- 调用点（全部在 `uv_task` 内，共 5 处）：
  | 调用点 | 阶段 | 前置条件 |
  |---|---|---|
  | `release_sampler`（`_task_release_sampler`） | 转向 `align_yaw` 之后、上浮靠岸之前，对 START marker 类（`start_class_id`，代码默认 6 / `tasks.json` 传 4） | 先发 `WMOVE rz` 转到位；返回值被**忽略**，对齐失败也会继续上浮 |
  | `line_follower`（三角形处理） | 巡线过程中检测到 triangle 且 bbox 中心进入下方 1/5 触发区 | 必须正在巡线（已是 `follow_line` 任务内部） |
  | `line_follower`（正方形处理） | 巡线过程中检测到 square 同上 | 同上 |
  | `arrow_surfacer`（箭头） | 转向 `view_yaw` 后，**只有当前帧已看到 arrow** 才调用；看不到则"跳过搜索直接上浮" | 需要 arrow 检测（返回 False 会中止任务） |
  | `arrow_surfacer`（扇区） | `_search_sector` 找到扇区色块后 | 返回值被忽略 |
- 前置依赖：**`basic_motion` 必须已 START**（否则所有 SET 被拒："odom origin not set"），且 `task_runner`
  必须已订阅到下视检测与 `PoseInfo`。

### 4.2 精确行为（伪代码级，不复制源码）

```
_align_to_class(class_id, label):
  if _best_down_detection(class_id) is None:        # 0.6 s 内下视无该类检测
      if not _search_for_class(class_id): return False   # 见 4.3 搜索
  alpha = ROS 参数 align_ema_alpha (默认 0.08)      # 注意：不是 tasks.json 里的同名参数
  filtered = None
  for i in range(200):                               # 固定 200 次，无收敛退出
      if stopped: return False
      tgt = _triangulate(class_id)                   # 见 4.4（可能返回 None 或"假点"）
      if tgt is None: sleep(0.05); continue          # 本轮不动
      filtered = tgt.xy if 首帧 else EMA(alpha, tgt.xy)
      _send_action_goal(SET, [filtered.x, filtered.y, 当前命令 z, 当前命令 yaw],
                        axes='xy', timeout=0.02, quiet=True)   # 阻塞到 goal 返回
      _cmd_x, _cmd_y = filtered                      # 无论 SET 成功与否都覆盖跟踪值
  return True                                        # 循环跑满 = "complete"
```

### 4.3 `_search_for_class`（入口搜索，"没看到就找"）

- 8 方向、方框式外扩：`ss` 从 **0.08 m** 起、每圈 **+0.30 m**、上限 **3.0 m**（10 圈）；每方向按
  **0.01 m** 微步前进；每步发一条 `SET`（`timeout=0.01s`，`axes='xy'`，`quiet=True`），步间查
  `_best_down_detection`；找到立即返回 True。
- 每圈净位移为 0（8 个方向回到起点），最大搜索半径≈2.78 m。
- 【静态推导】每圈步数 ≈ `4·⌊ss/0.01⌋ + 4·⌊1.414·ss/0.01⌋`，10 圈合计 **≈1.38 万条 SET goal**；
  每步耗时 20–110 ms（见 4.5）⇒ **最坏 5–25 分钟**（目标始终找不到时）；通常目标可见时不会进入搜索。
- 该"微步 hack"是仓库已知技术债 **B22**（`docs/roadmap.md` B22：用"位置环 + 故意立即超时的 timeout +
  不停改绝对目标"实现非阻塞小步；待迁移到速度命令，未做、离线无法验证）。

### 4.4 "对准到某物体"的**目标点**到底是什么

`_triangulate` 有两条分支（**都不读** `/perception/objects`）：

1. **下视双目都看到同类**（`_stereo_pair`：左右目各自在 0.6 s 内都有该类检测）：
   左右目各用自己帧时间戳对齐的位姿建射线，取两射线**公垂线中点** → `(x,y,z)`。
   然后 `_align_to_class` **只取 x,y**，z 用当前命令 z、yaw 用当前命令 yaw ⇒ 实际动作是：
   **在保持当前深度/航向的前提下，把 AUV 的 odom (x,y) 逐步挪到物体估计位置的正上方/正上方附近**。
   不控制深度、不控制朝向（对下视相机而言，"对准"=平移到自己目标的上方）。
2. **只有单目看到**（`_single_eye_estimate`）：返回
   **「机器人当前位置 + 0.1 m 的机体系偏置」**（图像左→body y-0.1、图像上→body x+0.1；z=机器人当前 z），
   即**一个假点，不是物体位置**。此分支下 200 次循环会变成"朝图像方向盲目小步蠕走"。
3. 双目都没看到：返回 `None`（循环空转 200×0.05=10 s 后返回 True）。

⚠️ **几何常量过期（高风险）**：`_triangulate` 用的是从 `arrow_surfacer` 导入的 `_DOWN_*`：
`_DOWN_WIDTH=1280, _DOWN_HEIGHT=960, _DOWN_HFOV=87.19 → fx=fy≈672.27, cx=640, cy=480`
（`arrow_surfacer.py:_DOWN_WIDTH/_DOWN_HEIGHT/_DOWN_HFOV/_DOWN_FX/_DOWN_CX`，`task_runner.py` 顶部 import）。
而实际下视单目检测像素系是 **1920×1080**（`position.CAM_PARAMS`、`xunyun_fixed.scn`、实机录制一致）。
后果：即使双目真看到同一物体，两条射线方向也被同一套错误内参系统性地偏转；对"左右目像素相同"的常见情形
两射线近似平行 → 公垂线中点可能返回 None（≈无解）或落在很远处（按 5 m 垂距过滤未必能挡住）。
⇒ **"对准"在 1920×1080 输入下的几何正确性没有依据，且没有任何测试覆盖**
（`uv_task/test/` 只有 `test_indicator_light.py` 与 `test_task_runner_validation.py`，无 align/几何测试）。
`line_follower.py`/`arrow_surfacer.py` 里也各有一份同样的 1280×960 常量与各自的 `_triangulate_object`
（且这两个 `_triangulate_object` 在各自文件里**未被调用**，是死代码；真正生效的只有 `task_runner._triangulate`）。

### 4.5 每步耗时与总耗时估算（【静态推导】，未实测）

- 每条 `SET` 的 `timeout=0.02` 是**服务端**超时：`basic_motion._wait_reached` 以 **0.1 s** 为轮询粒度，
  首轮发现超时后 return False ⇒ 单条"未到达"的 SET goal 至少 **≈0.1 s**（加 action 往返 ~10–20 ms）。
- `_send_action_goal` 是**同步阻塞**的：等 send future、再等 result future（10 ms 轮询），
  所以 200 轮不会并发。
- `_align_to_class` 总耗时：约 **10–25 s**（200 × 0.05–0.11 s；目标够近时 SET 会立即"到达"更快，
  目标远时每轮 ~0.1 s）。若入口触发 `_search_for_class`，再加 4.3 的搜索时间（最坏数分钟）。
- 日志代价：每轮 SET 超时会在 `task_runner` 与 `basic_motion` 各打一条 **ERROR**（`_send_action_goal`
  失败无条件打 log，`quiet=True` 只压 INFO；`basic_motion` 打 "Action SET: TIMEOUT"），
  一次对准 ≈400 条错误日志，搜索最坏 ≈2.7 万条 ⇒ 现场日志会被刷屏、真错误容易被淹没。

### 4.6 失败/超时/返回值语义（容易误读）

- **返回 True 不等于"对准成功"**：只要入口检测/搜索通过、没被 `/task/stop`，循环跑满 200 次就 `return True`
  （日志打 "Align [...]: complete"）。若 SET 全部被拒（未 START）或目标一直是 None，也会在几秒~10 s 后
  返回 True。
- **不检查距离/角度误差**，没有"到目标 0.1 m 内就退出"的判据；200 是唯一的次数上限。
- SET 超时后 `basic_motion` **不主动 hold**（"超时不是被打断：MCU 会继续走向原目标"，
  `basic_motion.py:_execute_command` 的超时分支），所以船会继续朝最后目标走，下一轮再改目标。
- `_cmd_x/_cmd_y` 在**每轮 SET 后无条件覆盖**为 filtered 目标（不看 SET 是否成功/到达）
  ⇒ 对准结束后任务层的位置跟踪值可能与真实位姿相差数米；后续依赖 `_cmd_*` 的绝对目标类任务会踩坑。
- 双目前提失败时不会报错，而是静默退化到 §4.4 的单目"假点"分支。
- **没有 `instance_id` 概念**：入口 `_best_down_detection` 取"该类置信度最高的那条"，`_stereo_pair` 左右各取
  最高；画面里同类目标有多条时会随机/来回挑目标（EMA 会把这几个点平均），无法指定"对准哪一个"。
- **没有任何 `PoseInfo` 时**（`_pose_buffer` 空且 `_robot_pose` 未赋值）：`_triangulate` 的
  `_lookup_pose` 返回 None → 直接返回 None → 循环空转 200×0.05≈10 s 后返回 True（一次都没动）。

### 4.7 结论（给计划书）

- `_align_to_class` 可以作为**"把船挪到目标估计位置上方（保持深度/朝向）"的粗动作**来引用，但**不能**在计划书里
  写成"已验证的对准物体能力"：无收敛判据、无轨迹保证、无测试、下视内参常量过期、单目退化为假点、
  返回值不表示成功。
- 若 Agent 要"对准物体"作为技能，建议**新增一个 action/srv**（例如 `AlignToClass`）并重写为：
  复用 `position` 的单一 3D 定位（`/perception/objects`）+ 显式收敛判据 + 超时 + 返回最终误差/位姿 +
  修掉下视内参单一事实源；在此之前，Agent 最多把 `_align_to_class` 当作 `release_sampler`/`arrow_surface`/
  `follow_line` 的**内部阶段**整段调用（且 `tasks.json` 里的 `align_ema_alpha` 是死参数，真正生效的是
  `task_runner` 的 ROS 参数 `align_ema_alpha`，默认 0.08——两者不是同一份配置）。
- 通过 `/task/exec` 调这些任务时**不要传正数 `timeout`**：`_debug_exec_single` 会用该值覆盖任务内**所有**
  action 的超时（`self._debug_timeout`），把 0.02 s 的微步变成几十秒，对准/搜索会慢到不可用
  （`task_runner.py:_debug_exec_single`、`_send_action_goal`）。

---

## 5. 专用感知：巡线 / 箭头 / ArUco

### 5.1 `LineState`（巡线状态，由 `vision` 发布）

- 话题：`/perception/line/{front,down}_{left,right}`（4 路都发，每处理帧一条；栈内只有 `line_follower` 在
  `follow_line` 任务运行期订阅下视两路，`front_*` 与 `*_right` 当前**无订阅者**——`docs/interfaces/topic_contract.md §9`）。
- 消息（`workspace_auv/src/uv_msgs/msg/LineState.msg`）：
  `stamp`、`camera_name`、`detected:bool`、`center_error:float`（**归一化到 [-1,1]**，
  = `(滤波后管道中心 x - 图像中心)/(w/2)`，管在右为正）、`heading_error_deg:float`
  （管道长轴相对图像竖直方向的夹角，[-90,90)，msg 注释写 "debug only"）、`area_ratio:float`
  （最大 pipe 掩码面积 / 图像面积）。
- 计算（`vision.py:_detect`）：只在 **class_id==3 的 mask** 存在时做；取**面积最大且 ≥200 px²** 的 pipe 轮廓，
  用 `moments` 求重心、`minAreaRect` 求长轴角度，再各自过 1 维 Kalman（α 不适用；Q=1.0/R=3.0）后发布。
- **成立前提**：加载的模型必须是**分割模型**且 pipe 的 class_id 确实是 3。默认权重 719 是 detect 模型
  ⇒ `masks=None` ⇒ `detected` **恒为 False**（§2.3）。实测/验收记录里没有 `LineState.detected=True` 的证据。
- 消费者：`uv_task/line_follower.py:LineFollower._latest_line` 融合左右目（`center_error` 平均；
  `heading_error_deg` 做 180° 周期双角平均），最近 0.6 s 有效才算。

### 5.2 ArUco（`/perception/aruco/ids`）

- 发布者：`vision` 内的后台线程（`_aruco_loop`），仅在**前视相机激活**时创建；OpenCV `cv2.aruco` 可用才启用；
  `DICT_4X4_1000`；只保留 **id ∈ [1,6]**；左右前视半图各自检测后取**并集、排序**；无位姿、无距离、
  无哪一帧的信息。频率：线程 `wait(0.05)` ⇒ **≈20 Hz**，但只在有新前视帧时实际更新。
- **隐性依赖**：`_aruco_frames` 在 `_process_frame` 里、**_model_loaded 早退之后**才赋值
  ⇒ **YOLO 模型加载失败时 ArUco 也不工作**（`vision.py:_process_frame`）。
- 消费者：`uv_task/arrow_surfacer.py:ArrowSurfacer`（累计本次任务内见过的所有 id）→ `_ARUCO_SECTOR`
  映射 {1,2:黄, 3,4:绿, 5,6:红}，取 **min(id)** 决定扇区；无 id 时默认绿色。
- 对 Agent 的意义：这是一个**弱信号**（只回答"最近见过哪些编号"），不足以做定位/导航；不建议作为
  Agent 的独立感知工具，只适合作为 `arrow_surface` 任务的内部输入。

### 5.3 巡线/箭头子任务的闭环（如果要作为 Agent 的"技能"）

**`follow_line`**（`uv_task/line_follower.py`，由 `task_runner._task_follow_line` 创建，执行期才建订阅、退出即销毁）：
- 输入：`LineState`（下视左右）+ `DetectionArray`（下视左右，用于 triangle/square 标记）+ `PoseInfo`。
- 行为：每步用 `LineState.center_error → 横向 PID → BMOVE dy`、`heading_error_deg → 偏航 PID → dyaw`，
  前进步长 `forward_step=0.06 m`（修正越大越慢，0.25–1 倍），一条 `BMOVE xyrz`（timeout 8 s）；
  丢帧 ≤`lost_tolerance=6` 帧时用最后方向盲跟；超限则左右横扫 `±0.5 m`（0.01 m 微步）搜索；再失败：
  若已完成 ≥2 个标记动作算成功，否则失败。总超时 `timeout=180 s`。
- 途中标记：triangle 在图像下方 1/5 出现 → `_align_to_class` → 点红灯 1 s → BMOVE(+0.16,-0.13) →
  下沉 0.72 m（`tasks.json` 传 0.4）→ 上浮；square → `_align_to_class` → 绿闪 2 次（每次：绿亮 2 s + 灭 2 s）
  → 原地转 `36°×10`。**`stop_when_marker` 参数只被打印、没有实现**（`line_follower.py:execute` 的变量未再使用）；
  `tasks.json` 里的 `marker_class_ids` **无代码读取**；`image_width/image_height` 若 task params 不传则用
  ROS 参数 1280/960，与实际下视 1920×1080 不一致（PID 输入按 1280 缩放、标记触发区按 960 行算，属调参偏差）。
- 已验证程度：**无测试、无仓库内 GPU 验收记录**；且 LineState 在默认权重下恒 False（§5.1），
  ⇒ 该技能当前**不可用**（除非换成正确的分割模型 + pipe class 3，并上 GPU 实测）。

**`arrow_surface`**（`uv_task/arrow_surfacer.py`）：
- 输入：下视检测（arrow/sector 色块）+ 前视 ArUco ids + `PoseInfo`。
- 流程：转 `view_yaw` → 若已看到 arrow 就 `_align_to_class(arrow)`（看不到则跳过搜索）→ 短暂出水读前视 ArUco
  （`surface_depth`）→ 回到 `recover_depth` → 无 `target_sector` 时前视 ±15° 旋转 + ±0.2 m 深度扫描最多 2 轮
  → 按 ArUco 映射或 `target_sector` 选色 → 亮灯 → `WTRAVEL` 到扇区点（timeout 60 s）→ 左右横扫 ±1 m
  找扇区色块（0.01 m 微步，4 段扫）→ 找到后 `_align_to_class(sector)` → BMOVE 撒放器偏置 →
  下潜 → 投信标 → 复位；多处 `time.sleep`（settle 3 s、servo reset 4 s、投后回升等）。
- 常量：`_DOWN_*`（过期内参见 §4.4）、`_ARUCO_SECTOR`、默认 `arrow_class_id=0`、扇区类 8/2/4
  （`tasks.json` 覆盖了这些值；见 §2.3.2 的映射冲突）。`_search_for_arrow` 方法存在但**未被调用**（死代码）。
- 已验证程度：**无测试、无仓库内 GPU 验收记录**；含 align 的几何风险（§4.4）与类别映射风险（§2.3.2）。

**给计划书的建议**：
- **保持任务内部实现，不拆成 LLM 可逐像素/逐检测调用的细粒度工具**。理由：它们是长时闭环控制
  （几十秒~几分钟）、有大量隐式状态与超时、成功语义弱（返回 bool 不代表到位）、且几何/类别前提当前未被验证；
  让 LLM 直接驱动 PID/微步只会放大风险。
- Agent 侧应把它们当"技能"整段调用（例如通过 `/task/exec` 调 `follow_line` / `arrow_surface`，
  或新增一个 Skill action 包一层），输入/输出是**任务级参数 + 成功/失败 + `/task/status` 进度**，
  而不是检测数组。
- 若要给 LLM 观察：提供只读的 `LineState`/`ArUco ids`/`DetectionArray` 快照（带年龄），用于
  "现在能看见什么"的自然语言描述，不用于闭环控制。

---

## 6. 相机标定、外参、V4L2、go2rtc

- **标定（现状：空）**：`vision.py` 的 `FRONT_CAMERA_MATRIX/FRONT_DIST_COEFFS/DOWN_CAMERA_MATRIX/
  DOWN_DIST_COEFFS` 全是空元组；空 = 未标定 → **跳过去畸变**并打一次 warn（`_init_undistort`）。
  仿真模式也跳过（Stonefish 渲染无畸变）。旧的 `config/*.npz` 已删除。
  可运行时用 ROS 参数 `front_camera_matrix`/`front_dist_coeffs`/`down_camera_matrix`/`down_dist_coeffs` 填
  （K 9 个值、D 5 个值），填入后实机自动去畸变；**但 `position.py` 的射线几何不会自动改用它**——
  `position.CAM_PARAMS` 仍由 HFOV 现算，二者目前没有交叉校验（`docs/perception.md` 已知局限 1/2）。
- **外参（代码权威、未实机复测）**：前视 (0.23,∓0.05,0.076)、下视 (-0.13,∓0.05,0.0645)，
  `optical_to_body` 见 §3.3；规范在 `docs/frames/frame_convention.md §7`，数值在
  `docs/frames/extrinsics_reference.md`（N1 条：数值本身未经实机复测）。仿真无 TF（B18），
  外参不通过 `/tf` 传递，只能读文档/配置。
- **实机 V4L2 配置**：`/dev/video0`（前）、`/dev/video2`（下），MJPG，请求 2560×960 / 3840×1080；
  `CAP_PROP_BUFFERSIZE=1`；**未设 FPS/曝光/白平衡等任何相机控制**（全部使用驱动默认）。
  参数 `enable_front_camera`/`enable_down_camera` 可单独关通道（关后对应话题不发布、ArUco 也随前视关闭）。
- **go2rtc 的作用**：把 `vision` 的本地 MJPEG 转成 WebRTC/HTTP 页面（默认 `:1984`），供浏览器/现场观看；
  它是**可选**的（二进制不在仓库，`third_party/go2rtc/download_go2rtc.sh` 下载），失败只 warn。
  它**不是** Agent 的必需路径（Agent 直接读 `:8090` 更简单）。
- **对 Agent 的关键含义**：没有标定 ⇒ 像素坐标到机体系的角度只有"HFOV 假设"精度；没有畸变校正 ⇒
  边缘像素的非线性畸变会直接进 `position` 与 `_align_to_class` 的射线；实机 HFOV（57.19°/87.19°）来自
  仿真场景值，**实机真实视场角未标定确认**。⇒ 计划书里所有"3D 坐标精度"承诺都必须写成待标定后复测。

---

## 7. Agent 可用的感知工具接口建议清单

> 原则：**观察类工具只读小消息/单帧 JPEG**；**动作类工具一律整段任务/动作，不暴露像素级控制**。
> "已验证程度"= 仓库内有无测试/实测记录覆盖，不是"代码存在"。

| # | 工具（建议签名） | 输入 | 输出 | 实现路径 | 代价 | 已验证程度 / 缺口 |
|---|---|---|---|---|---|---|
| T1 | `get_image(camera∈{front,down}, annotated=false, scale=?)` | 相机名、是否要检测框 | JPEG bytes（可直接 base64 给 VLM） | **MJPEG `:8090`** 快照（仿真/实机同一路径）；仿真也可退化为订阅 `/auv/*_cam/{left,right}` | 等下一帧（≤1/实际帧率）+ 本地 HTTP；无新增编码 | 代码存在（`_MjpegHandler`），**无 Agent 客户端、无端到端测试**；JPEG 尺寸/延迟未测 |
| T2 | `get_detections(channel, class_filter?, max_age=0.3)` | 4 通道名（可多选） | `DetectionArray`（class_id/conf/bbox/像素中心/stamp） | 订阅 `/perception/detection/{ch}` | 极小（小消息，每帧一条） | 发布逻辑为代码事实；**检测频率未实测**；class_id 语义未定（§2.3.2） |
| T3 | `get_objects(class_id?, max_age?)` | 可选类别 | `/perception/objects` 的 `ObjectPositionArray`（odom 坐标/instance_id/class_name/confidence/num_observations） | 订阅 `/perception/objects`（10 Hz） | 极小 | 仿真 GPU 曾跑通单条链路（devlog 2026-09-16：3 射线交会、0.39 m）；**多实例与实机未验证**；条目永不过期、START 后不重置（§3.4） |
| T4 | `get_line_state(channel=down_left/right)` | 通道 | `LineState` | 订阅 `/perception/line/{ch}` | 极小 | 代码存在；**默认权重下恒 `detected=false`**；无测试 |
| T5 | `get_aruco_ids(max_age?)` | — | `int[]`（1–6） | 订阅 `/perception/aruco/ids` | 极小 | 代码存在；依赖前视 + 模型加载成功；**无实测**；无位姿 |
| T6 | `align_to_class(class_id, label)`（**建议新增**） | 类别 | 成败 + 最终误差/位姿 + 耗时 | 当前**无独立接口**；只能作为任务内部阶段；建议新 action/srv 包 `_align_to_class` 语义并先修内参/收敛判据 | 10–25 s（+搜索最坏数分钟） | **高风险**：无收敛判据/无测试/内参过期/单目假点（§4） |
| T7 | `run_skill("follow_line", params)` | `timeout`、`triangle_class_id`、`square_class_id`、PID/步长等 | bool + `/task/status` 进度 | `/task/exec`（**debug_mode:=true** 才可用）或 `/task/run`；**timeout 传 0** | 最长 180 s | 无测试/无验收记录；依赖分割模型（默认权重下不可用） |
| T8 | `run_skill("arrow_surface", params)` | `view_yaw`、`sector_x/y`、`*_class_id`、深度/偏置等 | bool + 进度 | 同上 | 数十秒~数分钟（含多个 sleep/WRITE 动作） | 无测试/无验收记录；含 §4 几何风险 |
| T9 | `run_skill("release_sampler", params)` | `align_yaw`、`start_class_id`、`approach_*`、pushrod 参数 | bool | 同上 | 数十秒 | 无测试/无验收记录 |
| T10 | `get_pose()` | — | odom 位姿 + roll/pitch/yaw + odom 原点的 map 位姿 | 订阅 `/basic_motion/pose_info`（或更快的 `/zit6/state/pos`：30 Hz、6 元素含 roll/pitch/yaw，但**不含 odom 原点**、需自己换算；仿真/实机都有） | 极小 | 设计 30 Hz / 实测 15.58 Hz（B20）；位置类任务的先决条件是**已 START** |

**建议新增的接口/缺口（供计划书立项）**：
- **G1 权威类别表**：`vision` 用自己的 `model.names` 发布一份 class_id→name 映射（新话题/参数），
  取代 `position.CLASS_NAMES` 的硬编码；否则 LLM 不能安全使用 `class_name`（§2.3.2）。
- **G2 `/perception/annotated/*` 发布者**（B5）：若需要"ROS 内可订的标注图"再按 §1.3 补法 1；
  Agent 侧优先 T1 的 MJPEG。
- **G3 通用 `AlignToClass` 动作**：显式收敛/超时/结果，复用 `position` 单一 3D 定位，修下视内参单一事实源（§4）。
- **G4 物体生命周期**：`/perception/objects` 加 age/删除策略，或在 START 时清空；否则 LLM 无法区分
  "现在看得见"和"历史记忆"（§3.4）。
- **G5 图像快照服务**（可选）：如果不想让 Agent 解析 multipart，可在 `vision` 暴露一个
  "取一帧 JPEG（含 annotated 选项）"的 service（返回 `sensor_msgs/CompressedImage` 或字节），
  避免 DDS 大图与 multipart 解析两套复杂度。
- **G6 "接近某类物体"技能**：`_move_to_nearest_object_xy` 已有实现但全仓无调用点；建议包装成
  `approach_object(class_id)` 任务/服务（基于 `/perception/objects`，加超时/停止条件），而不是让 Agent
  自己拼 `SET`。注意它假设 `/perception/objects` 的 odom 坐标可信（见 §3.4 的 TTL/START 风险）。

**明确不建议给 Agent 的接口**：
- 直接订阅 `/auv/*_cam/stitched` 或 `/sim/*_cam/*/image_color`（大图 RELIABLE、Python 慢消费者积压，
  且实机根本没有）。
- 直接读 `/perception/line/*` 做闭环控制、或直接发微步 SET 做搜索/对准（B22 类技术债 + 无收敛判据）。

---

## 8. 风险 / 缺口清单（按严重度）

| # | 风险 | 证据 | 影响 | 建议 |
|---|---|---|---|---|
| R1 | **类别表四套不一致**，默认权重是 detect 而非 segment，`class_name` 不可信、`LineState` 默认失效 | `vision.py:DEFAULT_MODEL_FILENAME/PIPE_CLASS_ID`、`position.py:CLASS_NAMES`、`tasks.json`、两个 `.pt` 的静态 class 表（§2.3） | LLM 用错标签/任务选错目标；巡线直接不可用 | 先做 G1（运行时发布 model.names），并在部署脚本里显式 `-p model_path`；计划书禁止硬编码 class_id |
| R2 | **`/perception/annotated/*` 无发布者（B5）**，`vision` 实机刻意不发布任何 Image | `docs/interfaces/topic_contract.md §9`、`vision.py` docstring | Agent 无法从 ROS 拿"带框图"；GUI 一直在等 | Agent 走 MJPEG（T1）；要契约就按 §1.3 补法 1 |
| R3 | **实机没有 ROS 图像话题**，唯一图路径是 MJPEG（且 `enable_gortc:=false` 会连 MJPEG 一起关） | `vision.py:_start_mjpeg_server`（在 `if self._enable_gortc:` 内）、`GO2RTC.md` | 计划书若假设"订阅 Image 话题"在实机会直接落空 | 明确写"跨模式统一 MJPEG 快照" |
| R4 | **`_align_to_class` 无收敛判据、返回 True 不代表成功、单目退化为假点、`_cmd_*` 被无条件覆盖** | `task_runner.py:_align_to_class/_single_eye_estimate`（§4） | "对准物体"技能无法验收；后续任务位置跟踪漂移 | 新增 G3；在计划书里把它降级为"粗对齐/内部阶段" |
| R5 | **下视内参常量过期（1280×960 vs 实际 1920×1080）**，影响 `_align_to_class` 的 2-ray 三角化 | `arrow_surfacer.py:_DOWN_*`、`task_runner.py:_triangulate`、`position.py:CAM_PARAMS`、场景/实机分辨率、`git log a72852d` | 对准目标点系统性偏移/无解，且无测试 | 修单一事实源（复用 `position.CAM_PARAMS` 或从图像 shape 现算）；上 GPU 实测 |
| R6 | **标定为空 + 实机 HFOV 未标定** | `vision.py:_init_undistort`、`docs/perception.md` 已知局限 1/2 | 3D 坐标/对准精度无依据；边缘像素畸变直接进射线 | 先标定再承诺精度；标定后同步 `position` 内参来源 |
| R7 | **`/perception/objects` 只增不删、START 后不重置** | `position.py:_broadcast_objects`（全量重发 `object_memory`，无删除/清空代码） | LLM 把历史目标当当前目标；重发 START 后坐标错系 | 加 TTL/清空（G4）；Agent 侧用时间戳+检测新鲜度二次核验 |
| R8 | **位姿新鲜度 B20**（PoseInfo 15.58 Hz、最大空洞 0.5–0.65 s） | `docs/interfaces/topic_rates.md §2`、`docs/roadmap.md` B20 | 3D 定位/对准在运动中偏 0.1–0.3 m 量级【静态推导】 | 计划书标注；可选让感知改用 `/zit6/state/pos`（30 Hz，6 元素含 RPY，`topic_contract.md §4`；但没有 odom 原点字段） |
| R9 | **检测/相机频率未实测，仿真实际帧率远低于设计值** | `topic_rates.md` 欠 sil-gpu 快照、`stonefish_notes.md`、devlog 2026-09-16 | Agent 的"实时性"预算无法确定 | 上 GPU 后先补 sil-gpu 频率快照 |
| R10 | **RELIABLE 大图 QoS**（相机与所有发布者无 best-effort） | `docs/interfaces/topic_rates.md §3` | 订阅大图的 Python 消费者丢帧/积压；Agent 若用 DDS 会拖慢感知 | Agent 用 MJPEG；如需 DDS 订阅，请求 `BEST_EFFORT` 并只取最新帧 |
| R11 | **`_search_for_class`/微步技术债 B22**：一次搜索上万条 action goal、每步 ERROR 日志 | `task_runner.py:_search_for_class`、`docs/roadmap.md` B22 | 最坏数分钟、日志刷屏、无法中止（只能 `/task/stop`） | 不把搜索暴露给 Agent；后续迁速度命令（B22 已列，但需 GPU 验证） |
| R12 | **`task_runner` 启动即自动跑 `tasks.json`**（非 debug 模式） | `task_runner.py:main` | Agent 若与自动任务同时存在，运动被抢/冲突 | Agent 集成用 `debug_mode:=true` 并替换/清空任务列表；这是运动侧决策，需 Lead 确认 |
| R13 | **`tasks.json` 里若干参数是死参数**：`align_ema_alpha`（读 ROS 参数而非 task params）、`marker_class_ids`、`stop_when_marker` | `task_runner.py:__init__/_align_to_class`、`line_follower.py:execute` | 按 JSON 调参不生效，行为与配置不符 | 计划书的技能参数表只列真正被读取的键 |
| R14 | **ArUco 依赖 YOLO 模型加载成功**；仅前视、只给 ID | `vision.py:_process_frame`（`_aruco_frames` 在模型早退之后） | 模型缺失时 ArUco 静默失效 | 列入"模型必须存在"的部署前置 |
| R15 | **计划书若逐条引用 `docs/perception.md` / msg 注释会踩坑**（"30 Hz 位姿源""class_name""world_* 是 NED"等） | 见 §2.3.2/§3.1/§3.4 各条 | 文档与代码在多处漂移（camera_name、class 名、坐标系名、frequency） | 以本文件的【代码事实】为准，冲突处已标注 |

---

## 9. 未确认 / 待实测清单（计划书应写成"待验证"的点）

1. **AGX 上的权重**：实际部署的 `.pt` 是哪一份、`model.names` 是什么（仓库内两份都不匹配代码假设）；
   YOLO 推理耗时/检测频率（每帧 2 次、两相机抢锁）。
2. **实机相机真实帧率**：`vision` 没设 `CAP_PROP_FPS`；实机 MJPG 解码 + q80 重编码的实际 CPU 占用（AGX）。
3. **MJPEG 快照的 JPEG 大小与端到端延迟**（给 VLM 的图尺寸/缩放策略）；`/front_annotated` 是否包含
   LineState 文字（代码上有）以及在实际分辨率下是否可读。
4. **`_align_to_class` 在 1920×1080 输入下的实际行为**（双目三角化是否经常无解；单目退化频率；
   一次对准实际耗时）——需要带相机的 GPU 场景实测（`canyon_vision_dvl.scn`），且要换成正确分割权重。
5. **`follow_line` / `arrow_surface` / `release_sampler` 的端到端成功率与耗时**（仓库内无验收记录；
   B22 明确说这 5 处微步未在带相机场景验证）。
6. **`/perception/objects` 的真实精度/多实例关联**（docs 已知局限 6；仅有一次 3 射线/0.39 m 的仿真记录）。
7. **实机外参/HFOV/畸变**（N1 残留：offset 数值未实机复测；标定全空）。
8. **仿真相机实际帧率**（需要 sil-gpu 快照；历史值 8–10 Hz 来自 pre-T5/不同场景配置）。
9. **go2rtc 在 AGX 上的可行性/CPU 成本**（二进制未入库；arm64 下载脚本存在）。
10. **`/task/exec` 作为 Agent 技能入口的并发/超时语义**（`_debug_executing` 只允许单任务；`timeout>0`
    会覆写内部所有 action 超时——必须传 0）。

**测量注意**：`ros2 topic hz` 在大图 RELIABLE 话题上会严重低估（1.93 Hz vs 实际 ~9.5 Hz，
`workspace_sim/stonefish_notes.md`）；相机频率应看写者侧日志（`camera_relay -p log_rates:=true`）。

---

## 10. 与任务描述里假设的差异（明确写出）

1. **"原始图像话题（sim/real 各是什么）"**：仿真有 ROS 图像话题；**实机没有任何 ROS 图像话题**，
   只有 MJPEG `:8090`（+ 可选 go2rtc `:1984`）。Plan 若写"从 Image 话题取图"必须分模式。
2. **"YOLO 检测/分割"**：代码用 `ultralytics` 且 `LineState` 依赖 `result.masks`（分割），但**默认权重文件是
   detect 模型**；仓库内唯一的分割权重只认 `pipe` 一类且 `class_id=0`（与代码假设的 `pipe=3` 不符）。
   ⇒ 不能假设"分割 + pipe 检测可用"。
3. **"/perception/annotated/* 缺口"**：确认存在（B5、无发布者、GUI 在等），但不是"感知节点忘了发"，
   而是 `vision` **刻意**不在实机路径创建 ROS Image；补它是有 DDS 成本的架构选择。
4. **"`_align_to_class` 循环次数/退出条件"**：没有收敛退出条件；固定 200 次后**无条件 True**；
   入口搜索另算（最坏 1.38 万条 SET goal）。"对准到某物体"的坐标是**下视双目自行三角化**的结果
   （不是 `/perception/objects`），单目时是"机器人位置+0.1 m"假点。
5. **"从 200 次循环估算耗时"**：按服务端 `_wait_reached` 0.1 s 轮询粒度，≈**10–25 s**（未实测）；
   若触发搜索，数分钟~数十分钟（静态推导）。
6. **class_id 表**：`position.py` 的 `CLASS_NAMES` 与当前默认权重、`tasks.json`、任务默认值**四者不一致**；
   计划书不能直接引用 `docs/perception.md`/msg 注释里的类别名。
7. **位姿频率**：文档一律写 30 Hz，完整栈实测 **15.58 Hz**（B20，未修）。
8. **`/perception/objects` 坐标系**：msg 字段名是 `world_*`、注释写 NED/Depth，实际是 **odom 系**；
   计划书引用时应写"odom"（= BasicMotion 的 target 系），并注意 START 会改原点。
9. **"AGX 取图开销"**：仓库内**没有任何实测**；本文件只给成本结构与测法。不要在计划书里写具体 ms/百分比。
10. **验证环境**：本仓库里视觉链路的任何验证都需要**带相机的 GPU 会话**（console 仿真不出图，
    `docs/roadmap.md` B13）；本机无 `/dev/dri`。计划书的验收项必须写明"在 AGX/GPU 会话上测"。

---

## 附：本次调研的证据锚点（速查）

- 源码：`workspace_auv/src/uv_perception/uv_perception/vision.py`、`.../position.py`；
  `workspace_auv/src/uv_task/uv_task/{task_runner,line_follower,arrow_surfacer}.py`；
  `workspace_auv/src/uv_control/uv_control/basic_motion.py`；
  `workspace_sim/src/uv_sim/uv_sim/camera_relay.py`；
  `workspace_sim/src/stonefish_ros2/src/stonefish_ros2/ROS2Interface.cpp`；
  `workspace_sim/src/stonefish_ros2/Data/xunyun_fixed.scn`。
- 消息：`workspace_auv/src/uv_msgs/msg/{Detection,DetectionArray,ObjectPosition,ObjectPositionArray,LineState,PoseInfo}.msg`；
  `uv_msgs/srv/{RunTask,ExecTask}.srv`；`uv_msgs/action/BasicMotion.action`。
- 配置/权重：`workspace_auv/src/uv_task/config/tasks.json`；
  `workspace_auv/src/datas/WUURC2026_sim_719.pt`、`WUURC2026simSegment.pt`（`torch/ultralytics` 静态加载元数据）。
- 契约/规范文档：`docs/interfaces/topic_contract.md`（§2/§5/§9）、`docs/interfaces/topic_rates.md`（§2/§3）、
  `docs/interfaces/service_action_contract.md`（§6–§8）、`docs/node_parameters.md`（vision/position/task_runner）、
  `docs/frames/frame_convention.md §7`、`docs/frames/extrinsics_reference.md`、
  `workspace_auv/docs/perception.md`、`workspace_auv/src/uv_perception/GO2RTC.md`、
  `docs/roadmap.md`（B5/B13/B20/B22）、`workspace_sim/stonefish_notes.md`。
- 运行时记录：`devlog/2026-09-16_status.md`（GPU 验收：模型加载、detection→position 链路、下视 stitched 14.5–16.4 Hz）、
  `devlog/2026-07-19_status.md`（默认模型更新）、`devlog/2026-07-21_status.md`（多实例关联与旧 class 表）。
