# 真机部署目标与本地推理栈（Jetson AGX Orin 32GB × Qwen 小模型 VLM）

> 任务：为「AUV 相机-视觉 Agent」计划书提供「部署目标与本地推理栈」事实依据。
> 范围：只读仓库 + 公开网络资料；**未安装任何软件、未在真机/GPU 上跑推理**。
> 所有外部资料 2026-10-20 抓取，链接见 §14；仓库事实以 `path:symbol` 标注；估算给出可复算公式。
> 证据标注约定：`[仓库]` 源码/文档/git 历史可查；`[实测-第三方]` 第三方公开 benchmark；
> `[估算]` 本文按公式推算；`[未核实]` 抓不到一手依据。

---

## 0. 结论先行（2026-10-20 晚：最终选型；取代 §0.5 / §6.4 / §11 旧建议）

**实机（AGX Orin 32GB）**：**Qwen3.5-9B-Instruct 原生多模态**，GGUF `Q4_K_M`（5.68 GB）+
`mmproj-F16`（0.918 GB），llama.cpp `llama-server`（CUDA sm_87）。
**仿真（在线后端）**：**同一 checkpoint** `qwen/qwen3.5-9b`（OpenRouter 已托管且支持图片输入），
保证「在线智能程度 ≤ 实机」；两边都关闭思考模式（thinking）。
旧的「Qwen3-VL-4B 首选」写于同日上午（当时未纳入 Qwen3.5 小尺寸开源信息），现降为备选，
旧结论保留在 §0.5 作为证据链。

### 0.1 选型表（本地 / 在线成对，2026-10-20）

| 用途 | 模型 | 形态/大小 | 运行环境 | 备注 |
|---|---|---|---|---|
| 实机本地 | **Qwen3.5-9B-Instruct** | Q4_K_M GGUF 5.68 GB + mmproj-F16 0.918 GB | AGX Orin 32GB + llama.cpp CUDA | 全栈 ≈8 GB，余量≈3×；原生多模态（early fusion） |
| 仿真在线 | **qwen/qwen3.5-9b**（同 checkpoint） | 托管 fp4（Darkbloom 端点） | OpenRouter 或任意同款 OpenAI 兼容托管 | fp4 精度 ≤ 本地 Q4_K_M，满足「在线不高于实机」 |
| 延迟回退 | Qwen3.5-4B | Q4_K_M 2.74 GB + mmproj-F16 0.67 GB | 同上 | 仅当 9B 实测 >10 s/决策；回退时**在线也必须换 4B**，不能留 9B |
| ❌ 不用 | Qwen3.5-35B-A3B / 27B | Q4 权重 ≈20 GB+ | 32 GB 很紧，且在线更强 | 违反「在线 ≤ 实机」约束，不选（可另做离线教师/裁判） |

依据（2026-10-20 抓取）：
- `[外部]` HF `Qwen/Qwen3.5-9B` config：`Qwen3_5ForConditionalGeneration`、pipeline `image-text-to-text`（原生多模态）、
  262144 ctx、32 层 hybrid linear/full attention（每 4 层一个 full attention）、hidden 4096、
  vision ViT 27 层 / hidden 1152 / patch16 / merge2。
- `[外部]` HF `unsloth/Qwen3.5-9B-GGUF` 文件列表：`Qwen3.5-9B-Q4_K_M.gguf` 5.68 GB、
  `mmproj-F16.gguf` 0.918 GB（另有 Q6_K 7.46 GB、Q8_0 9.53 GB 可选）。
- `[外部]` OpenRouter `/api/v1/models`：`qwen/qwen3.5-9b` 输入模态 `text+image+video`、262144 ctx、
  endpoint `Darkbloom | fp4`、prompt \$0.08/M、completion \$0.13/M、支持 `response_format` /
  `structured_outputs` / `tools` / `reasoning`。
- `[外部]` llama.cpp：Qwen3.5 文本架构支持 PR #19468 于 2026-02-10 合入；2026-10-20 的 b11755
  nightly 提供 **aarch64 CUDA 预编译包**（`llama-b11755-bin-ubuntu-cuda-13.4-arm64.tar.gz`）。
- 以上全部**未在 AGX 上实测**（本机无 Jetson）；S1 冒烟前只能算「证据充分的选型」，不是实测结论。

### 0.2 为什么是 9B，而不是 4B / 35B-A3B

1. **32 GB 不是瓶颈**：9B Q4 全栈约 8 GB（模型 6.6 + KV/runtime ≈1.5），扣掉 JetPack/OS/ROS
   仍有约 3 倍余量；原来「4B 优先」是 Qwen3-VL 时代（4B 是 4bit 下延迟/能力平衡点）的结论，
   Qwen3.5 小尺寸把 9B 拉进了同一延迟预算。
2. **你的新约束决定方向**：在线模型必须 ≤ 实机。当前可核实的在线 Qwen3.5 最小托管是 **9B**
   （OpenRouter；4B/2B/0.8B 未见托管）。本地选 9B 才能做到**同款同规模**，仿真结论对真机最有预测力。
3. **35B-A3B 不合适**：Q4 权重 ≈20–21 GB + 视觉投影 + KV，32 GB 统一内存下只剩很小余量给
   ROS/YOLO/OS；且它比本地 9B 强 → 直接违反「在线不高于实机」。它适合当**离线教师/难例裁判**，
   那是另一条评测线，不进本 agent 的仿真闭环。
4. **9B vs Qwen3-VL-8B**：同尺寸档，Qwen3.5 是新一代原生 early-fusion 多模态；若 Jetson 上
   Qwen3.5-9B 的 llama.cpp 视觉链路验证不过，才退回成熟的 Qwen3-VL-8B（Q4 9.1 GB 也装得下）。

### 0.3 关键参数与启动命令（AGX 32GB）

| 参数 | 值 | 理由 |
|---|---|---|
| 量化 | Q4_K_M + mmproj-F16 | 质量/速度平衡；视觉投影保持 FP16 |
| 上下文 | 4096（必要时 8192） | prompt 很小；ctx 越大 KV/内存越多 |
| 图像 | 长边 640~960（≈300~900 image tokens） | 最便宜的延迟优化；`camera.py` 默认已是 960 |
| 输出 | `max_tokens ≤128`、temperature 0.1 | JSON 决策，短输出 |
| 思考模式 | **关**（本地 `chat_template_kwargs.enable_thinking=false`；在线 `reasoning.enabled=false`） | 默认开启会吃光 128 token 预算 |
| FA | **先 `-fa off`** | 已知 bug：CUDA flash-attn 视觉 embedding 偏差（见 §0.4） |

```bash
# 1) 模型（约 6.6 GB）
huggingface-cli download unsloth/Qwen3.5-9B-GGUF \
  Qwen3.5-9B-Q4_K_M.gguf mmproj-F16.gguf --local-dir ~/models/qwen3.5-9b

# 2) llama.cpp：优先 aarch64 CUDA 预编译包（b11755，要求 JetPack CUDA 13.4），
#    否则源码编译（Jetson 自带 nvcc，sm_87）：
#    cmake -B build -DGGML_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES=87 && cmake --build build -j

# 3) 启动（单槽、关思考、先关 FA）
./llama-server \
  -m ~/models/qwen3.5-9b/Qwen3.5-9B-Q4_K_M.gguf \
  --mmproj ~/models/qwen3.5-9b/mmproj-F16.gguf \
  --host 127.0.0.1 --port 8080 --alias qwen3.5-9b \
  -ngl 99 -c 4096 -np 1 --jinja -fa off \
  --chat-template-kwargs '{"enable_thinking": false}'
```

在线端（仿真）：

```bash
export AGENT_LLM_BASE_URL=https://openrouter.ai/api/v1
export AGENT_LLM_MODEL=qwen/qwen3.5-9b
export AGENT_LLM_API_KEY=<your-key>
# config/agent_backend.yaml → online.extra_body.reasoning.enabled=false
```

> 国内网络如无法访问 OpenRouter：换成任意托管**同一 Qwen3.5-9B checkpoint** 的 OpenAI 兼容服务
> （百炼/SiliconFlow/自建 vLLM 均可），只改 `base_url/model/api_key`；**不要换更大的模型**，
> 否则一边破坏「在线 ≤ 实机」，一边拿在线结果高估真机能力。

### 0.4 已知风险与验收门槛

- **未实测**：本机无 Jetson，以上均为文件系统/公开 API/配置级证据；必须在 AGX 上做 S1 冒烟（§11.1）。
- **llama.cpp CUDA 视觉 bug**：issue #29629（open，2026-09-29）报告 Qwen3.5 / Qwen3-VL 在 CUDA
  flash-attn 下视觉 embedding 与 FA-off 不一致（最坏 token cos 0.64~0.74；CPU FA-on 与 CUDA FA-off
  仅差 ~0.2%）。**先 `-fa off` 跑通，并用固定测试图对比；不要默认开 FA。**
- **9B 在 Orin 的速度只是估算**：按 204.8 GB/s ÷ 5.7 GB ≈ 36 tok/s 上限，推 decode 12~20 tok/s、
  TTFT 2~4 s（960 图）；S1 实测门槛：**TTFT ≤5 s、decode ≥10 tok/s、常驻内存 ≤10 GB**，
  连续 10 min 0.5 Hz 不热降频。达不到先减图（640）/减输出（96），再考虑 4B 回退。
- **在线口径**：OpenRouter 的 fp4 端点只是「同 checkpoint 的托管实现」；换服务商仍须是 Qwen3.5-9B。
  价格/可用性以服务商控制台为准（本文抓取价仅作量级参考：单次决策 ≈ \$0.0002）。
- **离线现场**：比赛/演示断网时 `backend:=local` 是唯一后端；在线只用于仿真/回放/难例兜底。

---

## 0.5 旧结论（2026-10-20 上午，基于 Qwen3-VL-4B；已被 §0 取代，保留作证据链）

**一句话**：AGX Orin 32GB 的 32 GB 统一内存对 3B/4B/7B/8B 的 4bit VLM 都**不是瓶颈**；
瓶颈是**单张千 token 级图像输入的 prefill 延迟 + 视觉编码器 + 与 YOLO/ROS 抢 GPU/CPU**。
真机首选 **Qwen3-VL-4B-Instruct（GGUF Q4_K_M / mmproj Q8）+ llama.cpp(`llama-server`) CUDA**；
**3B 档够用但优先 4B**；**7B/8B 只在评测证明 4B 不够时上**，且必须把决策做成低频事件驱动。

| 结论项 | 结论 | 依据 |
|---|---|---|
| 7B/3B「大约可行」 | ✅ 内存可行，**但延迟/带宽代价被低估**：8B Q4 单张 720p 图 TTFT≈4.0 s、decode≈18.6 tok/s；4B Q8 TTFT≈1.83 s、23.2 tok/s（AGX 32GB, llama.cpp） | `[实测-第三方]` §5.2 |
| 3B 够不够 | 够做「场景描述/OCR/JSON 输出/粗定位」；**工具调用与多步决策不如 Qwen3-VL-4B**。若只能二选一：**4B > 3B**（多约 1~1.5 GB 内存，能力代际提升）；3B 仅在需要极限低延迟时选 | §7 |
| 最小可用规格 | **Qwen3-VL-4B-Instruct Q4_K_M**，ctx 4~8K，输入图缩到 640~960 长边（300~1200 图像 token），`max_tokens≤128` | §4/§5 |
| 内存 | 4B Q4 全栈（含 ROS+YOLO+OS）≈ **9~12 GB / 32 GB**；8B Q4 ≈ **12~15 GB**；7B Q4（Qwen2.5-VL）≈ **11~14 GB** | §4.5 |
| 延迟 | 4B 本地单次决策（1 图 + 工具调用）≈ **3~6 s**；8B ≈ 7~11 s；云端（DeepSeek flash）≈ 2~5 s（含网络，未核实） | §5.5/§8 |
| 成本 | 云端按 DeepSeek flash 计：单次 ≈ **$0.0004**，1 万次 ≈ **$4**；无外网时必须本地降级 | §8.2 |
| **最优先阻塞项** | ① 实机当前很可能**不是 Ubuntu 24.04/ROS 2 Jazzy**（有 Foxy/Python 3.8/3.9 痕迹），与仓库主分支冲突；② 仓库无任何 Jetson Orin/JetPack 版本记载；③ 无真实图像评测集（`datasets/` 未入库、`uv_recordings/` 为空） | §2.6/§2.7 |

**给用户的直接修正**：原判断「7b 或 3b 千问大约可行」应改为
「**3B/4B 可行且够用；7B/8B 能装下但交互延迟对 AUV 决策链偏高，只在 4B 评测不过时升级**」；
且「1 张图约 1000+ token」在仓库真实分辨率（1280×960 单眼）下成立（Qwen3-VL≈1200、Qwen2.5-VL≈1564），
**但可以主动降到 640×480（300~391 token）把 prefill 砍 3~4 倍**——这是最便宜的优化。

---

## 1. 证据分级与方法

- `[仓库]`：`/home/origin/YouLong_AUV_Control_System` 源码、launch、docs、devlog、git 历史（含其它分支的只读 `git show`）。
- `[实测-第三方]`：公开资料中的实测数字，注明设备/量化/引擎；**不是本机或本车实测**。
- `[估算]`：按本文给出的公式推算，带输入假设。
- `[未核实]`：抓不到一手依据，或只有社区二手说法。
- 未做的事：未安装/编译任何推理框架，未下载模型，未启动仿真（本机无 `/dev/dri`），未接触真机 `192.168.16.10`。

---

## 2. 仓库现状（真机部署视角）

### 2.1 真机入口 `real_bringup.py`

`[仓库]` `workspace_auv/src/uv_bringup/launch/real_bringup.py:generate_launch_description`：
唯一实机入口，**自身不声明节点**，只 include 各包 launch（「节点定义归各包，系统预设只做编排」）。

| 参数（默认） | 作用 | include 的 launch |
|---|---|---|
| `enable_agent=true` | micro-ROS agent（MCU 串口链路） | `uv_hm/hm_launch.py` |
| `enable_motion=true` | `basic_motion` 运动 Action Server | `uv_control/control_launch.py` |
| `enable_ai=true` | `vision` + `position` 感知 | `uv_perception/perception_launch.py`（`sim_mode:=false`） |
| `enable_nav=false` | A* 导航（需 basic_motion 已 START） | `uv_nav/nav_launch.py` |
| `enable_task=false` | JSON 任务执行器 | `uv_task/task_launch.py` |

`[仓库]` `uv_hm/launch/hm_launch.py`：默认 `serial_dev=/dev/ttyUSB0`、`serial_baud=921600`，
agent 默认找 `~/micro_ros_agent_ws/install/...` 或 `PATH` 上的 `micro_ros_agent`。
`[仓库]` `uv_perception/launch/perception_launch.py`：参数只有 `sim_mode` / `model_path` / `enable_gortc`。

**含义**：Agent 接入点天然存在——真机栈只跑 `real_bringup.py`，新增 `uv_agent` 只需加一个
`enable_agent_llm`（或类似）参数 + 一个 include，不碰现有节点（接入规范见另一份 sim_test 调研）。

### 2.2 运行环境与依赖

| 项 | 事实 | 证据 |
|---|---|---|
| ROS 版本（仓库主分支） | **ROS 2 Jazzy** | `[仓库]` `README.md:3,158`；`docs/roadmap.md` B9「ROS 2 Jazzy；GCC 13.3…OpenCV 4.6」 |
| Python（仓库构建产物） | **3.12** | `[仓库]` `workspace_auv/install/uv_perception/lib/python3.12/` |
| 本机开发环境（只作对照） | Ubuntu 24.04、`/opt/ros/jazzy`、Python 3.12.3、**无 `/dev/dri`（无 GPU）** | `[仓库/本机]` 现场检查 |
| 感知依赖 | `cv2`、`numpy`、`ultralytics`（YOLO）；`package.xml` **没有声明**它们 | `[仓库]` `vision.py` imports；`docs/architecture/node_dependency.md:57`（D2 已知缺口：「`rosdep` 装不全」） |
| YOLO 权重 | `workspace_auv/src/datas/WUURC2026_sim_719.pt`（5.4 MB）、`WUURC2026simSegment.pt`（6.0 MB），均为**仿真训练**；`.pt` 被 `.gitignore` 忽略 | `[仓库]` `ls -la workspace_auv/src/datas/`；`.gitignore:24-25`；devlog 2026-07-05「实车泛化待验证」 |
| LLM/AI 推理依赖 | **没有任何** LLM 运行时：全仓无 `transformers/llama/ollama/vllm/openai` 依赖，无 `.gguf`/`.engine`/`.onnx` | `[仓库]` 全仓 grep |
| 部署方式 | `scripts/deploy.sh`（rsync）→ 默认 `nvidia@192.168.16.10:~/YouLong_AUV_Control_System`；只同步文件，**不安装依赖、不在板上编译** | `[仓库]` `README.md:57-69`、`scripts/deploy.sh:21-22,55` |

### 2.3 相机与图像链路（Agent 取图的现状）

`[仓库]` `uv_perception/uv_perception/vision.py`：

| 常量 | 值 | 含义 |
|---|---|---|
| `FRONT_CAMERA_DEVICE` / `DOWN_CAMERA_DEVICE` | `/dev/video0` / `/dev/video2` | 实机两个 V4L2 设备（每个设备输出左右目拼接图） |
| `FRONT_CAPTURE_RESOLUTION` | `(2560, 960)` | 前视拼接（单眼 **1280×960**） |
| `DOWN_CAPTURE_RESOLUTION` | `(3840, 1080)` | 下视拼接（单眼 **1920×1080**） |
| 采集格式 | `CAP_PROP_FOURCC='MJPG'`（USB MJPEG） | 主机侧 OpenCV 解码 |
| MJPEG 转发 | 本地 `:8090` → go2rtc `:1984`；**每帧 `cv2.imencode('.jpg', q=80)`** | `_update_stream_frame()`；前/下视各一份 |
| 检测 | 4 通道 YOLO（front/down × left/right），**共享模型 + 推理锁串行**；默认 ultralytics 输入 640 | `_detect()`（`with self._inference_lock`） |
| 数据集采集 | `save_dataset=true` 时每通道 **5 fps、JPEG q95、整幅未切分原图** | `_save_frame()` |
| ROS 图像 | **实机模式不发 `sensor_msgs/Image`**，图像只在进程内 + MJPEG | `GO2RTC.md`；`vision.py` docstring |

**对 Agent 的含义**：
1. 实机**没有现成的 ROS 图像话题**可订阅（与仿真 `/auv/*/stitched` 不同）；Agent 取图最省事的路径是
   go2rtc 的 HTTP 口（`:1984`，或直接 `:8090` 的 MJPEG 流）取一帧，或新增一个「缩略图 snapshot 话题」。
2. `vision` 已经在**每帧**做全帧 JPEG 编码（下视拼接 3840×1080，12.4 MB BGR → JPEG）。
   Agent 若再对同一帧做 resize + base64，会额外吃 CPU；应尽量复用已编码帧/只做缩小。
3. 真实分辨率为 1280×960（前视单眼）与 1920×1080（下视单眼），比仿真验收用的分辨率大；
   VLM 图像 token 数应按此计算（§5.1），或由 Agent 主动降采样。

### 2.4 数据目录

- `[仓库]` `workspace_auv/uv_recordings/`：**空目录**（无 bag/无录像）。
- `[仓库]` `datasets/`、`workspace_auv/datasets/` 在 `.gitignore:61-65` 中；仓库内**不存在**真实数据集。
- `[仓库]` `vision` 的 `dataset_dir` 默认 `~/.ros/auv_dataset`（找不到 `.git` 仓库根时），运行时可用 `-p dataset_dir:=` 覆盖；
  采集 5 fps JPEG q95 的整幅拼接图（前视 ~7.4 MB/帧 BGR、下视 ~12.4 MB BGR，JPEG 后约 0.3~1.5 MB/帧），
  **每小时约数 GB**（`[估算]` 2 通道 × 5 fps × ~0.5 MB ≈ 5 MB/s ≈ 18 GB/h，取决于画面复杂度）。
- 相机型号/厂商/镜头参数：仓库**没有任何记录**（`[未核实]`）；可确认的只有「2 个 USB V4L2 设备 + MJPG 格式 + 上述分辨率」。
- **这是 Agent 评测的最大缺口**：没有真实图像 → 无法离线比较 3B/4B/7B 在真实水下画面上谁够用。

### 2.5 devlog / third_party 里关于「AGX」的记载

- `[仓库]` `third_party/AUV_zit6_cmake/docs/protocols/与AGX.md`：**「AGX」是本项目对「上位机/机载电脑」的称呼**，
  文档定义 MCU↔AGX 的 micro-ROS 协议（`/zit6/cmd/*`、`/zit6/state/*`、心跳 `/zit6/cmd/agxhbt`、
  `type_mask` 是 skip-mask、6-DOF 顺序 `[x,y,z,roll,pitch,yaw]` 等）。**全文没有 Orin 型号、内存、JetPack 版本。**
- `[仓库]` `devlog/2026-07-05_status.md:24-88`：整张分层表 **「实机 ❌」**（uv_control/perception/nav/task 全未实机验证）。
- `[仓库]` `docs/architecture/sim_real_boundary.md:1-10`：**当前阶段只做 SIL**，HIL/REAL 标 ⏸、不参与验收；
  `devlog/2026-09-16_status.md:213`：用户决定「当前只做 SIL，HIL/实机保留在册」。
- `[仓库]` `docs/roadmap.md` T7「实机就绪（接口预留，**待硬件确认**）」：待确认 DVL 型号/原始波束、
  MCU 是否 200 Hz 原始 IMU、双目标定计划——**仍无 Jetson 型号/系统版本条目**。
- `[仓库]` `[未核实]` **仓库中不存在**「Jetson Orin 32GB / JetPack x.y / CUDA 版本」的任何记载。
  唯一硬证据是部署目标用户 `nvidia@192.168.16.10`（NVIDIA 默认用户名）与 `download_go2rtc.sh` 的 arm64 分支。

### 2.6 关键冲突：仓库是 Jazzy/24.04，实机遗留 Foxy/Python 3.8-3.9 痕迹

这是部署评估里**最该先解决**的事实问题：

| 证据 | 内容 |
|---|---|
| `[仓库]` git `6c0a0ab`（2026-08-10，主分支） | 「实机适配…**Python3.8兼容**」；`position.py`/`aruco_decoder.py` 加 `from __future__ import annotations`，注释「Python 3.10 的 `X | None` 注解，**兼容机器人 3.8/3.9**」 |
| `[仓库]` git `robotcup` 分支 `6571417` | 「**适配foxy**」 |
| `[仓库]` `robotcup:workspace_auv/src/uv_camera/uv_camera/common.py:319` | 注释「`cancel_futures` was added in Python 3.9. **ROS 2 Foxy** commonly…」 |
| `[仓库]` `robotcup:workspace_sim/src/stonefish_ros2/CMakeLists.txt:55-56` | 「…so this package can be built in the **Foxy edge image** and in newer simulation…」 |
| `[仓库]` `docs/roadmap.md` B7 | 「参考架构已存在于 `robotcup` 分支（可借鉴，不可直接合并：**Foxy**、包名 `uv_camera`、落后 17 提交）」 |
| `[仓库]` `robotcup:scripts/record_go2rtc.sh:27` | 「默认主机是 **AGX(跑 uv_camera + go2rtc)**」，`GORTC_HOST=192.168.16.10`、端口 8090 |
| `[仓库]` `robotcup:workspace_auv/src/uv_bringup/launch/real.launch.py` | 实机感知参数：`sim_mode=false`、`inference_fps=5.0`、`inference_threads=2`、`confidence=0.8`、`enable_gortc=true` |

**推断（`[估算/待现场确认]`）**：AGX 上现役的「边缘镜像」很可能是 **Ubuntu 20.04 + ROS 2 Foxy（Python 3.8）**，
而本仓库主分支是 **Ubuntu 24.04 + ROS 2 Jazzy（Python 3.12）**。若属实：
- 主分支的 `real_bringup.py` **无法在现役 AGX 镜像上直接 `colcon build`**（Jazzy 不提供 20.04 的 apt 包）；
- 要么给 AGX 刷 **JetPack 7.2+（Ubuntu 24.04）** 后原生跑 Jazzy；要么用 **aarch64 的 Jazzy 容器**
  （前提是 JetPack 6/7 内核 + NVIDIA container runtime），**不能**在 Foxy 镜像里「补装」Jazzy。
- 该冲突与 LLM 部署同源：Jetson Linux 版本决定 Ubuntu/Python/CUDA/ROS 全线版本（§3.2）。

### 2.7 仓库事实小结（真机）

- 真机栈结构完整，但 **REAL 路径从未验收**（SIL-only 是当前项目决定）。
- 相机是 2 个 USB/V4L2 MJPEG 设备（各带左右目拼接），实测分辨率 1280×960（前视单眼）/1920×1080（下视单眼）。
- 唯一 AI 推理是 YOLO（ultralytics + PyTorch `.pt`），**无任何 LLM/VLM 运行时**，`.pt` 不入库。
- 真实图像/数据集**零留存**（`datasets/` 忽略、`uv_recordings/` 空）。
- 无 AGX/JetPack 型号记录；有 Foxy/Python 3.8-3.9 遗留痕迹，与主分支 Jazzy 冲突——**部署前第一件事是现场确认环境**。

---

## 3. Jetson AGX Orin 32GB 的事实

### 3.1 规格（NVIDIA 数据表，第三方规格书转引）

`[外部]` NVIDIA 官方数据（DS-10662-001；此处经 MiiVii BRD602 规格书转引，数值与 NVIDIA 公开规格一致）：

| 项 | Jetson AGX Orin 32GB | 说明 |
|---|---|---|
| AI 算力 | **200 TOPS INT8** | 64GB 版为 275 TOPS |
| GPU | **1792 CUDA cores / 56 Tensor cores**，Ampere，最高 **930 MHz** | 64GB：2048/64，1.3 GHz |
| CPU | **8× Arm Cortex-A78AE v8.2**，最高 2.2 GHz | 64GB：12 核 |
| 内存 | **32 GB 256-bit LPDDR5，204.8 GB/s** | 与 64GB 同带宽；CPU/GPU 共享 |
| DLA | 2× NVDLA v2.0，最高 1.4 GHz | 可跑小检测网（TensorRT） |
| 视频 | 编解码多路 4K/1080p（H.265/H.264/AV1/VP9） | 对 MJPEG USB 相机走 CPU 解码，不直接受益 |
| 功耗 | **15W / 30W（默认）/ 40W / MAXN** | `nvpmodel` 模式；见 §3.3 |
| 存储 | 模块自带 64 GB eMMC；开发套件另有 NVMe | 模型/数据放 NVMe |

`[外部]` NVIDIA Jetson Linux r36.4.4 开发者指南给出 AGX Orin 32GB 的 NVP 模式：
MAXN / 15W(Mode1) / 30W(Mode2，默认) / 40W(Mode3)；内存频率 3200 MHz（15W 档降到 2133）。
**MAXN 不保证性能**（会热/功耗限频），NVIDIA 明确说重负载长时间跑 MAXN 不建议。

### 3.2 JetPack 版本线与兼容性（2026-10 现况）

`[外部]` NVIDIA JetPack 下载/归档页：

| JetPack | Jetson Linux | 发行版 | CUDA | TensorRT | 支持 Orin？ | ROS 2 官方档位 |
|---|---|---|---|---|---|---|
| 7.2.1（2026-08） | 39.2.1 | **Ubuntu 24.04** | **13.2.2** | 10.16.2 | ✅ Orin Family | **Jazzy（24.04）** |
| 7.2 / 7.1 / 7.0 | 39.x / 38.x | Ubuntu 24.04 | 13.x | 10.x | 7.2 起支持 Orin；（7.0/7.1 仅 Thor） | Jazzy |
| 6.2.3（最新 6.x） | 36.5.2 | **Ubuntu 22.04** | 12.6 | 10.3 | ✅ Orin 系列 | Humble（22.04） |
| 5.1.7（最新 5.x） | 35.6.5 | Ubuntu 20.04 | 11.4 | 8.x | ✅ Orin 系列 | Foxy（20.04） |

**关键结论**：
1. 若 AGX 刷到 **JetPack 7.2+**，则 **Ubuntu 24.04 + CUDA 13.2 + Python 3.12** 与仓库 Jazzy 主分支**天然对齐**，
   ROS 2 Jazzy 可 apt 安装；这是推荐路径。
2. 若停在 **JetPack 6.x**（22.04/CUDA 12.6），ROS 2 官方档位是 Humble，跑 Jazzy 需容器/源码编译；
   但 PyTorch/Jetson 生态与 vLLM 容器在 6.x 上更成熟（16 GB 镜像、社区资料多）。
3. JetPack 7.2 是 **2026 年 6 月后**才把 Orin 纳入的较新版本；NVIDIA 论坛有 JP7.2 + Orin + PyTorch(cu132)
   的实测帖子（`[外部]` 见 §5.2/§6.2），说明 aarch64 torch wheel 可用，但**生态新、踩坑风险高**。
4. **TensorRT Edge-LLM SDK**（JetPack 7.1 引入）官方支持矩阵明确：
   **Jetson Orin = Official，JetPack 7.2 / CUDA 13.2 / SM87 / FP16-INT8-INT4 only**；
   其 API 已含 `Qwen25vl ViT Runner`、`Qwen3vl ViT Runner`，并有 OpenAI 兼容 HTTP server（实验性）。
   这是「追极限吞吐」的后备选项，不是首发方案（模型需 ONNX→TensorRT 转换，社区模型滞后）。

### 3.3 功耗/散热

- AGX Orin 32GB 是 **15~40W** 档；MAXN 才能放开 GPU 930 MHz。实机是密封舱/带风扇的载体板
  （常见载体如 MiiVii BRD602：整机典型功耗 60W、-25~70°C、带风扇）。
- Linux 侧观测：`sudo nvpmodel -q`、`tegrastats`、`cat /sys/devices/platform/gpu.0/load`。
- **风险**：4 路 YOLO + VLM 同时长时间跑，MAXN 下可能热降频；建议 30W 档 + 事件驱动 VLM，
  或把 YOLO 降到 2 路（前视一对 + 下视一对仍保留，但只推理需要的那路）。
- 本仓库 `vision.py` 固定 4 通道推理 + 2 路全帧 JPEG 编码，是 AGX 上最大的固定 CPU/GPU 负载；VLM 必须与它错峰。

---

## 4. 内存估算（可复算）

### 4.1 公式

```
KV cache/token = 2 × L × H_kv × d_head × bytes_per_elem        （2 = K 和 V）
KV cache 总量  = KV/token × context_tokens
权重内存       ≈ 参数量 × bits_per_weight / 8
VLM 额外       = 视觉塔（mmproj/vision encoder）权重 + 每图 image tokens 的 KV
总占用         = 权重 + 视觉塔 + KV(文本+图像) + 运行时(CUDA context/计算缓冲) + OS/ROS/其他
```

### 4.2 各候选模型的 KV 结构（来自 HF `config.json`）

`[外部]` Qwen 官方 HF config（经 `hf-mirror` 抓取；原始仓库：`Qwen/Qwen2.5-VL-3B-Instruct` 等）：

| 模型 | 文本层数 L | KV heads | head_dim | **KV/token（FP16）** | 视觉塔 |
|---|---|---|---|---|---|
| Qwen2.5-VL-3B-Instruct | 36 | 2 | 128 | **36 KB** | ViT 32 层/宽度 1280/patch14 |
| Qwen2.5-VL-7B-Instruct | 28 | 4 | 128 | **56 KB** | 同上（宽度 1280） |
| Qwen3-VL-4B-Instruct | 36 | 8 | 128 | **144 KB** | ViT 24 层/宽度 1024/patch16 |
| Qwen3-VL-8B-Instruct | 36 | 8 | 128 | **144 KB** | ViT 27 层/宽度 1152/patch16 |
| Qwen3-VL-2B（`[估算]`） | ~28 | ~4 | 128 | ~56 KB | — |

⚠️ **重要差异**：Qwen3-VL-4B/8B 的 KV 是 Qwen2.5-VL-3B 的 **4 倍**、7B 的 **2.6 倍**。
同样 8K 上下文：Qwen2.5-VL-3B 只有 288 MB，Qwen3-VL-4B 要 **1.18 GB**。
这直接影响长上下文下的 decode 速度与多轮历史保留策略。

### 4.3 量化文件大小

`[外部]` 官方 GGUF 发布物/Ollama 包体积（2026-10）：

| 模型 | 量化 | 权重文件 | 视觉塔(mmproj) | 备注 |
|---|---|---|---|---|
| Qwen2.5-VL-3B | GGUF Q4_K_M | **1.93 GB** | 0.845 GB (Q8_0) | ggml-org 官方 GGUF |
| Qwen2.5-VL-7B | GGUF Q4_K_M | **4.683 GB** | 0.853 GB | ggml-org 官方 GGUF |
| Qwen3-VL-2B | Ollama 包 | 1.9 GB（含视觉） | — | `ollama pull qwen3-vl:2b` |
| Qwen3-VL-4B | Ollama 包 / GGUF | **3.3 GB（含视觉）** | — | 官方 GGUF/FP8 亦有 |
| Qwen3-VL-8B | Ollama 包 / GGUF | **6.2 GB（含视觉）** | — | 同上 |
| Qwen2.5-7B-Instruct（纯文本） | GGUF Q4_K_M | ≈4.4 GB | 无 | 仅文本 |
| Qwen3-VL-30B/32B | Ollama 包 | 20/21 GB | — | AGX 32GB 可装但很紧，不推荐 |

### 4.4 工作集总表（单序列，`[估算]`，按 llama.cpp/llama-server）

假设：headless OS 1.0 GB；llama.cpp 运行时 = 0.5 GB + 权重的 6%；KV 用 FP16（默认），8K 上下文；
每图按 §5.1 的仓库分辨率计。

| 配置 | 权重 | 视觉塔 | KV@8K | 运行时 | OS | **合计** | 占 32GB |
|---|---|---|---|---|---|---|---|
| Qwen2.5-VL-3B Q4_K_M | 1.93 | 0.85 | 0.29 | 0.5 | 1.0 | **≈4.6 GB** | 14% |
| Qwen2.5-VL-7B Q4_K_M | 4.68 | 0.85 | 0.45 | 0.7 | 1.0 | **≈7.7 GB** | 24% |
| Qwen3-VL-4B Q4（≈3.3 GB 包） | ≈3.3 | 含 | 1.18 | 0.6 | 1.0 | **≈6.1 GB** | 19% |
| Qwen3-VL-8B Q4（≈6.2 GB 包） | ≈6.2 | 含 | 1.18 | 0.7 | 1.0 | **≈9.1 GB** | 28% |
| Qwen3-VL-2B Q4 | 1.9 | 含 | 0.47 | 0.5 | 1.0 | **≈3.9 GB** | 12% |

> 与第三方估算核对：Qwen2.5-VL-3B Q4 第三方算得 4.6 GB、7B 算得 7.7 GB（含 5376 token 上下文），
> 与上表一致（差异仅上下文 token 数不同）。
>
> **8bit（Q8_0）参考**：权重约为 4bit 的 2 倍——4B Q8 权重≈4.4 GB + KV 1.18 GB + 运行时/OS ≈ **7.5~8.5 GB**；
> 8B Q8 权重≈8.8 GB + KV 1.18 GB + 运行时/OS ≈ **11.5~12.5 GB**；
> 3B/7B（Qwen2.5-VL）Q8 分别约 **7~8 GB / 11~12 GB**。8bit 在 32 GB 上仍装得下，但 decode 会更慢（带宽翻倍）。

### 4.5 与 ROS/YOLO/相机共享 32 GB 的预算

`[仓库+估算]` 真机栈的非 VLM 内存开销：

| 项 | 估算 | 依据 |
|---|---|---|
| OS（headless/桌面） | 1.0~1.5 GB | Ubuntu 24.04 无 GUI；有桌面更多 |
| ROS 2 节点（rclpy × 6~8） | 0.5~1.0 GB | 纯 Python 节点 |
| `vision`：PyTorch + CUDA context + YOLO + ultralytics | **1.5~3.0 GB** | torch 运行时 + CUDA context 约 0.5~1.5 GB，模型/激活小 |
| 图像缓冲（4 路单眼 + 2 路拼接 + JPEG 缓存） | 0.1~0.3 GB | 下视拼接 BGR 12.4 MB/帧、前视 7.4 MB/帧，×2~4 份 |
| go2rtc / micro-ROS agent / 杂项 | <0.1 GB | — |
| **非 VLM 小计** | **≈3~6 GB** | |

→ **4B 全栈 ≈ 9~12 GB（30~38%）、8B ≈ 12~15 GB（38~47%）**；即便加上 5~10 GB 的数据/页缓存也远未触顶。
**内存不是选型瓶颈**；选型应由「延迟 + 质量 + 部署复杂度」决定。

⚠️ 但两个「内存类」陷阱仍在：
- vLLM 会按 `--gpu-memory-utilization` 预占一大块（统一内存上默认值会导致启动 OOM，需 0.6~0.85 且比物理比例更保守）；
- Ollama/vLLM 在统一内存上模型加载顺序不当会**静默回退 CPU**（见 §6.2/§9）。

---

## 5. 延迟估算（可复算）

### 5.1 图像 token 公式与仓库分辨率

`[外部]` Qwen2.5-VL：patch 14 + 2×2 merge → 约 **28 px/token**；Qwen3-VL：patch 16 + 2×2 merge → **32 px/token**。
（Qwen3-VL config 实测：`patch_size=16, spatial_merge_size=2`；Qwen2.5-VL：`patch_size=14, spatial_merge_size=2`。）

```
图像 token ≈ ceil(H / 28) × ceil(W / 28)    # Qwen2.5-VL（重采样到 28 的倍数）
图像 token ≈ ceil(H / 32) × ceil(W / 32)    # Qwen3-VL
```

| 输入图（仓库真实尺寸） | Qwen2.5-VL tokens | Qwen3-VL tokens |
|---|---|---|
| 640×480（若降采样） | 23×17 = **391** | 20×15 = **300** |
| 1280×720（720p） | 46×26 = 1196 | 40×23 = **920** |
| **1280×960（前视单眼）** | 46×34 = **1564** | 40×30 = **1200** |
| **1920×1080（下视单眼）** | 69×39 ≈ **2691** | 60×34 = **2040** |

用户假设「1 张图约 1000+ token」**成立**（前视单眼 ≥1200），下视单眼还要更高；
**但降到 640×480 只需 300~391 token**——YOLO 已提供目标框/类，VLM 只需场景语义时这是最优折中。

### 5.2 实测参考点（AGX Orin 32GB，第三方公开 benchmark）

`[实测-第三方]` Openzeka VLM benchmark：AGX Orin 32GB、llama.cpp、16 张固定图轮换、prompt
`"Describe the scene."`、`max_tokens=128`、OpenAI 兼容 API，**response = TTFT（首 token 时间）**：

| 配置 | 720p 单图 TTFT | decode TPS | 2 图/请求 TTFT | 备注 |
|---|---|---|---|---|
| **Qwen3-VL-4B-Instruct Q8_0** | **1.83 s** | **23.2 tok/s** | 2.70 s（2 路相机并发） | 3 s 内可带 2 路相机 |
| **Qwen3-VL-8B-Instruct Q4_K_M** | **4.00 s** | **18.6 tok/s** | 6.01 s | 1 路都>3 s；2K 单图 31.7 s |

推得 prefill 速率（720p≈920 token + ~40 文本）：
- 4B Q8_0：960 / 1.83 ≈ **525 tok/s**
- 8B Q4_K_M：960 / 4.00 ≈ **240 tok/s**

另一个 `[实测-第三方]`：NVIDIA 论坛用户 AGX **Orin 64GB**、vLLM、**Qwen2.5-7B-Instruct-AWQ**（INT4）、200 token 输出：
**33.5 tok/s 单流、16 并发 496 tok/s**。说明 7B 级 4bit 在 Orin 上 decode 上限比 llama.cpp 参考点高，
但那是 64GB 模块 + vLLM（AWQ Marlin kernel），32GB + llama.cpp 会低一些。

### 5.3 TTFT 外推到仓库分辨率（`[估算]`）

按 prefill 与图像 token 近似线性、文本 prompt 取 ~100 token：

| 配置 | 1280×960（1200 img tokens） | 1920×1080（2040） | 640×480（300） |
|---|---|---|---|
| Qwen3-VL-4B Q8_0 | (1200+100)/525 ≈ **2.5 s** | ≈4.1 s | ≈0.8 s |
| Qwen3-VL-4B Q4_K_M | ≈**1.5~2.2 s**（Q4 通常比 Q8 快 20~40%，`[估算]`） | ≈3~4 s | ≈0.5~0.7 s |
| Qwen3-VL-8B Q4_K_M | (1200+100)/240 ≈ **5.4 s** | ≈8.9 s | ≈1.7 s |
| Qwen2.5-VL-3B Q4（`[估算]`，视觉塔同量级） | ≈**2.0~3.0 s** | ≈3.5~5 s | ≈0.7~1.0 s |
| Qwen2.5-VL-7B Q4（`[估算]`） | ≈3.5~5.5 s | ≈6~9 s | ≈1.3~2 s |

> 注意：视觉塔成本也随像素增长（ViT 是 O(pixels)），线性外推会略低估大图 TTFT；
> 上表用于选型量级，**最终必须在本车 AGX + 真实图像上测**（§12）。

### 5.4 decode 速度模型（复算公式）

单序列 decode 是**内存带宽受限**：

```
理论 tps ≈ 有效带宽 / 每 token 读取字节
每 token 读取字节 ≈ 权重字节 + KV 字节/上下文
实际 tps ≈ 理论 tps × 效率（Jetson iGPU + llama.cpp 约 0.3~0.55）
AGX Orin 32GB 峰值带宽 = 204.8 GB/s（LPDDR5 256-bit）
```

| 配置 | 权重字节 | 实际 tps（公式核对） | 实测/参考 |
|---|---|---|---|
| Qwen3-VL-4B Q8_0 | ≈4.4 GB | 205/4.4×0.5 ≈ 23 | **23.2** ✅ |
| Qwen3-VL-8B Q4_K_M | ≈5.0 GB | 205/5.0×0.45 ≈ 18 | **18.6** ✅ |
| Qwen3-VL-4B Q4_K_M | ≈2.7 GB | 205/2.7×0.4 ≈ 30（短上下文） | `[估算]` 20~35 |
| Qwen2.5-VL-3B Q4 | ≈2.0 GB | ≈35~45（短上下文） | `[估算]` 25~40 |
| Qwen2.5-VL-7B Q4 | ≈4.3 GB | ≈20~24 | `[估算]` 15~25（llama.cpp） |
| 任何模型 @8K 上下文 | +KV 读取：Qwen3-VL +1.18 GB/步；Qwen2.5-VL-3B +0.29 GB | tps 下降 10~40% | §4.2 |

**含义**：Qwen3-VL 的大 KV 在 8K 上下文下会让 decode 明显变慢；建议 ctx ≤4096~6144、
输出 ≤128 token、历史用文本摘要而不是无脑保留图片。

### 5.5 单次决策端到端预算（`[估算]`）

假设：每步只送 1 张图（缩到 640~960 长边，300~1200 img tokens）；system+tool schema 800~1200 token；
输出 60~100 token（一个 tool call + 少量理由）；本地 llama.cpp。

| 后端/模型 | 图像处理+HTTP | prefill | decode | **单次总计** | 适合 |
|---|---|---|---|---|---|
| 本地 Qwen3-VL-4B Q4（640~960 图） | 0.1~0.3 s | 0.5~2.2 s | 2~4 s | **≈3~6 s** | ✅ 真机主用 |
| 本地 Qwen2.5-VL-3B Q4（640~960 图） | 0.1~0.3 s | 0.7~3.0 s | 2~3.5 s | **≈3~6 s** | 备选（工具调用较弱） |
| 本地 Qwen3-VL-8B Q4（960 图） | 0.2~0.5 s | 3~5.4 s | 3.5~5.5 s | **≈7~11 s** | 离线/慢速勘测 |
| 云端 DeepSeek flash | 0（图 ≤1024 token） | 服务端 | 服务端 | **≈2~5 s（含网络，未核实）** | 仿真/联调 |
| 云端 Qwen3-VL 商业 API | 0 | 服务端 | 服务端 | ≈2~6 s（未核实） | 仿真/联调 |

### 5.6 对 AUV 控制链的含义

- 本车运动能力（竞赛级 AUV，约 0.3~1 m/s 量级；具体未在仓库量化）：3~6 s 决策间隔 ≈ 移动 1~6 m。
  **VLM 不能进实时控制环**；它只做「高级决策/技能选择」，底层保持 YOLO + BasicMotion 的秒级闭环。
- 因此 Agent 设计必须是：**事件驱动 + 异步 + 可取消**；每次决策输出一个**可被 basic_motion 抢占/超时收尾**的
  skill 调用（basic_motion 已有抢占、打断收尾、超时语义——见 task-2 调研）。
- 决策频率建议 ≤0.2~0.5 Hz（2~5 s 一次），图像按需采一帧，禁止「流式每帧过 VLM」。
- 评测指标不要只看 tps，要钉住 **「决策 P95 延迟」和「决策期间船走了多远」**。

---

## 6. 本地推理框架选型（面向 Jetson）

### 6.1 对比总表

| 框架 | Jetson 可用性 | 视觉输入 | 工具调用/JSON | OpenAI 兼容 | 安装/维护 | 结论 |
|---|---|---|---|---|---|---|
| **llama.cpp + CUDA**（`llama-server`） | ✅ 源码编译 aarch64+CUDA（sm_87）；社区广泛使用 | ✅ `mmproj` + OpenAI chat 的 image content 数组 | ✅ `--jinja` OpenAI 风格 function calling；GBNF/JSON schema | ✅ `/v1/chat/completions` | 轻量、单二进制、无 Python 依赖；需自己编 + 备 GGUF | **真机首选** |
| **Ollama** | ✅ ARM64 安装包；Jetson 上 CUDA 可用（第三方资料/PR；官方 GPU 表未列 Jetson，`[未核实]` 官方支持级别） | ✅ `images` 数组 | ✅ tools API；OpenAI 兼容为**子集** | ✅ 部分 | 一条命令、模型管理省心；常驻 daemon、模型生命周期/上下文默认值需调；有静默 CPU 回退坑 | 开发/验证可用，**不建议作为比赛主服务** |
| **vLLM（Jetson 容器）** | ⚠️ 无 pip/aarch64 wheel；用 NVIDIA 容器 `ghcr.io/nvidia-ai-iot/vllm:latest-jetson-orin`；容器 15 GB+；Orin 上量化 kernel 支持差 | ✅ HF checkpoint（Qwen-VL 系列） | ✅ `--enable-auto-tool-choice` + tool-call-parser（Qwen 系） | ✅ 完整 OpenAI server | 重；JetPack 版本强绑定；单用户收益小 | 多并发/批处理时才值得 |
| **TensorRT-LLM** | ❌ **官方不支持 Jetson**（GitHub issue #1160）；被 TensorRT Edge-LLM 取代 | —（Edge-LLM 有 Qwen2.5-VL/Qwen3-VL ViT runner） | Edge-LLM 有 OpenAI server（实验性） | ✅（Edge-LLM） | 模型转换成本高、社区模型滞后 | 追极限吞吐/低抖动的后备 |
| **TensorRT Edge-LLM** | ✅ Official：Jetson Orin + JetPack 7.2 + CUDA 13.2 + SM87；FP16/INT8/INT4 | ✅（官方支持矩阵+API 有 Qwen25vl/Qwen3vl ViT Runner） | 实验性 OpenAI HTTP server | ✅ 实验性 | 新、需 ONNX→TensorRT、模型面窄 | 二期优化候选 |
| **MLC** | ✅ Jetson AI Lab 有 MLC 容器与 LLM/VLM 基准（历史数据） | ⚠️ 支持视模型而定（未逐项核实） | `[未核实]` | 部分 | 中等 | 不推荐为 agent 主栈 |
| **HF TGI** | ❌ 无 Jetson 官方路径（以 x86/数据中心 GPU 为主；`[未核实]` 2026 是否有 aarch64） | — | — | — | — | 排除 |

### 6.2 关键事实与细节

**llama.cpp（推荐）** `[外部]`
- `llama-server` 提供 **OpenAI 兼容 `/v1/chat/completions`**；多模态请求的 `content` 可为 text+image 数组；
  支持 GBNF/JSON schema、`--jinja` 开启 OpenAI 风格 function calling；内置模式里明确列出
  「Qwen 2.5 / Qwen 2.5 Coder 原生 tool calling」，未识别模板会退化为 generic function calling。
- 模型侧：Qwen2.5-VL 有 ggml-org 官方 GGUF（含 mmproj）；Qwen3-VL 有官方 GGUF/Ollama 支持，
  llama.cpp `mtmd` 用独立 mmproj 加载视觉塔（第三方资料 + llama.cpp 文档；**Jetson 上图文+工具调用的实测要在本车做**）。
- 编译：`cmake -DGGML_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES=87`（Orin SM87）；JetPack 7.2/CUDA 13.2 需对应 CUDA 工具链。
- 风险：CUDA 版本与 JetPack 强绑定；升级 JetPack 需重编。

**Ollama** `[外部]`
- 官方文档：vision（`images` base64）、tool calling、OpenAI 兼容子集（`/v1/chat/completions`）；
  `qwen3-vl` 库含 2b/4b/8b/30b/32b/235b，标注 **vision + tools + thinking**，256K 上下文，需要 Ollama ≥0.12.7。
- Jetson 上：ARM64 安装包存在；第三方资料称「一条命令安装、CUDA 可用」；Ollama PR 提到
  「JetPack 7 (L4T r38+) 用 SBSA CUDA build」——说明 arm64 CUDA 路径在推进，但**官方 GPU 支持表未列 Jetson**
  （`[未核实]` 到具体版本级别的官方承诺；相关 PR 见 <https://github.com/ollama/ollama/pull/16996>）。
- 已知坑：统一内存上加载顺序不当会**静默回退 CPU**（吞吐掉 ~100×，无报错）；默认上下文常偏小，
  需显式 `num_ctx`；`keep_alive` 控制模型驻留；常驻 daemon 占内存/端口。

**vLLM（Jetson 容器）** `[外部]`
- 官方/教程路径：`ghcr.io/nvidia-ai-iot/vllm:latest-jetson-orin`，OpenAI server，工具调用
  `--enable-auto-tool-choice --tool-call-parser qwen3_coder`；AGX Orin 32GB/64GB 可跑 8B~30B（教程口径）。
- 限制：`pip install vllm` 在 aarch64 不可行（x86-only wheel）；`--gpu-memory-utilization` 在统一内存上要更保守；
  Orin 上 FP8/GPTQ kernel 支持差、量化未必加速（vLLM 论坛 2026-04）；容器 15 GB+ 且与 JetPack 版本强绑定。
- 适合：多并发/批处理、长时服务；**单用户 agent 收益小**。

**TensorRT-LLM / TensorRT Edge-LLM** `[外部]`
- TensorRT-LLM 的 GitHub feature request #1160 表明官方不支持 Orin；NVIDIA 的替代是
  **TensorRT Edge-LLM**（JetPack 7.1 引入）：官方支持矩阵把 **Orin 列为 Official（JP7.2/CUDA13.2/SM87）**，
  精度约束 FP16/INT8/INT4（**无 FP8/FP4**），API 有 Qwen2.5-VL/Qwen3-VL 的 ViT runner 与实验性 OpenAI server。
- 价值：追低抖动/高吞吐；代价：模型转换与工具链复杂度高、社区模型支持滞后。

### 6.3 支持矩阵（Agent 必需能力 × 运行时）

| 能力 | llama.cpp | Ollama | vLLM(Jetson 容器) | Edge-LLM | 云端 API |
|---|---|---|---|---|---|
| OpenAI Chat Completions | ✅ | ✅（子集） | ✅ | ✅（实验） | ✅ |
| 图像输入（Qwen-VL 系） | ✅ mmproj | ✅ | ✅ HF | ✅（Qwen25vl/Qwen3vl） | ✅（多数） |
| tools/function calling | ✅ `--jinja` | ✅ | ✅（parser） | ⚠️ 实验 | ✅ |
| JSON schema 输出 | ✅ GBNF/grammar | ✅ structured outputs | ✅ guided decoding | `[未核实]` | ✅（DeepSeek JSON output） |
| 单用户延迟 | 好 | 中 | 一般（重） | 最好（需转换） | 网络决定 |
| 安装维护 | 中（编译） | **易** | 难（容器） | 难 | 易 |

### 6.4 推荐

1. **真机主栈：llama.cpp `llama-server`（CUDA, sm_87）+ Qwen3.5-9B GGUF Q4_K_M + mmproj-F16**
   （2026-10-20 晚最终选型，见 §0；原 Qwen3-VL-4B 方案降为备选）。
   理由：单二进制、无 Python 依赖、OpenAI 兼容、支持工具调用/JSON、内存占用可控、Jetson 社区资料最多。
2. **仿真/联调：同一 Qwen3.5-9B checkpoint 的在线 OpenAI 兼容托管**（OpenRouter 已验证可托管图片；
   百炼/SiliconFlow/自建等价），**能力不得超过本地模型**（§0.1）。
3. **备选/过渡：Ollama**（快速验证模型能力，尤其没有 GPU 编译环境时），但比赛主服务不依赖它；
   注意 Ollama 不支持独立 mmproj，Qwen3.5 视觉链路必须用 llama.cpp。
4. **二期：TensorRT Edge-LLM**（若 JetPack 7.2 + 转换工具链就绪，且需要更低/更稳延迟）。

---

## 7. 模型候选（2026-10 现况）

### 7.1 是否存在 + 尺寸/许可

`[外部]` Qwen 官方发布与模型卡：

| 模型 | 存在 | 发布 | 尺寸 | 许可 | 状态/用途 |
|---|---|---|---|---|---|
| **Qwen3.5-9B-Instruct** | ✅ | 2026-03（HF `Qwen/Qwen3.5-9B`） | 9B dense，**原生多模态** | Apache-2.0 | **2026-10-20 最终选型（§0）**；262K ctx；GGUF 5.68 GB + mmproj 0.918 GB |
| **Qwen3.5-4B-Instruct** | ✅ | 2026-03 | 4B dense，原生多模态 | Apache-2.0 | 延迟回退（Q4 2.74 GB + mmproj 0.67 GB）；回退时在线也须换 4B |
| **Qwen2.5-VL-3B-Instruct** | ✅ | 2025-01-26 | 3B | Apache-2.0（以模型卡为准） | 边缘档，Qwen 官方称「3B 超过上一代 7B」 |
| **Qwen2.5-VL-7B-Instruct** | ✅ | 2025-01-26 | 7B | Apache-2.0 | 成熟、GGUF/量化齐全、KV 小 |
| **Qwen3-VL-2B/4B/8B** | ✅ | 2025-09~10（4B/8B 10-15，2B/32B 10-21） | 2B/4B/8B | Apache-2.0 | **含 Instruct 与 Thinking 两版**；视觉 agent/OCR/grounding 明显更强 |
| Qwen3-VL-30B-A3B / 32B / 235B-A22B | ✅ | 2025-09~10 | MoE/大 | Apache-2.0 | AGX 32GB 不建议 |
| **Qwen2.5-7B-Instruct** | ✅ | 2024-09 | 7B | Apache-2.0（以模型卡为准） | **纯文本**；若 Agent 只看 YOLO JSON，可用它替代 VLM |
| 更小视觉模型（0.5B~1.5B 类） | 存在（如 Qwen3-VL-2B 是最小的同族） | — | — | — | 只够做「画面粗分类/有无目标」；Agent 决策不可靠 |

`[外部]` Qwen3-VL 官方能力点（模型卡/Ollama 库页）：
256K 原生上下文（可扩到 1M）、32 语言 OCR、2D/3D grounding、视觉 agent「能操作 GUI/调用工具」、
Instruct 与 Thinking 两版；Ollama 页明确标注 `vision tools thinking`。
Qwen2.5-VL：视觉 agent、结构化 JSON、bbox/point grounding、文档解析；**工具调用能力弱于 Qwen3-VL**
（HF 有「为 Qwen2.5-VL 更新 chat template 以支持多模态 function calling」的提交；社区亦有
「Qwen2.5-VL 7B/72B 在 vLLM 下 tool call 有问题」的 issue —— 结论：**可用但需实测**）。

### 7.2 能力/短板速查（针对 AUV 任务）

| 能力 | Qwen2.5-VL-3B | Qwen2.5-VL-7B | Qwen3-VL-4B | Qwen3-VL-8B |
|---|---|---|---|---|
| 中文指令 | 好 | 好 | 好 | 好 |
| 结构化 JSON 输出 | 好 | 好 | 更好（模板/约束友好） | 更好 |
| OCR/箭头/标记识别 | 中 | 好 | 好~更好 | 更好 |
| 多图/多帧对比 | 有限 | 中 | 好 | 好 |
| 工具调用/多步 agent | **弱**（需实测） | 中 | **强**（官方定位 agentic） | 强 |
| 已知短板 | 工具调用/复杂推理 | 延迟高于 3B；工具调用一般 | KV 大（长上下文 decode 慢） | 延迟高（TTFT 4~5.4 s@1MP） |
| 内存（Q4） | 4.6 GB | 7.7 GB | 6.1 GB | 9.1 GB |

**任务映射建议**：
- 竞赛任务里「看箭头/三角/门/线、判断阶段」大多是**固定类别视觉**——YOLO 已解决，VLM 只做兜底与语义判断；
- VLM 真正的增量价值：**未见过/未训练的目标与场景理解、中文 OCR、异常/失败原因判断、skill 选择**；
- 这类任务 4B 明显优于 3B，且 4B 的延迟仍可接受（§5.5）。

### 7.3 量化格式在 Jetson 上的可用性

| 格式 | Jetson Orin 32GB | 说明 |
|---|---|---|
| **GGUF Q4_K_M** | ✅ **首选** | llama.cpp/Ollama 直接跑；Qwen2.5-VL/Qwen3-VL 官方/ggml-org 都有发布；CPU/GPU 混合也可 |
| GGUF Q8_0 | ✅ 可用 | 质量更好、显存×2；4B Q8 实测 23.2 tok/s（§5.2），仍可接受 |
| Q5_K_M / Q6_K | ✅ | 内存/质量折中 |
| AWQ / GPTQ（INT4） | ⚠️ 需 vLLM/AutoAWQ | Orin 上 vLLM 量化 kernel 支持差、未必加速（论坛实测）；容器路径复杂 |
| FP8 | ⚠️ 硬件无原生 FP8 | Orin 是 Ampere（FP16/INT8 上限），vLLM 的 FP8 在 Orin 上意义有限 |
| NVFP4 | ❌ | 仅 Thor/Blackwell |
| TensorRT engine（FP16/INT8/INT4） | ✅（Edge-LLM 官方） | 需转换；FP16/INT8/INT4 only |

**推荐**：先用 **GGUF Q4_K_M** 跑通；质量不够时对 4B 升 **Q8_0**（内存够、实测 tps 可接受）；
不建议在 Orin 上走 AWQ/GPTQ/FP8 路径（收益小、坑多）。

---

## 8. 仿真调试接云端 API 的工程约束

### 8.1 提供方事实（2026-10）

| 提供方 | OpenAI 兼容 | 视觉 | tools/function calling | JSON | 价格（官方页） | 备注 |
|---|---|---|---|---|---|---|
| **DeepSeek** | ✅ `https://api.deepseek.com`（也支持 Anthropic 格式） | ✅ 仅 `deepseek-flash`（`deepseek-v4-pro` 不支持视觉） | ✅ Tool Calls；✅ JSON Output；✅ Responses API | ✅ | **input cache-miss $0.15（off-peak）/$0.30（peak）、output $0.6/$1.2 每 1M tokens**；cache-hit $0.003/$0.006 | 1M 上下文；图片自动缩到约 1300×1300、**每图 ≤1024 token**；无外网时不可用 |
| **阿里云百炼 / DashScope** | ✅ `…/compatible-mode/v1` | ✅（Qwen-VL 系列在支持列表） | ✅ `tools`（**文档写明当前仅 qwen-plus/qwen-max 支持 tools**，VLM 工具调用需按具体模型核实） | 部分 | 见官方定价页（qwen3.8-max 等）；VL 档需按模型核对 | 国内可用、微信/支付宝充值方便；国际区/国内区 endpoint 不同 |
| **OpenAI** | ✅ 原生 | ✅（GPT-5 系） | ✅ | ✅ | 以官网 pricing 为准（本沙箱未抓取到 2026 价格页，`[未核实]`） | 用于对照/兜底；现场无外网不可用 |
| 其它（Kimi/GLM/MiniMax…） | 多数 OpenAI 兼容 | 部分 | 部分 | 部分 | — | 百炼文档称其 OpenAI 兼容接口也支持这些模型 |

### 8.2 成本量级（以 DeepSeek 为例，可复算）

一次决策：1 图（1024 token）+ 文本 prompt/工具 schema 800 token + 输出 100 token：

```
input  = 1824 tokens × $0.15/1M ≈ $0.00027（off-peak；peak ×2）
output = 100 tokens × $0.6/1M  ≈ $0.00006
单次 ≈ $0.0003；1000 次 ≈ $0.3；10000 次 ≈ $3（off-peak 口径）
```

**量级结论**：仿真/开发阶段云端成本可忽略（$10 以内足够大量迭代）；真正成本是**现场无外网 + 延迟 + 隐私**。

### 8.3 现场无外网降级方案

1. **双后端常驻**：本地 llama-server 始终启动并健康检查；云端只是可选加速。
2. **切换开关**：环境变量/配置文件 `backend: cloud|local|auto`；`auto` 时先探测云端（1~2 s 超时），失败回落本地。
3. **超时与重试**：云端单次 ≤5 s、重试 1 次；本地单次 ≤15 s（TTFT+decode）、超时则放弃本次决策并执行安全动作
   （保持/回退到感知技能）。
4. **能力降级**：云端用大模型做「离线重放/复盘」和仿真评测；现场用 4B 做在线决策。
5. **不依赖云端的硬保证**：比赛前至少跑一遍「断网 + 本地后端」全流程；记录 `backend=local` 的证据。

---

## 9. 部署风险清单

| # | 风险 | 机制 | 证据 | 缓解 | 验收 |
|---|---|---|---|---|---|
| R1 | **系统版本不匹配（最高优先）** | 实机疑似 Foxy/Python 3.8-3.9，仓库主分支 Jazzy/Python 3.12 | `[仓库]` git 6c0a0ab、robotcup「适配foxy」/「Foxy edge image」；roadmap B7 | 现场确认 → 刷 JetPack 7.2+（24.04）或为 AGX 准备 Jazzy 容器；不要「补装」 | `cat /etc/nv_tegra_release; cat /etc/os-release; python3 -V; echo $ROS_DISTRO` |
| R2 | 没装 LLM 运行时/依赖 | 仓库无任何 LLM 依赖；`ultralytics` 也未被 `package.xml` 声明 | `[仓库]` §2.2 | 新包 `uv_agent` 显式声明依赖；运行时用独立 venv/二进制；**不改系统 Python** | `rosdep check`、`pip show openai` |
| R3 | 32GB 统一内存 OOM | VLM + torch/YOLO + OS + 页缓存共享；vLLM 默认占满 | `[外部]` vLLM Jetson 教程/论坛；`[仓库]` §4.5 | Q4 量化、ctx≤8K、`--gpu-memory-utilization 0.6~0.8`（vLLM）、加载顺序最大模型优先 | `free -g`、`tegrastats` 采样 |
| R4 | **静默 CPU 回退** | 统一内存下第二个模型加载失败时无报错，吞吐掉 ~100× | `[外部]` edgeaistack vLLM 陷阱、Ollama 文档 | 启动后验证 GPU：`cat /sys/devices/platform/gpu.0/load`；日志出现 CUDA 路径；固定加载顺序 | 首 token 实测 tps ≥ 预期一半 |
| R5 | 功耗/热降频 | AGX 32GB 15~40W；YOLO+VLM 长跑 + MAXN 触发热限 | `[外部]` NVIDIA 电源指南 | `nvpmodel` 选 30W/40W；`tegrastats` 看 `@`/温度；事件驱动 VLM；风扇 PWM | 连续 10 分钟决策压测温度/频率不降 |
| R6 | 启动时间/冷加载 | GGUF 3~6 GB 从 NVMe 读 + CUDA context 初始化 | `[估算]` | systemd 预启动 + `/health` 就绪探针；`keep_alive`；不接受「首帧才加载」 | `time curl /health`；首决策前预跑一次 |
| R7 | CPU 被 JPEG/图像处理吃满 | vision 每帧对 3840×1080 做 q80 JPEG（§2.3）；Agent 再 base64/resize | `[仓库]` `_update_stream_frame` | 复用 MJPEG 帧；只缩不重编；`stream_annotated=false`；限 1 张/决策 | `top`/`pidstat` 看 vision CPU |
| R8 | 磁盘/数据 | 数据集 5 fps q95 JPEG，约数 GB/小时；模型 3~6 GB/个；本机 dev 环境 `/` 只剩 ~22 GB（非 AGX），AGX 未核实 | `[仓库]` `.gitignore`、`vision._save_frame`；`df -h` | 独立 NVMe/分区；定期清理；`dataset_dir` 指到大盘；模型目录单一 | `df -h`、du |
| R9 | CUDA/torch/llama.cpp 版本冲突 | JetPack 决定 CUDA；torch wheel 不匹配会 CPU-only；vLLM 会重装 torch | `[外部]` NVIDIA 论坛 JP7.2 帖 | 固定 JetPack 版本；torch 用 NVIDIA wheel；llama.cpp 按 JetPack CUDA 编译；不要在系统 Python 里混装 | `python3 -c "import torch;print(torch.version.cuda,torch.cuda.is_available())"` |
| R10 | 云端不可用/断网 | 赛场无外网 | 常识 + `[仓库]` 无网络假设 | 本地后端为默认；云端 `auto` 仅探测；超时降级；离线回放 | 拔网线全流程演练 |
| R11 | API 费用失控 | 循环重试 + 长输出 + 多图 | — | `max_tokens` 硬限、请求预算/熔断、用量日志、便宜模型（flash） | 每日用量报表 |
| R12 | 视觉质量/评测集缺失 | 无真实图像→无法判断 3B/4B/7B 谁够用；YOLO 权重是仿真训练 | `[仓库]` §2.4；devlog 2026-07-05 | 开 `save_dataset` 采集真实帧；建 50~200 条「图+正确决策」评测集；云端/本地同题对比 | 离线准确率 + P95 延迟 |
| R13 | 工具调用不可靠 | 小模型 JSON/函数名幻觉；Qwen2.5-VL 工具调用弱 | `[外部]` §7.1 | JSON schema 强约束 + 解析失败重试一次 + 白名单工具 + 参数校验（BasicMotion 语义坑多） | 评测集 tool-call 合法率 ≥99% |
| R14 | Agent 崩溃时船仍在动 | basic_motion action 继续执行；无人收尾 | `[仓库]` sim_real_boundary / basic_motion 抢占语义（见 task-2） | 独立看门狗进程；agent 心跳丢失 → `/task/stop` 或发 STAY/零推力；决策前后检查 | 杀 agent 进程，船 ≤1 s 停/保持 |

---

## 10. 双后端抽象层建议

### 10.1 核心原则

**同一套 tool-calling / JSON schema，只换 `base_url + api_key + model`。**
不要自己发明协议：云端（DeepSeek/DashScope/OpenAI）与本地（llama-server / Ollama / vLLM）都支持
**OpenAI Chat Completions**；抽象层就是「OpenAI 客户端 + 能力探测 + 降级策略 + 日志」。

### 10.2 配置（建议 `uv_agent/config/agent_backend.yaml`）

```yaml
backend: auto            # cloud | local | auto（默认 auto：cloud 探测失败即 local）
cloud:
  base_url: https://api.deepseek.com
  model: deepseek-flash
  api_key_env: DEEPSEEK_API_KEY
  timeout_s: 8
  max_retries: 1
  supports_tools: true
  supports_json_schema: true
local:
  base_url: http://127.0.0.1:8080/v1    # llama-server
  model: qwen3-vl-4b-instruct
  timeout_s: 20
  max_retries: 0
  supports_tools: true                  # llama-server 需 --jinja；启动自检
  supports_json_schema: true
image:
  max_side_px: 960        # 640~960：prefill 砍 3~4 倍
  jpeg_quality: 85
  source: go2rtc          # go2rtc | mjpeg | snapshot_topic
output:
  max_tokens: 128
  temperature: 0.1
  require_tool_call: true # 每步必须返回一个工具调用（或显式 finish）
```

### 10.3 统一接口（伪代码）

```python
class LLMBackend(Protocol):
    def chat(self, messages, tools, response_format=None) -> ChatResult: ...
    def health(self) -> bool: ...

class ChatResult:
    text: str
    tool_calls: list[ToolCall]     # name + arguments(dict)
    usage: dict                    # prompt/completion tokens
    latency_ms: float
    backend: str                   # "cloud" | "local"

def decide(obs: Observation, tools: list[dict]) -> ToolCall | None:
    msgs = [{"role": "system", "content": SYSTEM_PROMPT},
            {"role": "user", "content": [
                {"type": "text", "text": render_obs(obs)},          # 位姿/状态/YOLO 结果 JSON
                {"type": "image_url", "image_url": {"url": data_url(obs.image)}},
            ]}]
    for backend in order():                       # auto: cloud → local
        try:
            r = backend.chat(msgs, tools, json_schema)
            call = normalize_tool_call(r)         # 兼容 arguments 是 str 或 dict
            if validate(call, tools): return call
        except (TimeoutError, BackendError) as e:
            log_fallback(backend, e)
    return None                                   # 都不行 → 安全策略
```

### 10.4 工程要点（坑）

- **tool schema 两侧一致**：Llama.cpp/Ollama/vLLM 对 `arguments` 是 string 还是 object 不完全一致 → 统一归一化；
- **JSON schema**：云端用 `response_format={"type":"json_schema",...}`；llama.cpp 用 grammar/GBNF 或
  `response_format`（按版本能力探测）；探测失败时退化为「提示词 + 严格解析 + 重试一次」；
- **图像传输**：统一 `data:image/jpeg;base64,...`；图先缩到 `max_side_px`；不要在 prompt 里塞两张大图；
- **历史管理**：不保留历史图片，只保留文本摘要 + 最近 1 张图（Qwen3-VL 的 KV 大，见 §4.2）；
- **超时/取消**：每个 backend 独立超时；Agent 主循环可被 `/task/stop` 或看门狗取消；
- **日志可复盘**：每步记录 `{ts, backend, model, prompt_tokens, image_tokens, latency_ms, tool_call, result, fallback_reason}`，
  落盘 JSONL + `rosbag` 可选（便于赛后复盘「为什么这么决策」）；
- **schema 与技能层对齐**：工具名/参数必须直接映射到 task-2 调研的技能 API（BasicMotion 的 11 种 cmd_type
  有坐标系/绝对目标/抢占等语义坑），**不要**把原始 action 字段直接暴露给 LLM。

### 10.5 最小代码结构（建议，新增 `uv_agent` 包时）

```
workspace_auv/src/uv_agent/
  uv_agent/
    backend.py        # LLMBackend 抽象 + OpenAI 客户端（cloud/local 同一实现，只换 base_url）
    prompts.py        # system prompt + observation 渲染 + tool schema（与技能层对齐）
    policy.py         # 决策循环、超时、降级、白名单、参数校验
    node.py           # ROS 2 节点：订阅状态/感知、提供 /agent/* 服务、发布决策日志
    watchdog.py       # 心跳丢失 → /task/stop 或 STAY
  config/agent_backend.yaml
  launch/agent_launch.py
```

接入 `real_bringup.py`：加 `enable_agent_llm` 参数 + include `uv_agent/agent_launch.py`（遵循「预设只编排」规则）；
与 `uv_task` 的关系建议：**Agent 产出 task/skill 调用，task_runner 仍是执行器**（避免两套调度器抢 basic_motion）。

---

## 11. 推荐方案与规格门槛

### 11.1 推荐配置（分阶段）

| 阶段 | 环境 | 后端/模型 | 目的 |
|---|---|---|---|
| **S0 离线/桌面** | 本机或带 GPU 的开发机 | **同款 Qwen3.5-9B 在线**（OpenRouter/百炼/自建）+ 同一套 schema | 开发 Agent 逻辑、工具调用、评测集；**在线能力 ≤ 实机** |
| **S1 真机冒烟** | AGX 刷 JetPack 7.2（24.04）| llama.cpp + **Qwen3.5-9B Q4_K_M + mmproj-F16**，ctx 4K，图 960 长边，**先 `-fa off`** | 证明本车能跑通「取图→决策→技能调用」闭环，测 TTFT/内存/温度 |
| **S2 正式** | 同上 | 9B 为主；实测 >10 s/决策时切 4B（同款在线也换 4B）；Jetson 视觉链路不过时用 Qwen3-VL-8B 兜底 | 比赛/演示；断网可跑 |
| **S3 优化** | 同上 | TensorRT Edge-LLM（若工具链成熟）或 vLLM 容器（若要多并发） | 降延迟/提吞吐 |

### 11.2 3B 够不够？什么时候必须 7B/8B？

> **2026-10-20 晚修订**：最终选 **Qwen3.5-9B**（理由见 §0.2）。本节 3B/4B/7B/8B 的对比保留作历史评估；
> 现在的分档是「9B 主用 → 4B 仅作延迟回退 → 3B/2B 不再考虑」，且**在线模型须随本地一起换档**。

- **3B 够用的场景**：中文场景描述、固定类别确认、简单 OCR、把 YOLO 结果翻译成 JSON、单步工具选择。
- **3B 不够、需要 4B 的场景**：多步决策、工具参数推理、遮挡/歧义场景、模糊指令、长 prompt 遵循
  （Qwen3-VL 的 agent/OCR 能力是代际提升；4B 只比 3B 多约 1.5 GB 内存）。
- **必须 7B/8B 的门槛**（用评测集说话）：
  1. 4B 在「图+正确工具调用」评测集上 **合法率 <95%** 或 **决策准确率 <90%**；
  2. 需要密集小字 OCR/图表/多目标细粒度定位；
  3. 需要更强的中文长指令与自我纠错。
  若满足，先用 **8B Q4**（内存 9.1 GB，装得下），并接受 **7~11 s/决策** 的代价；
  或用云端大模型做「离线复盘/难例兜底」，本地 4B 做在线。
- **不建议**：直接上 30B/32B（内存紧、延迟不可接受）；Thinking 版（输出 2~4× 长，延迟爆炸）只用于离线。

### 11.3 验收指标（建议写进计划书）

| 指标 | 目标 | 测法 |
|---|---|---|
| 单次决策 P95 延迟 | ≤5 s（9B 本地，S1 目标；4B 回退 ≤3 s） | 100 次重复，JSONL 日志 |
| tool-call 合法率 | ≥99% | 评测集脚本（schema 校验） |
| 决策准确率 | 任务相关，建议 ≥90% | 50~200 条真实图标注 |
| 内存峰值 | ≤16 GB（含 ROS/YOLO/OS；9B 模型本身 ≈8 GB） | `tegrastats` 采样 |
| 连续 10 min 不降频 | GPU 频率保持 | `nvpmodel -q` + `tegrastats` |
| 断网可用 | 100% | 拔网线跑全流程 |
| Agent 崩溃 → 船停/保持 | ≤1 s | kill -9 测试 |

---

## 12. 在 AGX 上必须实测的清单（现场命令）

```bash
# 0) 环境事实（先回答 R1）
cat /etc/nv_tegra_release; cat /etc/os-release | head -3
python3 -V; echo "ROS_DISTRO=$ROS_DISTRO"; which ros2
ls /opt/ros/                     # 有无 jazzy/humble/foxy
nvidia-smi 2>/dev/null || cat /sys/devices/platform/gpu.0/load
sudo nvpmodel -q; df -h /; free -g

# 1) llama.cpp（CUDA sm_87；优先用 b11755 的 aarch64 CUDA 预编译包，否则源码编译）
#    cmake -B build -DGGML_CUDA=ON -DCMAKE_CUDA_ARCHITECTURES=87 -DCMAKE_BUILD_TYPE=Release
#    cmake --build build -j$(nproc) --target llama-server

# 2) 起服务并做能力自检（视觉/JSON/工具调用）
huggingface-cli download unsloth/Qwen3.5-9B-GGUF \
  Qwen3.5-9B-Q4_K_M.gguf mmproj-F16.gguf --local-dir ~/models/qwen3.5-9b
./build/bin/llama-server -m ~/models/qwen3.5-9b/Qwen3.5-9B-Q4_K_M.gguf \
  --mmproj ~/models/qwen3.5-9b/mmproj-F16.gguf \
  -c 4096 -ngl 99 --host 127.0.0.1 --port 8080 --alias qwen3.5-9b \
  --jinja -fa off --chat-template-kwargs '{"enable_thinking": false}'
curl -s localhost:8080/health
curl -s localhost:8080/v1/models
#   → 用带 image_url 的最小请求验证：返回合法 JSON，且不是空串/思考截断
#   → 固定一张测试图，对比 -fa on/off 的输出（规避 issue #29629）

# 3) 实测 TTFT/TPS（用真实一帧，大小对齐仓库分辨率）
#   - 1280×960 单眼、640×480 缩小版各测 20 次，记录 TTFT/tok/s
#   - 同时 tegrastats 采样内存/温度/频率

# 4) 与 ROS 一起压测
ros2 launch uv_bringup real_bringup.py enable_ai:=true enable_motion:=true
#   观察 vision CPU / JPEG 编码开销；agent 决策期间 basic_motion 是否稳定

# 5) 断网与崩溃演练
#   拔网线 + backend=local 全流程；kill -9 agent → 船应 ≤1 s 停/保持
```

---

## 13. 未核实项（写进计划书时要保留的限定）

1. **AGX 实机型号/系统版本**：仓库无记载；本文对「现役 Foxy 边缘镜像」的判断来自 robotcup 分支注释与 Python 3.8/3.9 兼容提交，**未现场确认**。
2. **AGX 实际 JetPack 版本**：7.2 是 2026-06 后支持 Orin 的新版本；本车是否已刷、PyTorch(cu132) 是否齐全，未核实。
3. **Qwen3.5-9B GGUF 文件大小**：已核对 `unsloth/Qwen3.5-9B-GGUF` 文件列表（Q4_K_M 5.68 GB、mmproj-F16 0.918 GB）；但**未下载/校验哈希**，也**未在 llama.cpp 上实际加载**。
4. **Qwen2.5-VL-3B/7B 在 AGX 32GB 上的 TTFT/TPS**：无直接公开实测；本文为按 4B/8B 参考点外推。
5. **Qwen3.5-9B 在 Jetson 上的视觉链路可用性**：llama.cpp 文本架构支持已合入（PR #19468），社区 GGUF 仓库自称可跑 VLM；但**Jetson + mmproj + CUDA 三者组合未实测**，且已知 CUDA FA 视觉 embedding bug（issue #29629）。这是 S1 的第一验证项。
6. **Ollama 官方对 Jetson 的 CUDA 支持级别**：官方 GPU 表未列 Jetson；第三方资料与 Ollama PR 显示可行，具体版本以实测为准。
7. **vLLM/Edge-LLM 在 Orin 32GB 上跑 VLM 的实测数字**：只有 64GB/其它模型的论坛数据，32GB 未核实。
8. **云端 API 的现场延迟与 Qwen-VL 商业 API 的具体单价**：受网络/区域/模型档位影响，未逐项核对。
9. **本车运动速度/决策周期容忍度**：仓库无量化；本文按 0.3~1 m/s 假设估算「决策期间位移」。
10. **真实图像质量/数据集**：`datasets/` 未入库，无法评估 9B/4B 在真实水下画面的准确率差距。
11. **Qwen3.5-9B 的 Orin TTFT/decode**：本文用 204.8 GB/s 带宽估算（decode 12~20 tok/s、TTFT 2~4 s @960 图），**没有该模型的具体第三方实测**。
12. **OpenRouter `qwen/qwen3.5-9b` 的长期可用性/地域限制**：已核实模型存在且支持图片，但国内网络可达性、限流与价格稳定性未核实；换服务商必须仍是同 checkpoint。
13. **本地 Q4_K_M 与在线 fp4 的能力差**：两侧量化不同（Q4_K_M vs fp4），理论方向是「在线 ≤ 本地」，但未做同题对比评测。

---

## 14. 参考来源

**仓库（本地路径，均只读）**
- `workspace_auv/src/uv_bringup/launch/real_bringup.py`、`uv_hm/launch/hm_launch.py`、`uv_perception/launch/perception_launch.py`
- `workspace_auv/src/uv_perception/uv_perception/vision.py`、`position.py`、`uv_perception/GO2RTC.md`
- `docs/architecture/sim_real_boundary.md`、`docs/architecture/node_dependency.md`、`docs/roadmap.md`（B7/B9/B13/T7）
- `devlog/2026-07-05_status.md`、`devlog/2026-09-16_status.md`
- `README.md`、`scripts/deploy.sh`、`third_party/AUV_zit6_cmake/docs/protocols/与AGX.md`
- git：`6c0a0ab`（实机 Python3.8/3.9 兼容）、`ab583bd`（实机 480p）；分支 `robotcup`：
  `6571417`（适配foxy）、`scripts/record_go2rtc.sh`、`workspace_auv/src/uv_camera/uv_camera/common.py:319`、
  `workspace_sim/src/stonefish_ros2/CMakeLists.txt:55-56`、`workspace_auv/src/uv_bringup/launch/real.launch.py`

**NVIDIA / Jetson**
- JetPack 主页：<https://developer.nvidia.com/embedded/jetpack>
- JetPack 7.2.1 下载页（L4T 39.2.1 / Ubuntu 24.04 / CUDA 13.2.2 / TensorRT 10.16.2）：<https://developer.nvidia.com/embedded/jetpack/downloads>
- JetPack 归档（版本—平台—L4T 对照）：<https://developer.nvidia.com/embedded/jetpack-archive>
- JetPack 6.2.3（L4T 36.5.2 / Ubuntu 22.04 / CUDA 12.6 / TensorRT 10.3）：<https://developer.nvidia.com/embedded/jetpack-sdk-623>
- AGX Orin 32GB/64GB 规格（NVIDIA 数据表转引）：<https://doc.miivii.com/BRD602-ORIN-USER-MANUAL-CH/6.2-LTS/wiki/BRD602-ORIN-%E4%BA%A7%E5%93%81%E8%A7%84%E6%A0%BC%E4%B9%A6.html>
- Jetson Linux 电源/性能模式（AGX Orin 32GB：MAXN/15W/30W/40W）：<https://docs.nvidia.com/jetson/archives/r36.4.4/DeveloperGuide/SD/PlatformPowerAndPerformance/JetsonOrinNanoSeriesJetsonOrinNxSeriesAndJetsonAgxOrinSeries.html>
- TensorRT Edge-LLM 官方支持矩阵（Orin=Official, JP7.2, SM87）：<https://nvidia.github.io/TensorRT-Edge-LLM/0.10.1/user_guide/getting_started/support-matrix.html>
- TensorRT-LLM 不支持 Jetson 的 issue：<https://github.com/NVIDIA/TensorRT-LLM/issues/1160>
- AGX Orin 32GB 平台规格/内存带宽 205 GB/s：<https://edgeaistack.ai/platforms/jetson-agx-orin-32gb/>

**Qwen 模型**
- Qwen2.5-VL 官方博客（3B/7B/72B，2025-01-26）：<https://qwenlm.github.io/blog/qwen2.5-vl/>
- Qwen3-VL 模型卡（2B/4B/8B/32B/30B-A3B/235B-A22B，Instruct/Thinking）：<https://mintlify.wiki/QwenLM/Qwen3-VL/resources/model-cards>
- Qwen3-VL 4B config（36 层/8 KV heads/head_dim 128；patch 16/merge 2）：<https://huggingface.co/Qwen/Qwen3-VL-4B-Instruct>
- Qwen3-VL 8B config：<https://huggingface.co/Qwen/Qwen3-VL-8B-Instruct>
- Qwen2.5-VL 3B config：<https://huggingface.co/Qwen/Qwen2.5-VL-3B-Instruct>
- Qwen2.5-VL 7B config：<https://huggingface.co/Qwen/Qwen2.5-VL-7B-Instruct>
- Ollama `qwen3-vl`（2b/4b/8b/30b/32b/235b，vision+tools+thinking，需 0.12.7）：<https://ollama.com/library/qwen3-vl>
- Qwen3-VL-4B vs 8B 对比（VRAM/OCR/function calling）：<https://codersera.com/blog/qwen3-vl-4b-vs-qwen3-vl-8b-benchmarks-vram-guide/>

**Qwen3.5（2026-10-20 最终选型）**
- `Qwen/Qwen3.5-9B` 模型卡/config（原生多模态、262K ctx）：<https://huggingface.co/Qwen/Qwen3.5-9B>
- `Qwen/Qwen3.5-4B` 模型卡/config：<https://huggingface.co/Qwen/Qwen3.5-4B>
- `unsloth/Qwen3.5-9B-GGUF`（Q4_K_M 5.68 GB + mmproj-F16 0.918 GB）：<https://huggingface.co/unsloth/Qwen3.5-9B-GGUF>
- `unsloth/Qwen3.5-4B-GGUF`（Q4_K_M 2.74 GB + mmproj-F16 0.67 GB）：<https://huggingface.co/unsloth/Qwen3.5-4B-GGUF>
- OpenRouter `qwen/qwen3.5-9b`（text+image+video，262K，Darkbloom fp4 端点）：<https://openrouter.ai/qwen/qwen3.5-9b>
- llama.cpp Qwen3.5 文本架构 PR #19468（2026-02-10 合入）：<https://github.com/ggml-org/llama.cpp/pull/19468>
- llama.cpp 已知 bug #29629（CUDA FA 视觉 embedding 偏差，open）：<https://github.com/ggml-org/llama.cpp/issues/29629>
- llama.cpp b11755 aarch64 CUDA 预编译包（2026-10-20）：<https://github.com/ggml-org/llama.cpp/releases/tag/b11755>
- 社区可跑通的 Qwen3.5-9B VLM GGUF（含 mmproj、llama.cpp 命令）：<https://huggingface.co/jc-builds/Qwen3.5-9B-VLM-Q4_K_M-GGUF>

**内存/性能估算与实测**
- Qwen2.5-VL-3B 在 AGX Orin 32GB 内存分解（1.93 GB 权重 + 0.845 GB mmproj + KV 公式）：<https://edgeaistack.ai/model-fit/qwen2.5-vl-3b-instruct/jetson-agx-orin-32gb/>
- Qwen2.5-VL-7B 在 AGX Orin 内存分解（4.683 GB 权重 + 0.853 GB mmproj）：<https://edgeaistack.ai/model-fit/qwen2.5-vl-7b-instruct/jetson-agx-orin/>
- Openzeka VLM benchmark（AGX Orin 32GB，llama.cpp，TTFT/TPS；方法说明）：<https://whitepapers.openzeka.com/vlm-inference-benchmarks/>
  - Qwen3-VL-4B Q8_0：<https://whitepapers.openzeka.com/vlm-inference-benchmarks/qwen3-vl-4b-instruct/jetson-agx-orin-32gb/q8-0-llama-cpp/>
  - Qwen3-VL-8B Q4_K_M：<https://whitepapers.openzeka.com/vlm-inference-benchmarks/qwen3-vl-8b-instruct/jetson-agx-orin-32gb/q4-k-m-llama-cpp/>
- Jetson AI Lab 历史基准（MLC，AGX Orin / Orin Nano）：<https://www.jetson-ai-lab.com/archive/benchmarks.html>
- NVIDIA 论坛：AGX Orin + JP7.2 + PyTorch(cu132) + Qwen2.5-7B-AWQ 33.5 tok/s 单流/496 tok/s@16 并发：<https://forums.developer.nvidia.com/t/orin-agx-jp-7-2-pytorch-and-sm-87-support/378368/11>
- edgeaistack：vLLM on Jetson 统一内存陷阱（x86-only wheel/静默 CPU 回退/加载顺序）：<https://edgeaistack.ai/blog/vllm-on-jetson-orin-unified-memory-traps/>
- edgeaistack：Edge LLM Runtime Stack 2026（llama.cpp/Ollama/vLLM/TensorRT Edge-LLM 对比）：<https://edgeaistack.ai/blog/edge-llm-runtime-stack-2026/>
- edgeaistack：Which Jetson Runs Which VLM（2026，含吞吐参考）：<https://edgeaistack.ai/blog/vlm-on-jetson-which-model-fits-2026/>
- Seeed：vLLM on Jetson 教程（官方容器、OpenAI server、tool parser）：<https://sensecraft.seeed.cc/ai-lab/en/tutorials/j/offline-large-model-development/high-performance-inference-with-vllm>
- vLLM 论坛：Jetson Orin 量化 kernel 支持有限：<https://discuss.vllm.ai/t/jetson-orin-vllm-qwen3-0-6b-quantized-models-gpu-active-but-no-speedup-need-optimization-tips/2578/2>

**推理框架文档**
- llama.cpp function calling（`--jinja`、Qwen 2.5 原生 tool calling）：<https://mintlify.wiki/ggml-org/llama.cpp/advanced/function-calling>
- llama.cpp 多模态（mmproj、图像 content 数组、OpenAI API）：<https://mintlify.wiki/ggml-org/llama.cpp/inference/multimodal>
- llama.cpp server / OpenAI 兼容端点：<https://mintlify.wiki/ggml-org/llama.cpp/inference/server>
- llama.cpp Chat Completions（JSON/function calling）：<https://mintlify.wiki/ggml-org/llama.cpp/api/rest/chat-completions>
- Ollama tool calling：<https://docs.ollama.com/capabilities/tool-calling>
- Ollama vision：<https://docs.ollama.com/capabilities/vision>
- Ollama OpenAI 兼容（子集）：<https://docs.ollama.com/api/openai-compatibility>
- Ollama Linux/ARM64 安装：<https://docs.ollama.com/linux>

**云端 API**
- DeepSeek 模型与价格（deepseek-flash：vision/tools/JSON；input $0.15/$0.30、output $0.6/$1.2 per 1M）：<https://api-docs.deepseek.com/quick_start/pricing>
- DeepSeek Vision 指南（OpenAI 兼容、图片 ≤1024 token）：<https://api-docs.deepseek.com/guides/vision>
- 阿里云百炼 OpenAI 兼容接口（Qwen-VL 支持、tools 支持范围）：<https://www.alibabacloud.com/help/en/model-studio/compatibility-of-openai-with-dashscope>
- 阿里云百炼模型定价：<https://www.alibabacloud.com/help/en/model-studio/model-pricing>
