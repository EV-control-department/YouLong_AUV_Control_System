# 文档索引（`docs/`）

> 本目录是**项目文档的单一根**。本文件是索引 + 维护规则；新增文档必须在此登记
> （`scripts/check_docs_contract.py` 会检查 `docs/**/*.md` 是否都被提及）。

## 当前阶段

**只做软件在环（SIL）**。HIL 与实机（REAL）相关文档保留在册，但标注 ⏸ 且**不参与验收**
（决定日期 2026-09-16）。SIL 范围界定见 `architecture/sim_real_boundary.md` §4。

## 阅读顺序

| 你是 | 建议顺序 |
|---|---|
| 新人 / AI agent 接手 | 本文件 → `roadmap.md`（要做什么）→ `architecture/system_architecture.md`（长什么样）→ `interfaces/topic_contract.md`（怎么通信） |
| 改控制逻辑 | `frames/frame_convention.md`（坐标系与单位）→ `node_parameters.md`（参数）→ `workspace_auv/docs/basic_motion_action.md`（动作语义） |
| 改线激光/建图 | `workspace_auv/docs/laser_mapping.md`（误差预算与已决口径）→ `frames/extrinsics_reference.md`（`T_b_line_laser`）→ `node_parameters.md`（`uv_mapping`） |
| 实机下水调参 / 改 `tasks.json` | `tasks_json_and_pool_debug_guide.md`（文件结构速查 + 三层可活动区域标定 + 分段/单任务调试 + `tasks.json` 全参数中文手册） |
| 改仿真 | `workspace_sim/stonefish_notes.md`（引擎行为与坑）→ `frames/extrinsics_reference.md`（外参）→ `architecture/node_dependency.md`（启动顺序） |
| 动 launch / 入口 | `interfaces/launch_entries.md`（入口清单与编排规则）→ `node_parameters.md`（参数） |
| 查一个话题/类型 | `interfaces/topic_contract.md`（唯一权威） |

## 文档地图

### 接口与契约（唯一事实源）

| 文档 | 内容 | 状态 |
|---|---|---|
| `interfaces/topic_contract.md` | **话题 / 消息类型 / 发布者 / 订阅者 / 缺口登记** | ✅ 权威 |
| `interfaces/topic_rates.md` | **话题频率与 QoS**（实测 + 快照口径与陷阱） | ✅ 权威（T3b 建，sil-console 一份快照） |
| `interfaces/snapshots/code_inventory.json` | `--update` 生成的代码库存（评审用，非权威） | 🔄 生成物 |
| `interfaces/snapshots/<日期>_<模式>/` | `scripts/dump_interfaces.sh` 的实时快照（topics/services/actions/qos/rates/meta） | 🔄 生成物（入库作证据） |
| `node_parameters.md` | 各节点 ROS 参数与 launch 参数（含默认值、「已知缺口」清单） | ✅ 已逐条核对 |
| `frames/frame_convention.md` | 坐标系、单位、rpy 顺序、TF 现状、θ/α/ψ 术语 | ✅ 权威 |
| `frames/extrinsics_reference.md` | 外参数值（仿真表 / 实机表 / 推导 / T6 必改清单） | ✅ 权威 |
| `interfaces/service_action_contract.md` | **服务与动作的字段语义**（含引擎自带服务与死定义登记） | ✅ T3b 建立 |
| `interfaces/launch_entries.md` | **启动入口清单与新旧映射**（T4 起，含编排规则） | ✅ 权威 |
| `interfaces/indicator_light.md` | **状态指示灯设计规范**（值定义 / 状态机 / 灯语 / 优先级 / 实现约束） | ✅ 权威（2026-10-13 建，**待实施**） |

### 架构

| 文档 | 内容 |
|---|---|
| `architecture/system_architecture.md` | 分层、18 个可执行节点、SIL 数据流、Agent 支路、各一个入口 |
| `architecture/sim_real_boundary.md` | SIL/HIL/REAL 边界、话题所有权矩阵、当前范围界定 |
| `architecture/node_dependency.md` | 包依赖图、**依赖缺口登记**、启动顺序与就绪判据、失效影响面 |
| `hil_architecture.md` | ⏸ HIL 设计与 micro-ROS 链路（暂不参与验收） |
| `auv-architecture.html` / `.json` | archify 生成的架构图（生成物，不手改） |
| `architecture/dataflow_sil.html` / `.json` | **SIL 信息路线图**（交互式；`.json` 是可编辑的源，改完要重新 deliver） |
| `architecture/dataflow_hil.html` / `.json` | **HIL 信息路线图**（⏸ 未验证，仅供理解角色分工） |

### 计划与日志

| 文档 | 内容 |
|---|---|
| `roadmap.md` | 主计划 T1–T7、基线缺陷 B1–B18、验收总表 |
| `../devlog/` | 开发日志（按日期） |

### Agent（相机-视觉大模型，2026-10-20 起）

计划书、评审材料与四份只读调研（证据附录）。**MVP 已落地（2026-10-20）**：
`uv_agent` 包（`agent`/`skill_server`/`agent_supervisor`）、`uv_msgs/action/ExecuteSkill`、
`BasicMotion` 新字段、心跳与三层安全链，SIL 验收；两个系统预设用 `enable_llm_agent`
（默认 `false`）门控，**真机部署部分仍标 ⏸**。接口冻结单是 `agent/mvp_interfaces.md`，
接口/参数/依赖分别登记在 `interfaces/`、`node_parameters.md`、`architecture/node_dependency.md`。

| 文档 | 内容 |
|---|---|
| `agent/auv_agent_plan.md` | **计划书 V1**：需求/边界、现状基线、架构与设计决策、技能层、图像接入、自生成宏、安全、真机部署、接口改动、里程碑 M0–M6、测试与风险 |
| `agent/review_brief.md` | **外部审查书**：自包含的现状 + 计划 + 假设/待决问题，供 Gemini 等外部评审使用（§7 为评审问题清单） |
| `agent/review_response.md` | **对 Gemini 4 评审的回应**（2026-10-20）：逐条采纳/部分采纳/不采纳、5 处机制纠正、修订后的 v1 计划与 top-5 优先级 |
| `agent/review_response_round2.md` | **第二轮只读审查回应**（2026-10-20）：10 条控制边界缺口的逐条判断（8 条接受、3 条按最小正确范围修正）、落地位置、E2E/测试证据与剩余风险 |
| `agent/sauvc_2026_mission_prompt.md` | **SAUVC 2026 自主任务提示词迭代记录**：规则依据、去航点/去精确坐标版本、真实 Qwen3.5-9B 在 GPU 有头模式下的试跑结果与失败模式 |
| `agent/blue_drum_cycle.md` | 蓝桶往返任务、旧训练外观恢复、独立推理过门复核及验证证据 |
| `agent/gate_detection_recovery.md` | 门柱识别退化、独立图像证据与对齐恢复 |
| `agent/dashboard.md` | **Agent 可视化面板**：场景俯视图（AUV/门/flare/鼓/target mat）、Agent 提示词、最新输出、工具调用时间线；启动命令与截图 |
| `agent/prompt_review_2026_10_21.md` | **Agent 架构与提示词第一轮修订**：日志根因、START/map/odom/body 修正、历史记录与 map 坐标契约 |
| `agent/sauvc_stage_constraints.md` | **SAUVC 阶段约束与赛前先验**：mission_guard 阶段表、survey 误差、执行契约、受约束启动 |
| `agent/english_prompt_iterations.md` | **英文提示词与实跑迭代**：完整英文 prompt、逐次修复、两种布局的成功 episode 与独立轨迹审计 |
| `agent/two_layout_gate_validation.md` | **两种布局过门验证**：原布局 + 换位布局的 episode、独立审计与证据路径 |
| `agent/mvp_interfaces.md` | **MVP 实现接口冻结单**：ExecuteSkill/BasicMotion 字段、`/task/execute`、心跳/安全链、uv_agent 模块与并行分工（实现期文档） |
| `agent/mvp_status.md` | **MVP 实现状态（2026-10-20）**：交付清单、6 条 E2E 证据（mock / run_task / 在线 HTTP / supervisor / 安全上限拒绝 / START 幂等）、运行方式、真实 key/相机缺口与下一步 |
| `agent/research/perception.md` | 感知侧事实：图像两条路径（实机只有 MJPEG）、YOLO 类别表冲突、`/perception/objects`、`_align_to_class` 精确语义、标定与风险 |
| `agent/research/skills.md` | 技能层事实：BasicMotion 11 命令、task_runner 44 任务参数、服务时序、安全状态机、Observation、缺口与 Skill API 建议 |
| `agent/research/sim_test.md` | 仿真/测试：入口与参数、场景清单、离线回放评测、GUI/视频流、新包接入规则、测试体系、L0–L4 验证工作流 |
| `agent/research/deployment.md` | 真机部署：AGX Orin/JetPack、内存/延迟估算、推理框架选型、Qwen 模型候选、云端 API、双后端抽象、部署风险 |

### 视觉定位审计（2026-10-21）

一次仿真 run（`sauvc_2026_finals_flare_center.scn`）暴露 `/perception/objects` 误差 7–24 m、
鬼影贴车、实例数上百。根因是 `position.py` 前视 `optical_to_body` 多转 180°（场景/引擎/录像
三方对拍）+ 退化的 3D 最小二乘回退绕过视差门限；已修并加"从场景现算对拍"的回归测试。

| 文档 | 内容 |
|---|---|
| `agent/vision_audit/README.md` | **总报告**：根因链、真实数据对照（外参改对后三角化 0.03–0.18 m）、修复清单、验证与后续建议 |
| `agent/vision_audit/cam_convention.md` | 相机光学系：Stonefish 引擎 → `.scn` rpy → `position.py` 矩阵 → 193 个实拍 bbox 的四假设检验 |
| `agent/vision_audit/pixel_pipeline.md` | 像素空间/分辨率/letterbox/类别 id 审计、down 相机与 `camera_ok`、bbox 中心的高度偏差 |
| `agent/vision_audit/estimator_bugs.md` | 估计器 D0–D8 缺陷、数值复现、最小补丁与 A/B 实测（旧 30 实例/20.9% 鬼影 → 新 1 实例/0 鬼影） |

> 运行数据（调试日志、报告、记忆）默认落在仓库根 `youlong/`（不在 `docs/` 下，独立 `.gitignore`），
> 目录约定与文件格式见 `youlong/README.md`；计划书 §11.3 有与代码的对应关系。

### 包级文档（不在本目录，链接见下）

| 文档 | 内容 |
|---|---|
| `workspace_auv/docs/basic_motion_action.md` | `basic_motion` 动作完整用法 |
| `workspace_auv/docs/perception.md` | 感知架构与数据流 |
| `workspace_auv/docs/debug_guide.md` | 调试手册（ros2 CLI、动作测试、仿真） |
| `workspace_auv/docs/coordinate-design.md` | `Coordinate` 类设计 |
| `workspace_auv/docs/laser_mapping.md` | 线激光建图（`uv_mapping`）设计与**实测误差预算** |
| `workspace_sim/stonefish_notes.md` | Stonefish 引擎行为、场景结构、已知坑 |
| `tasks_json_and_pool_debug_guide.md` | **SAUVC 2027 实机调试与 `tasks.json` 全参数手册**（仓库布局、三层围栏标定、分段/单任务调试 JSON 模板） |

## 维护规则

1. **改代码必须同一次改动里改文档**：

   | 你改了什么 | 必须更新 |
   |---|---|
   | ROS 参数默认值 / launch 参数 | `node_parameters.md` |
   | 话题名、消息类型、发布者/订阅者 | `interfaces/topic_contract.md` |
   | 包依赖、启动顺序 | `architecture/node_dependency.md` |
   | 坐标系、外参、DVL 波束角 | `frames/` 两篇 + 重跑 `derive_extrinsics.py --out` |

2. **校验命令**（都不需要跑栈，纯源码/文档比对）：

   ```bash
   python3 scripts/check_docs_contract.py --check     # 漂移即 exit 1
   python3 workspace_sim/tools/derive_extrinsics.py --check
   python3 workspace_sim/tools/check_dvl_geometry.py
   python3 -m pytest workspace_sim/src/uv_sim/test/ -q
   python3 -m pytest workspace_auv/src/uv_control/test/ -q
   ```

3. **标记含义**（各文档通用）：

   | 标记 | 含义 |
   |---|---|
   | ✅ | 已与代码逐条核对，当前准确 |
   | ⏳ | 已知不完整或即将失效，等后续任务回填 |
   | 🔗 | 事实源在别处，本节只留链接 |
   | ⏸ | HIL/实机相关，当前阶段暂缓（SIL 优先） |

4. **禁止复制事实**：话题表只在 `topic_contract.md` 存在；参数表只在 `node_parameters.md` 存在；
   外参数值只在 `frames/extrinsics_reference.md` 存在。其他文档用链接。
   （T3a 之前 `hil_architecture.md`/`node_parameters.md` 各有一份话题表，已经出现不一致。）

5. **缺口要登记，不要静默**：已知问题写进对应文档的「缺口 / 待补」表并标注豁免，
   这样校验工具既能保持绿色，又不会让人误以为问题不存在。

## 待补清单（跨文档汇总）

| # | 缺口 | 何时 |
|---|---|---|
| 1 | ~~`interfaces/service_action_contract.md`（服务/动作字段语义）~~ | ✅ T3b（含引擎自带服务与死定义登记） |
| 2 | ~~`interfaces/launch_entries.md` 与 launch 参数表（T4 重排 `uv_bringup` 后）~~ | ✅ T4 |
| 3 | ~~话题频率 / QoS 列（需实时快照）~~ | ✅ T3b（`interfaces/topic_rates.md` + 入库快照；**sil-gpu / HIL 的快照仍欠**） |
| 4 | ~~`sim_bridge` 参数与话题归属按 T5 的新结构改写~~ | ✅ T5（拆成 7 节点，见 `node_parameters.md` §仿真节点与 `topic_contract.md` §1） |
| 5 | 实机外参的实测复测（`frames/extrinsics_reference.md` §2 中「未验证」的行） | ⏸ 待硬件 |
| 6 | `node_dependency.md` §2 的 D2/D4 依赖缺口（D1/D3 已修） | 随包补齐 |

## Agent 仿真补充文档

- [动作距离策略](agent/action_distance_policy.md)
- [门口布局净空](agent/clear_gate_layout.md)
- [顺序撞杆及前视双目瞄准](agent/flare_sequence.md)
- [困难场景记录](agent/hard_scene_3615778749.md)
- [分割模型训练](agent/sauvc_segmentation_training.md)
- [定位几何质量](agent/vision_audit/localization_quality.md)

- [十分钟完整流程的日志分析与Astra咨询](agent/ten_minute_execution_plan.md)
- [Astra加速架构审阅](agent/ten_minute_astra_review.md)
