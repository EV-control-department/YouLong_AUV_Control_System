# Agent 架构与提示词修订（2026-10-21）

后续已根据在线失败日志新增代码阶段约束，见 [SAUVC阶段约束与赛前先验](sauvc_stage_constraints.md)。下文为第一轮修订记录。

当前链路：ROS 传感器回调 → observation 新鲜度过滤 → 系统提示词 + 技能目录 + mission.goal + 最近 5 步历史 + 当前图像 → Qwen3.5-9B → JSON/技能白名单校验 → ExecuteSkill → BasicMotion/task_runner → 实际结果写回下一步。独立 watchdog 和 skill_server 负责超时与运动限制。START 在 mission loop 前自动执行。此次保持单模型逐步决策架构与模型选型。

## 日志里的根因

- `youlong/episodes/2026-10-21T01-01-35_mission/decisions.jsonl` 第 2 步选择位于艇后的 look_at_point，随后 yaw 约 -171°，后续“前进 3 米”实际回到起点。第 6 步又执行 dz=0.8，混淆目标深度与增量。
- `2026-10-21T01-18-12_mission` 中 yaw≈-90° 后反复 dx=3，odom.y 从约 0 下降至 -7.7，仍以“x 尚未到搜索区”为由继续前进。
- `2026-10-21T01-22-54_mission` 第 5 步再次下潜 0.8 米；第 12 步 dx=3、dz=0.8，因三维位移 3.10 米超过 3 米而拒绝。
- 同期 `youlong/tmp/known_sim.log` 多次出现 `_travel_world` 中 `t.rz` 的 NameError。水平 BTRAVEL 根本未执行；不能靠改提示词解决。
- 运行任务文本来自 `youlong/tmp/sauvc_mission_prompt_v21_*.txt` 等临时版本。中文版约 7183 字，反复叠加 FIRST remember、MUST look、单柱横移、固定测试坐标等规则。单柱位置不足以确定门中点；绝对坐标差也不能直接当机体系横移量。
- `_mission_loop` 原来只把 `decision.to_dict()` 放入历史，`_render_history` 又仅保留技能名；参数、执行结果、位姿均丢失。Decision.ok 是解析成功，不是运动成功。
- position 原来直接用 PoseInfo.robot_*（odom）三角化，ObjectPosition.world_* 却被消费者按 map 使用。起点不为零/START 重置时会错位。

## 已修改

- 系统提示词版本 `2026-10-21.1`：修正 START、map/odom/body、相对/绝对深度；明确先查真实执行结果、超时可能部分移动、不得无证据宣告成功。渲染技能参数时保留 desc，模型能看到参数的含义。
- 当前推荐任务文件为 `workspace_auv/src/uv_agent/config/missions/sauvc_2026_finals.txt`，1518 字。按下潜→搜索→接近/对准→穿门→观察推进；下潜用目标水深减当前水深，使用 move_body 保持朝向；去掉固定测试门点和“每步先记忆/先看门”。旧 v2/v3/v4 与 tmp 版本保留为历史，后续启动请切换任务文件。
- 历史传完整执行 record，并渲染参数、成功/失败、失败原因、动作前位姿、可用的动作后位姿。缺少执行结果明确标为 unknown。
- 观测包含剩余步数/时间；相机成功取帧后才标记 front 可用。
- 每条新决策日志保存完整结构化 observation、prompt_version、image_attached。图像仍需 store_images=true 才能回放，日志中的旧 digest 无法还原当时的全部视觉输入。
- 修复 `_travel_world` 未定义变量；position 在三角化之前把 PoseInfo 还原到 map，发布 header.frame_id=map。保留工作区已有其他修改。

## 验证与适用范围

以下测试使用 ROS Jazzy 与当前 install 的消息定义，且 ROS_LOG_DIR 指向 /tmp：

```bash
source /opt/ros/jazzy/setup.bash
source workspace_auv/install/setup.bash
ROS_LOG_DIR=/tmp/youlong-agent-review-ros python3 -m pytest -q \
  workspace_auv/src/uv_agent/test \
  workspace_auv/src/uv_control/test/test_basic_motion_contract.py \
  workspace_auv/src/uv_perception/test/test_position_frame.py
```

结果：333 passed，1 skipped。新增回归覆盖部分运动失败后的历史保留、解析成功不冒充执行成功、参数语义、预算、水平 travel 和 START 前后 map 坐标连续性。HTTP/相机测试需本机 socket，沙箱内运行会失败，已在允许本机端口的环境中跑通。

当前会话没有 AGENT_LLM_API_KEY，未执行在线 Qwen 或新的整场仿真；测试通过不代表过门成功率已提升。下一轮应使用同一模型/场景/预算和推荐任务文本，开启 store_images，对比重复下潜、无进展转向、运动拒绝、真实过门证据与最终完成率。已有进程不会自动替换 mission 参数或重新加载 Python 源码；需重新启动加载新版本。

需留意：远处物体定位误差与重复假设仍可能出现；本次只修复坐标契约。任务阶段和成功证据目前仍由模型判断，尚未增加独立过门判定器。历史中的“换策略”是模型约束，底层仍执行现有的连续失败保护。
