# AUV Agent 系统与提示词审查（2026-10-21）

审查对象是当前工作区的 `uv_agent` 及其感知、任务、运动接口；包括尚未提交的实现。本文提出修复建议，没有修改项目代码、启动控制栈或调用在线模型。

现有基础包括技能目录与参数校验、运动限幅、独立 supervisor、任务超时、episode 日志与双后端。主要缺漏集中在真实数据接线、坐标契约、取消时序和任务完成证据。

## 验证范围

- source ROS Jazzy 与 AUV overlay 后，`uv_agent/test`：**274 passed, 1 skipped**。HTTP 测试使用本机 stub，未调用真实模型。首次沙箱运行受本机 socket 权限影响，经批准重跑通过。
- `python3 scripts/check_docs_contract.py --check`：**通过**，95 参数、19 入口、100 话题端点、13 包。
- 额外检查了生产消息构造与位姿 freshness 方法；未复跑 GPU SIL、真实 ROS 控制调度、AGX 或硬件。因此下列时序风险区分为代码路径分析，不能冒充实机事故复现。
- 现有测试通过只能证明其覆盖的行为；文档契约校验也不能证明字段语义、帧转换与运行时接线正确。

## 一、优先修复的实现缺口

### 1. P1：旧位姿持续转发后，被当成新测量

[skill_server.py:144](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_agent/uv_agent/skill_server.py:144) 每次收到 PoseInfo 都更新接收时刻；[249 行](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_agent/uv_agent/skill_server.py:249) 仅据此判断 freshness。可是 [basic_motion.py:1628](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_control/uv_control/basic_motion.py:1628) 会持续发布旧测量 stamp。

导航源停止、basic_motion 仍存活时，安全层可能一直相信位姿有效。提取真实方法的离线检查也确认：相同旧 stamp 重新到达后再次被判 fresh。

建议同时维护接收超时、测量时间推进超时；区分 ROS 时间与 monotonic 时间，处理仿真暂停、时间回退。补“测量停止但中继继续发布”的回归场景。

### 2. P1：disable 在互斥回调组内等待本组响应

[agent_node.py:184](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_agent/uv_agent/agent_node.py:184) 的服务和安全 client 共用默认互斥 callback group；[493 行](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_agent/uv_agent/agent_node.py:493) 在 disable 回调中阻塞等响应。skill_server 的 [disable:228](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_agent/uv_agent/skill_server.py:228) 到 `hold_now()` 同样如此。

按本机 rclpy 的调度语义，响应处理受同组互斥阻挡，导致本地等待超时、心跳延迟。远端 hold 可能已经执行，不能据此断言“完全没有停车”。这是静态调度分析，仍需隔离 ROS executor 集成验证。

建议拆开服务与 client 的 callback group，或改非阻塞状态机；测试应通过真实 executor 调服务，而非直接调用回调并 mock hold。

### 3. P1：发送目标期间取消，可能遗失迟到的 accepted handle

[agent_node.py:745](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_agent/uv_agent/agent_node.py:745) 和 [skills.py:801](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_agent/uv_agent/skills.py:801) 在等待 goal response 超时或被取消时直接返回。尚未拿到的 handle 不会登记，也没有迟到响应补取消。

建议追踪 pending future 与 mission generation；旧任务的 accepted handle 一旦返回，必须取消、确认终态并收尾。补“响应延迟超过 5 秒”和“等待接受期间 disable”的测试。

### 4. P1：对象坐标被提示词误标成 map，工具重复转换

[position.py:226](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_perception/uv_perception/position.py:226) 用 PoseInfo.robot_* 建射线；这些量由 basic_motion 以 odom 位姿发布。因此该定位路径的 `world_*` 实际是 odom。

但任务 [v4_en:10](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_agent/config/missions/sauvc_2026_finals_v4_en.txt:10) 要求 position 对象使用 `frame="map"`；[skills.py:993](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_agent/uv_agent/skills.py:993) 又减 origin 并旋转。非零起点或初始航向下，会看向错误方向。

建议统一整个感知链的 frame_id；沿用当前定位实现时，对象应按 odom 使用。再以非零 origin、非零 yaw 验证。仅修改提示词会留下上游射线缓存跨 START 等坐标生命周期问题，需要一起检查。

### 5. P1/P2：模型得到的检测信息不完整，相机健康状态也不准确

[agent_node.py:390](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_agent/uv_agent/agent_node.py:390) 未向适配器传 class_names，也没有提供图像尺寸；[observation.py:348](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_agent/uv_agent/observation.py:348) 会丢掉无法归一化的像素 bbox。结果可能只剩 class_id/conf，类别名为空、没有目标位置，无法支撑提示词要求的“看 YOLO 框判断左右、大小”。

[agent_node.py:698](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_agent/uv_agent/agent_node.py:698) 仅按相机是否配置设置 front=true，抓图失败仍可能显示可用；down 固定为 false，抓图流程也只有 front。

建议接通类别映射、每相机实际分辨率或归一化 bbox；抓帧之后生成带时间、相机名和错误原因的相机状态。增加从真实 DetectionArray 到最终 LLM observation 的接线测试。

### 6. P1/P2：跨运行空间记忆没有失效边界

[agent_node.py:632](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_agent/uv_agent/agent_node.py:632) 跨重启加载同一记忆；记忆只有 xyz/confidence/time，没有 frame、origin generation、scene、episode，也没有 TTL 过滤。

建议将长期经验笔记与本轮空间记忆分开；空间记忆绑定 frame/origin/scene/来源和时间，原点改变即清除或显式转换。模型推测写入的坐标必须保留“推测”属性，不能冒充当前传感器测量。

### 7. P2：安全配置、使能与控制所有权仍有缺口

- [skill_server.py:130](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_agent/uv_agent/skill_server.py:130) 读配置失败静默回落默认，可能把 3 米单步放宽到 5 米；[61 行](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_agent/uv_agent/skill_server.py:61) 还无条件用参数覆盖 YAML 的 timeout/freshness。应严格校验并明确配置优先级，错误时拒绝使能。
- [skill_server.py:197](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_agent/uv_agent/skill_server.py:197) 收到使能 topic 的 false 只改变布尔值，没有走服务同等的取消与 hold。应统一禁用入口语义。
- task/agent 互斥依赖技能开始时的 task 状态快照。建议在统一运动入口维护 owner/lease，定义人工接管、任务和 agent 的优先级及撤销规则。
- finals 配置的 24 米圆围栏、5 米相对深度限幅不能代表 25×16 米、约 1.6 米深的矩形池和池底净空。需要场地边界、艇体尺寸和障碍净空约束。

### 8. P2：结束任务直接相信模型，缺少独立完成验证

[agent_node.py:886](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_agent/uv_agent/agent_node.py:886) 直接接受 final.status；其分支还早于推理后的 abort/deadline 检查。任务里的“x 超阈值且门柱消失”无法排除绕门或转头。

建议由程序维护任务阶段和证据：先确认门、对准门内通道、穿越门平面、验证后方关系、完成观察。模型提出结束请求，程序验证成功条件、预算和停止状态，再记录 success；证据不足时记为 failure 或待确认。

正常技能已经等待动作终态，位置动作也会保持目标。因此“final 没再发一次 hold”本身不能证明艇还在继续运动；统一收尾仍值得加入。

### 9. P2：历史、急停统计与评测证据不足

[agent_node.py:932](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_agent/uv_agent/agent_node.py:932) 历史只放 decision；[prompts.py:421](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_agent/uv_agent/prompts.py:421) 只渲染技能名，丢掉参数、结果和位姿变化。因此模型难以判断连续失败、扫描覆盖和是否取得进展。

同时 observation 的 estop 被硬编码 false，而 [episode_log.py:297](/home/origin/YouLong_AUV_Control_System/workspace_auv/src/uv_agent/uv_agent/episode_log.py:297) 依赖未接通的安全字段统计急停。因此现有 summary 的 estop_count=0 不能证明没有急停。

建议记录独立 supervisor 事件、真实安全状态、技能错误码；为回放记录结构化观测、prompt/config 版本、图像 hash/尺寸/时间。构建固定失败场景集，比较任务成功率、误报成功、无进展循环、拒绝率和耗时，避免只看 JSON 有效率。

## 二、提示词的直接问题与建议

| 当前问题 | 建议 |
|---|---|
| system 要求模型首次 START，框架已自动 START，任务又禁止 START | 框架独占 START，从模型目录移除；system 明确已初始化 |
| odom 被写成北/东、水面 z=0，又与 body 混用 | map、odom、body 分清；odom 固定于 START，z 是相对深度 |
| target.y > pose.y 就判艇右侧 | 仅同一 frame 下求相对方位，并考虑当前 yaw；优先由工具算 bearing |
| 推荐调用已隐藏的 get_snapshot | 仅引用生产目录实际可用技能；观测更新由框架完成 |
| 原地转向被说成“不会碰撞” | 改为无主动平移，仍需艇体旋转净空 |
| 长扫描协议混有互相矛盾的工具选择 | 用少量阶段规则；扫描角、次数、无进展次数由代码维护 |
| 20°视差门槛搭配远距0.3–0.4米横移 | 远距用2D框/方位，靠近后再定位；基线按距离和净空规划 |
| 多轮观察判据没有对应历史与状态 | 提供阶段、证据、预算和动作结果，再要求模型据此判断 |

例如，10 米距离的 0.4 米横向基线仅约 2.3°；简单几何下达到 20°约需 3.6 米。该数值用于说明远距策略不匹配，不能直接当作安全运动指令。

建议采用三部分：**稳定系统契约 + 任务目标/规则 + 程序生成的当前状态**。技能目录从真实实现生成，减少重复描述；任务文本保留规则和目标，把需要跨轮计数的过程交给状态机。

以下是兼容现有 JSON 输出形式的系统提示词核心草案，仍需先修复上述数据接线，再在固定评测中验证：

```text
你是游龙 AUV 的单步任务决策器。每轮读取当前观测，调用目录中的一个技能，或提交 final。

START 已由框架执行。禁止再次初始化原点。
odom 固定于 START 时的位姿；body 随艇旋转。odom 的 z 是相对 START 的深度，正值向下，不能由 z=0 推断当前在水面。
对象和目标坐标必须使用明确、相同的坐标系。禁止凭字段名 world 推断 frame；无法确定时暂停运动。

只使用当前目录列出的技能与参数。
无新鲜位姿、视觉任务缺少有效图像或安全状态异常时，选择目录允许的安全保持动作。
记忆用于搜索线索；没有当前证据时，不把记忆中的坐标当作已确认目标。
动作失败后读取错误原因。相同目标连续失败时改变策略；仍无法确认安全或进展则提交 final.failure。
目标消失不能单独证明已通过或已完成；只有任务要求的证据成立才提交 final.success。
结束前执行 hold 并确认结果。

仅输出以下一种 JSON，不附带解释：
{"thought":"简短的可观测依据与动作目的","skill":"目录中的技能名","params":{}}
{"thought":"简短的完成或失败依据","final":{"status":"success或failure","report":"一句话结果"}}
```

下一版建议新增的 observation 字段包括 `mission.phase / remaining_s / steps_left / completion_evidence / no_progress_count`，以及最近动作的参数、错误码、前后位姿；这些字段当前尚未全部实现，不应只在提示词中假定存在。

对支持的后端可验证 JSON Schema 约束输出；当前使用 OpenAI 兼容接口，不代表 Qwen 服务支持全部 OpenAI Structured Outputs 能力。输出格式约束仍不能代替任务真实性和安全校验。提示词版本固定后用代表性案例评估，与 [OpenAI 官方提示词指南](https://developers.openai.com/api/docs/guides/prompt-engineering) 和 [结构化输出说明](https://developers.openai.com/api/docs/guides/structured-outputs) 的一般方法一致；本文对 AUV 的具体判断来自本地代码。

## 三、推荐实施顺序

1. 先修真实 freshness、disable 调度、迟到 goal 取消、对象 frame 和检测接线。
2. 再统一 START 与相机契约、空间记忆失效、安全配置和所有权。
3. 加入任务阶段、进展/完成验证、真实安全事件；缩短并统一提示词。
4. 用非零 origin/yaw、旧位姿重复发布、相机断流、延迟接受、绕门、无目标和连续失败等固定场景回归，再做 GPU SIL 与 AGX 验证。
