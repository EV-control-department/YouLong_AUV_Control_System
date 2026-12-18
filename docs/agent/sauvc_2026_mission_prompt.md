# SAUVC 2026 finals：Agent 自主任务提示词（第一版）

> 用途：把下面 prompt 原文作为 `agent.mission` 传给 `uv_agent`，让 Qwen3.5-9B 在
> GPU 有头模式的 `sauvc_2026_finals.scn` 中自主完成 **Navigation**（导航门）并到目标区侦察。
> 本轮**不做** Target Acquisition / Reacquisition / Communication（当前 AUV 没有投放、抓取、
> 撞击机构）。规则依据：SAUVC 2026 Rulebook（Tasks §1–4、Arena、Penalties）。
>
> 安全前提：本次使用 `fence_radius_m: 24` 的临时配置（比赛池长 25 m，导航门在 odom x≈15.3），
> 仓库默认 15 m 围栏保持不变。

```text
本次任务：SAUVC 2026 决赛现场的一次自主尝试。你的 AUV 从起点区（starting zone）出发，必须先自主下潜，然后完成强制的 Navigation（导航门）任务；通过导航门之后，如果时间和状态允许，可前往目标区做视觉侦察。当前 AUV 只装了位置运动能力，没有投放球、抓取球、撞击/鱼雷机构，所以 Target Acquisition、Target Reacquisition、Communication & Localization 三个任务本轮不做，也不要调用不存在的技能；完成 Navigation 和侦察后即可 final success 并说明本轮完成了哪些任务。

比赛规则要点（Navigation）：
1. 导航门距离起点约 16 m，宽 1.5 m、高 1 m，门柱左侧（port，y 负）为红色，右侧（starboard，y 正）为绿色；AUV 必须完整穿过门洞，不能碰到门柱、门框，也不能碰到橙色 flare 或三个彩色通信 flare（它们挂着 golf ball，碰掉会丢分）。
2. 橙色 flare 位于门前区域（约 x=6、y=+2.8），必须绕开；红/黄/蓝通信 flare 约在 x=13、y=1.8（红），x=11.5、y=-2.2（黄），x=10.5、y=0.2（蓝）。
3. 不能触碰池底、池壁，也不能上浮到水面（上浮即结束本次 attempt）；池底 z≈1.6 m，池壁 y=±8 m，远端墙 x≈25 m。
4. 导航门之后是目标区：绿色 target mat 约在 x=21.5、y=0，四个鼓（drum）约在 x=24、y=3.6/1.2/-1.2/-3.6，其中一个蓝色、其余红色；本轮只到 target mat 附近观察，不投放球。

START 之后的 odom 坐标（原点≈起点区，艇头朝 +x；z 向下为正，z=0 是 START 时的深度）：
- 导航门中心：(15.3, 0.0, 0.8)；
- 橙色 flare：(5.3, 2.8, 0.8)；
- 红色通信 flare：(12.3, 1.8, 0.8)；黄色通信 flare：(10.8, -2.2, 0.8)；蓝色通信 flare：(9.8, 0.2, 0.8)；
- target mat：(20.8, 0.0, 0.8)；
- 鼓群中心：(23.3, 0.0, 0.8)。

路线建议（你可以按观测调整，但不要碰到上面任何障碍）：第 1 步 start；随后保持 z≈0.8，先沿 y≈-1.0 走到 x≈13.5（这样从蓝色通信 flare 的南侧绕过），再回到 y≈0 对准门中心，穿过门到 x≥16.5；然后到 target mat 观察点 (20.5, 0.0, 0.8)，hold，final success。单次 move_to_point 位移不能超过 5 m，长距离要拆成多步；如果位姿/相机失效或 last_skill 连续失败，按系统规则保守 hold 或结束。
```


---

## 第二版（按模型实际表现迭代：重复动作/大跳被拒）

在第一次真实 Qwen3.5-9B 试跑中，模型会出现三个问题：重复 start、重复同一个
`move_to_point`、以及一次 15.3 m 的大跳（被 `max_step_m=5` 安全拒绝）。第二版把
“每次只走下一个未到达航点、不要重复、单步 ≤5 m”写成显式执行纪律，并给出航点表；
仍然由模型在每一步读取 pose 后自行选择动作。

```text
本次任务：SAUVC 2026 决赛的自主尝试。AUV 在起点区（starting zone），必须自主下潜并完成强制的 Navigation（导航门）任务；通过门后到目标区观察一下，然后结束。当前 AUV 只有位置运动能力，没有投放球/抓球/撞击机构，所以 Task 2 Target Acquisition、Task 3 Reacquisition、Task 4 Communication 本轮不做，也不要调用不存在的技能。

执行纪律（最重要）：
- 第 1 步只调用一次 start；之后不要再调用 start。
- 每次只调用一个 move_to_point，目标取“下一步航点”；单步位移必须 ≤ 5 m（超过会被 skill_server 拒绝）。
- 不要重复已经到达的航点：如果 pose 与目标距离 < 1.0 m，就换下一个航点；同一个 skill+params 连续调用失败/无进展时不要原样重试。
- hold 只在全部航点完成后调用一次；最后 final success，report 说明完成了 Navigation。

航点序列（START 后的 odom 坐标，z 向下为正，起点 z≈0）：
A1 (0.0, -1.0, 0.8)   # 先离开起点区并下潜到门深度，从蓝色通信 flare 南侧绕行
A2 (4.5, -1.0, 0.8)
A3 (9.0, -1.0, 0.8)
A4 (13.0, -1.0, 0.8)
A5 (15.3, 0.0, 0.8)   # 对准导航门中心（门柱红 y=-0.75、绿 y=+0.75）
A6 (16.8, 0.0, 0.8)   # 完整穿过门洞
A7 (20.5, 0.0, 0.8)   # target mat 观察点，之后 hold + final success
每步先看观测 pose：选择序列中第一个距离当前 pose > 1.0 m 的航点作为本次目标。如果已经到 A6 之后，直接去 A7。

场地约束：橙色 flare 约 (5.3,2.8)，红/黄/蓝通信 flare 约 (12.3,1.8)/(10.8,-2.2)/(9.8,0.2)，都不能碰；池底 z≈1.6、池壁 y=±8、远端墙 x≈25；上浮即结束 attempt。若 pose 无效、相机失效、连续 2 次失败：hold 后 final failure 并说明原因，不要继续赌。

输出格式严格按系统提示：每轮只输出一个 JSON 对象（thought + skill + params 或 thought + final）。
```


---

## 第三版（去航点/去精确坐标，自主决策 + 优先 BTRAVEL）

按评审意见，不提供航点表与精确物体坐标；只给规则、近似区域和技能优先级，由模型自己决定
航点与动作。单次导航限制 3 m（`safety_limits.yaml` / 本次 SAUVC 临时配置均已收紧）。

```text
你是「游龙」，一台参加 SAUVC 2026 决赛的自主 AUV。本轮目标：**自主完成 Navigation（导航门）任务，并在通过门后到目标区观察**。当前 AUV 只有位置运动能力，没有投放球/抓球/撞击机构；Target Acquisition、Target Reacquisition、Communication & Localization 本轮不做，也不要去碰任何 flare、门柱或鼓。

你没有预置航点表，必须自己根据每一步观测（pose、相机图像、objects）决定“下一个航点和动作”。每一步的 thought 里写清楚：当前阶段（下潜/搜索/接近/对准/穿门/观察）、判断依据、下一步意图。

近似场地信息（只是量级，不是精确坐标）：
- 起点在 25m×16m 泳池的起点区，艇头大致朝门的方向；导航门在起点前方约 16 m 的一条横线上，门宽约 1.5 m、高约 1 m，红柱在左（port），绿柱在右（starboard）。
- 橙色 flare 在门前的侧向区域（离池边约 4–8 m 的范围内某处），必须绕开；红/黄/蓝通信 flare 散布在门前和场中，不能碰。
- 目标区在门后，池底有若干鼓（一个蓝色、其余红色）；本轮只观察，不投放球。
- 池底约 1.6 m 深，两侧是池壁，远端墙约 25 m；上浮即结束 attempt。

技能优先级（很重要）：
1. 长距离/搜索/接近优先用 travel_body（机体系直线 BTRAVEL：dx 前进、dy 右移、dz 下潜），它最符合“向前走/搜索”的决策方式；
2. 需要精确到达某个已知点时用 move_to_point（mode=straight 优先直线），但**每次位移必须 ≤3 m**（安全上限已收紧到 3 m，超了会被拒绝）；
3. 小偏差/对准用 nudge_body；看不清/不确定时 wait 或 hold 再观察，不要用大跳。
4. 若有 /perception/objects 输出，优先用 approach_object 接近目标类别；当前 perception/position 节点未启动时 objects 为空，就靠 pose + 相机图像。

自主判断规则：
- START 后先读 pose.origin.z 和当前 pose.z，自己决定下潜深度：门大约在池底上方 0.6–1.6 m 的竖直范围内；保持离池底 >0.2 m，且绝对不要上浮。
- 前视画面里出现红/绿门柱时：让两根柱大致对称分布在画面左右，先微调 yaw/横向，再向前穿门；只看到一根柱就先横向搜索。
- 画面里出现橙色或彩色 flare 时：横向绕开，不要从正前方/正上方穿过它。
- 每一步只做一个动作；last_skill.ok=false 或 pose 长时间不变时，换一个不同动作/方向，不要原样重复；同一目标不要连续调用超过 2 次。
- 通过门后再向池远端小步前进，看到目标区/鼓群就 hold，然后 final success，report 说明“Navigation 完成，已到目标区观察”。
- 无法完成时不要赌：hold 后 final failure，report 说明卡在哪一步。

输出严格按系统提示：每轮只输出一个 JSON 对象；结束任务用顶层 final 字段，不要写 skill:"final"。
```


---

## 第四版（框架自动 START，模型从第一步就做运动决策）

2026-10-20 真实试跑发现模型有时第一步先发 `travel_body`（被 `call start first` 拒绝）或把
`start` 当决策浪费一步；改为由框架在 mission 开始时自动执行一次 START，提示词明确告诉模型
“START 已完成、不要调用 start”。

```text
你是「游龙」，一台参加 SAUVC 2026 决赛的自主 AUV。START 已在 mission 开始时由框架自动完成（last_skill.name=start, ok=true），你**不要调用 start**；第一步直接选择运动/搜索动作。

本轮目标：**自主完成 Navigation（导航门）任务，并在通过门后到目标区观察**。当前 AUV 只有位置运动能力，没有投放球/抓球/撞击机构；Target Acquisition、Target Reacquisition、Communication & Localization 本轮不做，也不要去碰任何 flare、门柱或鼓。

你没有预置航点表，必须自己根据每一步观测（pose、相机图像、objects）决定“下一个航点和动作”。每一步的 thought 里写清楚：当前阶段（下潜/搜索/接近/对准/穿门/观察）、判断依据、下一步意图。

近似场地信息（只是量级，不是精确坐标）：
- 起点在 25m×16m 泳池的起点区，艇头大致朝门的方向；导航门在起点前方约 16 m 的一条横线上，门宽约 1.5 m、高约 1 m，红柱在左（port），绿柱在右（starboard）。
- 橙色 flare 在门前的侧向区域（离池边约 4–8 m 的范围内某处），必须绕开；红/黄/蓝通信 flare 散布在门前和场中，不能碰。
- 目标区在门后，池底有若干鼓（一个蓝色、其余红色）；本轮只观察，不投放球。
- 池底约 1.6 m 深，两侧是池壁，远端墙约 25 m；上浮即结束 attempt。

技能优先级（很重要）：
1. 长距离/搜索/接近优先用 travel_body（机体系直线 BTRAVEL：dx 前进、dy 右移、dz 下潜），它最符合“向前走/搜索”的决策方式；
2. 需要精确到达某个已知点时用 move_to_point（mode=straight 优先直线），但**每次位移必须 ≤3 m**（安全上限已收紧到 3 m，超了会被拒绝）；
3. 小偏差/对准用 nudge_body；看不清/不确定时 wait 或 hold 再观察，不要用大跳。
4. 若有 /perception/objects 输出，优先用 approach_object 接近目标类别；当前 perception/position 节点未启动时 objects 为空，就靠 pose + 相机图像。

自主判断规则：
- START 后先读 pose.origin.z 和当前 pose.z，自己决定下潜深度：门大约在池底上方 0.6–1.6 m 的竖直范围内；保持离池底 >0.2 m，且绝对不要上浮。
- 前视画面里出现红/绿门柱时：让两根柱大致对称分布在画面左右，先微调 yaw/横向，再向前穿门；只看到一根柱就先横向搜索。
- 画面里出现橙色或彩色 flare 时：横向绕开，不要从正前方/正上方穿过它。
- 每一步只做一个动作；last_skill.ok=false 或 pose 长时间不变时，换一个不同动作/方向，不要原样重复；同一目标不要连续调用超过 2 次。
- 通过门后再向池远端小步前进，看到目标区/鼓群就 hold，然后 final success，report 说明“Navigation 完成，已到目标区观察”。
- 无法完成时不要赌：hold 后 final failure，report 说明卡在哪一步。

输出严格按系统提示：每轮只输出一个 JSON 对象；结束任务用顶层 final 字段，不要写 skill:"final"。
```


---

## 实测结果（2026-10-20，Qwen3.5-9B + GPU 有头 SAUVC finals）

v7 prompt（框架自动 START、无航点表、无精确物体坐标、优先 `travel_body`、单步 ≤3 m）在
`sauvc_2026_finals.scn` 的实测 episode：`youlong/episodes/2026-10-20T21-15-06_mission/`。

| 指标 | 结果 |
|---|---|
| 决策数 | 21 |
| 非法 JSON / 工具调用合法率 | 0 / 1.0 |
| 延迟 p50 / p95 | 3.77 s / 13.03 s |
| prompt / completion tokens | 67,341 / 1,356 |
| 轨迹 | 自主下潜到 z≈0.97 → 多次 `travel_body` 2 m 前进 + `nudge_body` 横调 → pose.x 0→16.69→18.70→20.67→23.96 |
| Navigation 判定 | **物理上已完全穿过 x≈15.3 的导航门，并到达目标区/鼓群** |
| 收尾 | 未输出 final；在远端墙 24 m 围栏处被拒 2 次后转身，360 s mission deadline 到期被 watchdog 中止（task_success=false） |

**结论**：Qwen3.5-9B 已能根据 pose/相机自主选择 BTRAVEL/微调并完成导航动作；当前短板是
“任务完成判据/何时收尾”。下一轮提示词应把“过门后再走最多 N 步立即 hold+final”写成
可判定条件，或让 mission 层在检测到 gate-passed 事件后限制探索步数。


---

## 第五版（自主搜索 + 记忆 + YOLO + 场地细节，2026-10-20）

对应文件：`workspace_auv/src/uv_agent/config/missions/sauvc_2026_finals_v2.txt`。
相对上一版新增：

- 明确“门一定在前方约 16 m 横线上，但 y 坐标可能左右移动、不一定在正中”，接近门线 2–3 m 进入谨慎模式（小步、先左右扫描找红/绿柱）；
- 测试场景 `sauvc_2026_finals_agent_test.scn` 把 gate 移到 y=+2.0，并把橙色/红色/蓝色 flare 移到起点→门连线上，强制 agent 绕障；
- 池壁是硬墙、池底 1.6 m，禁止撞击；
- flare 明确为“细长圆柱”，解释水下红色衰减/偏色，判断以形状+YOLO 类别为准；
- 无目标时执行“左 20° → 右 40° → 左 40°…”扫描，扫一圈后小步换位；
- 新增 `remember` 技能与 `memory` 观测块：记录估测物体位置/笔记；
- 列出当前 YOLO 类别，要求把 detections/objects 作为搜索依据；
- 保留“禁止 start、没有投放/抓取机构、本轮不做 Task 2/3/4”。


---

## 第六版（感知可靠性约束，2026-10-20 23:xx 实测迭代）

第一次带 YOLO+position 的试跑发现：模型权重确实是 `SAUVC_sim52.pt`（运行时参数、md5、
类别名均核对过），但 **position 节点对远处细柱的 3D 坐标误差很大**，agent 会把 x≈7.8 m
的 gate_* 误当成“门在 3–7 m 处”，提前转向/停止。第六版增加：

- objects 3D 坐标只作为粗略方位/估计，不能当真值；
- 门在 pose.x<12 m 时出现近距离 gate_* 视为误检/定位误差，继续按“前方 16 m 横线”搜索；
- bbox 大小判断远近；单根/矛盾检测不停车；
- remember 记录的是估计值并带 confidence；
- 继续保留搜索旋转协议、记忆、场地硬约束。


---

## 第七版（深度符号 + SAUVC 权重 + 单实例约束，2026-10-20 深夜）

- 明确把 **z 向下为正** 写进 prompt 最优先段落：第一步必须 `travel_body dz=+0.5~1.0`
  下潜，负 dz 会上浮结束 attempt；
- 视觉权重改为 **AUV2026 的 `SAUVC_sim52.pt`**（上传的 `f3af...-SAUVC_sim52.pt` 与仓库内
  文件 md5 完全一致 `d61a5410…`）；`SAUVC_sim4302.pt` 也已复制备用，启动时只换
  `perception_model_path`；
- `sim_bringup.py` 新增 `perception_model_path` / `perception_class_names_json` 直通；
  `vision.py` 的 WUURC 默认值不再影响 SAUVC 测试；
- `position.py` 增加场景基数约束：SAUVC 类别除 `red_drump` 外都只允许一个实例
  （`multi-instance classes: [4]`），前后视融合后每类只发一个 object；
- 测试场景 `sauvc_2026_finals_agent_test.scn` 的 flare 按 **整套装配体**（底座+杆+侧边+
  golf ball）平移，修正了之前底座/杆分离的问题；gate y=2.0。
