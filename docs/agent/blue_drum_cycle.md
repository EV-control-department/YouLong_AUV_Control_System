# Blue-drum delivery and return cycle

> 当前默认策略：由 agent 自主选择步长；入口许可和成功运动成立后，正向过 map x=17
> 直接推进，不再执行二次视觉验门。详见 [动作距离策略](action_distance_policy.md)。
> 下文回头验证章节保留为可选 visual_verification 策略及历史诊断。

The default `./start.sh --restart` entry now selects:

- Scene: `datasets/sauvc_segment_v1/runtime/auv.scn`, composed by
  `scripts/sauvc_dataset/prepare_runtime.py`, with the detailed arena and indicator AUV.
- Profile: `blue_drum_cycle_detailed_profile.yaml`.
- Mission: `missions/rescue_blue_drum_cycle_en.txt`.
- Safety profile: `safety_limits_blue_drum_cycle_detailed.yaml` (400 decisions / 2400 s). Stable routes allow up to 4.5 m and cleared turnarounds allow the remaining turn in one action; see [the distance policy](action_distance_policy.md).
- Vision weights: `SAUVC_yolo11n_seg.pt`; routine and review VLM: `Qwen/Qwen3.5-9B`.

## Stereo target tracking (2026-10-22)

After the Agent and focused reviewer confirm a blue drum in DOWN_LEFT, the
host may issue a one-shot `align_to_class` permit. The skill runs **200 position
target updates**, normally at up to 20 Hz. Each update triangulates the target
from left/right down detections and their own frame-time poses, applies an EMA
(alpha 0.08), and sends the filtered odom x/y with fixed observation depth and
heading. Actual image dimensions and the installation camera offset are used;
the detailed scene has a 0.23 m down-camera offset. If only one eye is usable,
the original 10 cm directional fallback remains available.

`SET(update_only=true)` latches each new target and returns immediately. The
vehicle keeps moving toward that target while the next observation updates it;
no arrival wait or repeated timeout is used. There is **no cumulative 0.5 m
limit**, no exact pixel-centre test, and no five-second no-progress rejection.
A stable relative-image bias is acceptable for this large receptacle. Success
requires 200 acknowledged updates supported by live measurements; target loss,
invalid pose, blocked path, cancellation or overall timeout still fails and
holds. Default overall timeout is 60 s (maximum 90 s).

Successful alignment directly accepts the drum checkpoint. No additional two
centred VLM frames or separate HOLD is required. The first success proceeds to
the return turn; the second proceeds to final hold. Manual image-based alignment
can still use the existing two-frame route. Pure turnarounds do not require the
extra diagonal-radius rotation-space test; the still-occupied gate corridor
remains a separate crossing condition. The task runner shares this stereo
tracking core. Physical release compensation can be calibrated as a fixed body
offset before an actual payload operation; these hover tasks do not invent a
release actuator.

Agent status lights are owned by `hw_manager`; see
[the indicator contract](../interfaces/indicator_light.md).

The following appearance notes describe the earlier training-compatible profile;
the detailed profile above is the current startup default.

## Appearance and physical scene

The training-compatible scene restores the original coarse solid red/green gate
posts, their 8 cm thickness, light crossbar, original looks, water and lighting.
Posts stay upright and the safe challenge layout is preserved: orange flare on
y=0; communication flares remain outside the opening and reserved approach/exit.
The separate 4 cm / black-band scene remains available for domain-shift and
future retraining experiments. This training-compatible version intentionally
matches the old rendered geometry rather than claiming exact agreement with the
later detailed gate diagram. It does not alter the weights or fabricate labels.

An offline swept-body certificate confirms a traversable route, including
independent ±5° attitude bounds; worst gate-leg clearance is about 3.47 cm for
that conservative box. The certificate is not supplied to the runtime agent:
`youlong/tmp/gate_evidence_20261021/training_appearance_passage_certificate.json`.

## Mission and phase coordinator

The English prompt uses a short fictional rescue premise, then concrete goals and
completion evidence. It omits competition names and rule URLs. The route is:

1. Forward gate traversal and a blue-drum overhead checkpoint.
2. Turn, return through the gate, and turn on its starting side.
3. Forward traversal again, second blue-drum overhead checkpoint, final hold.

`BlueDrumCycle` wraps the existing gate executive rather than allowing model text
to set counters. The return leg rotates its internal planning coordinates by
180°, including obstacle envelopes and pool limits; generated skills remain
current-body increments. Internal matching swaps red/green identities for the
reverse view, while original detector labels and images in the model observation
and logs are preserved. The prompt describes the reverse colour ordering.

A successful 200-update stereo alignment directly accepts a hover checkpoint.
Alternatively, manual alignment uses fresh centred assessments in two distinct down-camera frames. Front-view blue detections, map coordinates and memory alone do not.
Historical geometry can guide search; a weak estimate needs repeated consistent
positions, adequate baseline/support and bounded residual, carries an explicit
uncertainty, and never establishes completion. Near the drum, observation depth is approximately **0.2 m**, separate from the
1.05 m gate depth. The vehicle departs the drum at observation depth before
descending in a clear area for the return gate. Bounded down-view
feedback adjusts body right/left and forward/backward. The front image is first
and the down image second in the model request. Each decision records
`model_images` roles, byte counts and hashes, and `test_blue_camera_input.py` traces
the actual camera grab into two image parts in the constructed model request. No absent payload actuator is
simulated as a physical release or pickup; the implemented achievements are
navigation and overhead hover checkpoints.

## Separate gate-entry review

When the ordinary visual gate checks remain unsatisfied at a physically valid
entry pose, the vehicle holds and requests an independent classification:
`go`, `hold`, `adjust` or `reject`. Its prompt asks for a final concise evidence
summary, not a private reasoning trace. GO requires both visible boundaries, the
correct approach direction, a clear aligned opening, high stated certainty and
consistent normalized post centres. Stated certainty is not a calibrated
probability. Unknown, malformed, timed-out or contradictory classifications hold.

`gate_review.py` clones the routine backend configuration, enabling reasoning
only for the review. Online requests use `enable_thinking=true`,
`thinking_budget=512`, `max_tokens=2048`, no retry and a 120 s timeout. Separate
135 s review watchdog limits retain a bound without applying the fast routine
inference timer. Actual provider latency/budget behavior must be measured;
[SiliconFlow reasoning documentation](https://docs.siliconflow.cn/docs/userguide/capabilities/reasoning)
notes model-dependent reasoning-budget support.

A maximum of two reviews per gate leg is allowed. Admission also requires a
fresh valid pose, depth/heading/staging constraints, successful hold and less
than 12 cm position / 3° heading change while the model worked. The model may
replace missing visual entry evidence; it cannot bypass swept obstacle, depth,
fence, bounded-motion or post-crossing checks. Logs record the classification,
image hash/path, usage, latency, admission result and whether reasoning was
returned. Hidden reasoning content and credentials are not logged.

Two recorded-image probes using the actual service returned GO for a clear
opening (61.9 s) and HOLD for an unaligned starting view (82.9 s). Both returned
provider reasoning. These two samples demonstrate the wire path, not classifier
accuracy. In particular, the negative sample's semantic description was imperfect
while its hold decision was appropriate. Evidence files:
`llm_review_positive_probe.json` and `llm_review_negative_probe.json` under
`youlong/tmp/gate_evidence_20261021/`.

## Other fixes and verification

The turn validator now checks the latest reference action: a stale scan command
cannot rotate away after current imagery has recovered the opening. A short
missing frame preserves a recent good observation; scan headings are absolute.
The ROS snapshot source waits for a new frame of the requested camera, so a down
update cannot make a cached front frame appear new. ALIGN uses the same 15 cm
depth tolerance as CROSS.

The 20:50 trial physically passed the gate (78 slab samples, minimum conservative
clearance 7.54 cm) but later reported failure because the final successful
command reached the required exit line rather than the additional overshoot
target. Actual inertia carried the vehicle beyond both lines. Exit intent is now
latched for a successful command to the required exit line; measured stern
clearance and trajectory checks remain necessary. See `second_trial_audit.json`.

The final related suite before full-cycle live testing: 440 passed, 1 original
skip. It includes a complete synthetic closed loop through three gate traversals
and two down-view hover checkpoints, stale/contradictory review rejection,
physical-admission limits, camera-specific fresh frames, cleanup and geometric
passage tests. Live full-cycle validation is recorded separately; no simulated
closed-loop unit test is claimed as a real mission run.

The 0.2 m observation mode has a separate 0.18 m commanded-depth floor. Gate
and transit depth limits remain unchanged. An independent physical-mesh AABB
bound gives at least 6.85 cm full-body submergence at nominal 0.2 m depth for
independent roll/pitch bounded by 10 degrees. This is not a runtime guarantee
outside those bounds; see `shallow_body_clearance.json`. The old centre-depth
0.25 m surface heuristic is unsuitable for this newly requested shallow view;
auditing must use the physical body's projected surface clearance.


## 主模型视觉判断（2026-10-21）

主 agent 的 action JSON 现在包含 `perception`，直接解释实际前视／下视图片。
`gate` 给出同一前视中的门边界位置、开口通畅性及确定程度；`blue_drum`
给出下视中的桶中心、是否在上方及确定程度。主模型判断驱动对齐和悬停确认，
YOLO 为辅助信息：漏检不再阻止视觉确认，明确的负面视觉判断也不会被 YOLO 阳性覆盖。
主模型模式下，旧文中的“检测确认”指该模型视觉判断，无需 YOLO 框。

主机绑定实际发送图片的 SHA-256，重复图片不重复计数；未发送下视图无法提交
下视确认。推理超过 30 秒、期间移动超过 0.12 米或转动超过 3 度则拒绝其视觉证据。
两张不同图片确认后才能推进；位姿、深度、边界和碰撞约束继续由程序检查。
独立 reasoning 门审查作为困难情况的复核通路。

下视原始模拟相机在机身内部，会拍到自身；训练兼容场景现在使用独立的
`xunyun_down_clearance.scn`，将下视光心移至机身下方 z=0.23，并同步定位外参。
硬件及旧场景默认外参未改。诊断图 `down_at_0_2m.jpg` 显示完整蓝桶，但 YOLO
返回空列表；这正是主模型图像判断需要接管的情况。

ROS 主模型输入采用单目左图（前视第一张，下视第二张），避免左右拼接时的坐标混淆；
观测中的 `model_image_layout=single_left` 明确标注布局，独立门审查同步遵守该布局。
真实 Qwen3.5-9B 图像探针在 YOLO 零检测时识别到蓝桶、输出未居中；其中心估计仍有
可见误差，因此这只是视觉链路验证，不能据此宣称完整往返任务通过。


## 阶段预算恢复（2026-10-22）

阶段门禁先检查当前证据，再处理预算：达到预算的同一次观测若满足条件，正常进入下一阶段。
`mission.recovery.enabled=true`、`max_attempts_per_stage=2` 为当前蓝桶循环默认配置。
常规阶段每次恢复增加一个原始阶段预算；验证阶段每次增加 24 步，以容纳回头观察和航向恢复。不清零已执行步数。
对齐阶段切换扫描目标，蓝桶阶段切换搜索点，其他阶段继续当前安全路线。
`mission_guard` 输出 `stage_budget`、`recovery_attempt` 和 `recovery_events` 以便复盘。
恢复次数按每次穿门及每次蓝桶访问分别计数。

恢复不会增加穿门或悬停完成计数，也不会跳过缺少证据的阶段；真实穿门动作失败、
越出穿门走廊等仍然失败。恢复次数用尽才因阶段预算结束。
整项任务受总步数 400 和 2400 秒上限约束；启动参数和安全配置同时设置为 400，避免较小的安全上限将恢复预算截断。

另修复主模型模式的验证计帧：实际输入图片的身份与模型是否填写 gate 字段分开，
不同图片可以计帧，同一图片不能重复计数。早期计帧修复的原 22:01 日志回放在 seq=46 完成验证。当前实现进一步要求主模型明确判断门已不在前方，或通过下面的回头观察补充证据；未知不能当作门不存在。


## 分阶段 fallback 策略

- 触发条件：阶段步数耗尽，或连续 6 个已执行动作没有改善阶段目标。重复读取遥测不消耗次数。
- 恢复动作前必须 hold 成功；随后用新位姿和图像规划。阶段证据先于预算检查，最后一步满足条件仍能推进。
- 下潜：恢复目标深度；绕障／接近：尝试经过同一碰撞检查的局部侧移或小退让，再回到原路线，无合法路径则 hold。
- 对齐：恢复门法向航向、换扫描目标；第二次恢复可重取准备位姿。每次恢复最多额外获得一次独立推理门复核额度。
- 穿门：只在原已验证走廊中继续；实际穿门动作失败或走廊丢失仍停止。
- 验证：常规使用两张不同前视图中模型的明确“门不在前方”判断；若卡住，hold，移动到车尾出门且旋转包络无障碍的位置，分次转到后方，取得两张看到门边界的不同图像，再恢复原航向。到达坐标、重复图片或模型文字不能单独增加穿门计数。
- 回头的每一步都检查门线不确定性、旋转半径、水池和 flare 包络。没有旋转空间时不转；验证动作失败不宣称穿门成功。
- 蓝桶：短时丢失先停留重看，最多 4 步内利用最后图像给出的有界修正；之后恢复搜索。首次恢复扩大历史提示附近的搜索范围；第二次恢复丢弃反复无效的弱定位提示，搜索粗测区域。弱提示不能立即重新填回；新的强几何提示仍可作为搜索参考。
- 看见蓝桶但始终不能确认悬停时，尝试 0.12 m 的受检视点变化，重新获取图像；不会将“看见”当作“已居中”。
- 每个阶段／每次访问默认至多两次恢复；记录 trigger、strategy、new_limit、no_progress_steps 和必要的 waypoint，便于查明为何恢复及采取了什么动作。

回归包含三次穿门均强制触发回头验证、两次蓝桶悬停的完整受控闭环；这验证执行器状态与动作检查，不能替代在线视觉模型及真实仿真动力学的完整运行。


## 2026-10-22 最新运行诊断与绝对导航

检查 `2026-10-22T12-01-33_mission`：90 条决策，蓝桶阶段 27 条，
其中 26 条实际模型附件同时包含 front/down，首次阶段切换只有 front。
`images/00089_down.jpg` 是真实空底视（当时尚未到桶上方），不是相机未输入。
多次输出把前视中的桶填进 down-only 字段，随后重复等待；最终连续输出未能解析为 JSON（最后一轮缺少闭合括号），以 safe_hold 结束，未达到 400 步或 40 分钟上限。

现在 ROS 每轮都取前视左图和下视左图，不等蓝桶阶段才附下视；两张图片各有紧邻
的 CAMERA 标签。所有图片字节仍记录在 model_images 并送入同一次模型请求。
空下视应填写 visible=false，不能填写前视坐标，也不代表相机缺失。
启用 JSON object 输出模式；每次决策仍重试一次，跨决策连续格式失败默认最多
允许 4 轮 hold 后重新请求，不凭格式错误输出运动。网络故障仍 safe_hold。

验证回头使用 `look_at_point(frame=map, allow_behind=true)`，目标为测量前的门中心。
恢复航向同样 look_at_point 指向当前行进方向前方。仅在验证区、车尾完全出门且
完整旋转包络无障碍时准许该技能；普通 look_at_point 仍拒绝未明确允许的身后目标。
返回穿门的绝对目标会从内部旋转坐标还原到实际 map，不能直接发内部虚拟坐标。

找桶的较远搜索段使用 `travel_world(frame=map)`，每段最多 2.5 m；技能把 map 的
x/y/z 经 START 平移、旋转、深度原点变换成 **绝对 odom WTRAVEL**。先转向再走，
保留旋转包络、整段障碍路径、深度、池边及围栏检查。目标 z 是 0.2 m 观察深度，
不能把桶的三维定位深度当作车辆深度。到近处后继续使用短 body 修正与两帧下视确认。
WTRAVEL 的转向失败不会继续平移，转向和平移共享同一超时预算。

最新 seq=89 两张真实图片在线重放（同一 Qwen3.5-9B，JSON mode）一次即返回合法
travel_world 到已有位置提示 (24.053,1.189,0.2)，同时判断下视 visible=false。
结果：`youlong/tmp/latest_two_camera_probe.json`。这是离线图像重放，不代表完整任务成功。


## 12:27 蓝桶漏判复盘与修复（2026-10-22）

运行 `2026-10-22T12-27-21_mission` 使用旧提示版本 `.3-en`；记录 46 条蓝桶阶段
决策，46 条都附下视，其中 18 条视觉判断因推理期间位姿变化被拒绝。第 55、78、79
张实际下视已出现蓝桶（边缘裁切），模型仍多次输出 visible=false，继续搜索网格离开目标。
该 episode 的 meta 仍是 running，进程日志后来记录关闭；不能把它当作完成任务。

当前 `.5-en` 修复：

- 蓝桶阶段将实际 DOWN_LEFT 图像排在模型请求首位，仍提供 FRONT_LEFT 障碍参考。
  内部保存的图片数组继续是 front/down；日志另有 model_image_presentation_order，避免审计混淆。
- 历史动作和结果保留，旧的“下视空白”文字不再带入蓝桶视觉判断，防止旧结论覆盖新图像。
- visible=true 包含部分露出、被边缘裁切的桶；clipped、edge 描述裁切。
  只有悬停确认要求完整且居中；clipped=true 永远不能建立 overhead。
- world travel 或 body 修正后，拍照前 latch 当前位姿并等待短时稳定，原始新帧和位姿约束仍保留。
- travel_world 失败触发 hold、读取实际位姿、有限次重试，不能继续假定已到达或推进搜索点。
  第 87 步 timeout 在原逻辑中漏入此检查。
- 底层步进使用 wrap_deg(target_yaw-current_yaw)，防止 +179 到 -179 的几度修正被插值成近一整圈。
- 当新视觉将路线从 world travel 改为近距离 body 修正时，允许使用重新验证的 body 推荐动作，
  不再因为旧 world travel 与新 body 技能不同而无谓 hold。

现场第 79 帧真实双图在线重放现输出 visible=true、clipped=true、overhead=false，
最终受检动作 body dx=+0.14 m（当时 yaw≈90°，即向地图 +y 接近桶），不再继续网格搜索。
证据：`youlong/tmp/blue_partial_replay.json`、`youlong/tmp/blue_acquisition_diagnosis.json`。
重放只验证真实图像识别和动作接入，不代表全程在线仿真已通过。

### 精细场景首轮穿门失败修复（2026-10-22 13:24）

该轮两帧门柱确认成功，进入 cross，停止于 map x≈16m。穿门目标 0.8m
恰好等于池底余量计算结果（浮点为 0.7999999999999998），毫米取整后的
修正动作被 depth clearance 拒绝，连守卫自己的推荐动作也退化成 hold。
连续重设当前深度后实际深度偏离，最终触发 crossing corridor/depth/heading lost。
修复：深度边界容许 1mm 的动作量化误差；精细场景目标设为 0.78m，留出 2cm
额外余量；cross 命令深度误差从 0.10m 收紧到 0.04m，让偏浅的直行动作
及时替换为包含深度纠偏的推荐动作。未放宽实际穿门失败条件或取消池底余量。
回归覆盖该轮 4 个实际深度、边界舍入和真正越界；相关检查共 61 项通过。

### 同轮后续蓝桶搜索失败（2026-10-22 13:30）

该轮第一遍穿门成功，随后 blue_hover 一直停留在 map x≈18–19m，
没有驶向粗略蓝桶区 (24,-5)。底层 Z 轴到位容差 0.1m，可在 0.12–0.15m
就完成目标 0.2m 的动作；拍照前 STAY 随即重设为这个未到位位置，反复截断深度收敛。
此外，模型把直线泳道线/方形艇影报成居中的截断蓝桶，恢复次数最终耗尽。
修复：Z 轴到位精度改为 0.025m；成功位置动作后拍照等待收敛但不重设目标。
提示词明确区分弧形桶沿与直线泳道线、瓷砖、灯反射及方形艇影。
下视目标跟踪同时检查粗略已知目标范围加 2m 视野余量，或历史几何提示加 2m，
排除相机不可能看到的远处目标；范围判断只排除不可信视认，不提供到达证据。
对失败帧 24 和 43 的同模型在线回放均返回 visible=false；搜索由已检查的绝对导航继续。
Agent 与控制回归共 472 项通过、1 项跳过。新提示词版本 2026-10-22.6-en。

### 蓝桶视觉独立复核和阶段停滞修复

门前局部试跑 `2026-10-22T15-36-00_mission` 已执行穿门并到达实际蓝桶区，
但长任务上下文仍把艇影视作蓝桶，且后来把明显截边的桶误报为完整居中；
计数后还在 turn_to_return 反复 wait，最终恢复次数耗尽。
精细场景配置增加 `blue_review.enabled`：主决策报告蓝桶可见时，用同一 Qwen9B
对同一张下视图做独立短提示分类，隔离任务、建议动作、旧思考和精确位置信息。
只返回目标类别、可见几何、中心和裁切信息；不会生成动作。
阴影、泳道线和真实截断蓝桶三例在线对照均正确。每次复核限时 15s，无重试，
绑定图像哈希；失败/无效输出不提供正证据，主决策仍受新鲜位姿及路径检查约束。
精细场景设置 `require_full_drum_view: false`：桶较高、镜头距桶口较近，
0.2m 观察时桶沿可能裁切；仅独立视觉确认双侧桶沿足以支持中心测量，且高确定度、
中心两轴均在 ±0.12 内时，可接受部分裁切的居中证据。一般主决策不能自行放宽。
旧配置默认仍要求完整视图。掉头阶段不再接受重复 wait/hold 阻塞已通过的检查点，
恢复所需的 hold 仍优先，其他情况执行受限的 turn_body 建议。
