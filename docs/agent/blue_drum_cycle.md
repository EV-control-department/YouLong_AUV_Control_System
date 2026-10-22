# Blue-drum delivery and return cycle

The default `./start.sh --restart` entry now selects:

- Scene: `sauvc_2026_finals_training_appearance_3615778749.scn`.
- Profile: `blue_drum_cycle_profile.yaml`.
- Mission: `missions/rescue_blue_drum_cycle_en.txt`.
- Safety profile: `safety_limits_blue_drum_cycle.yaml` (200 decisions / 2400 s).
- Vision weights: `SAUVC_sim52.pt`; routine and review VLM: `Qwen/Qwen3.5-9B`.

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

Only fresh down-camera blue-drum detections centred in two distinct frames count
as a hover. Front-view blue detections, map coordinates and memory alone do not.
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
