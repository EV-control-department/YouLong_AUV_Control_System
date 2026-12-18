# Pixel pipeline + run-config audit (task-2)

Auditor: teammate `pixel-pipeline` (task `task-2`). Read-only audit of tracked sources; this
file is the only write.

Scope: **pixel space of `uv_perception` detections vs the intrinsics `position.py` assumes**,
**exact configuration of the failing run**, **class-id consistency**, and the **systematic
bbox-centre height bias on `world_z`**.

Out of scope here (owned by other audit tasks, cross-referenced only):
`docs/agent/vision_audit/cam_convention.md` (camera optical-frame / `optical_to_body` signs,
task-1) and `docs/agent/vision_audit/estimator_bugs.md` (degenerate triangulation, instance
explosion, task-3). This file states the pixel-space facts those two need.

All `file:line` are relative to `/home/origin/YouLong_AUV_Control_System` unless absolute.
Log line numbers refer to `youlong/tmp/cap_sim.log`; episode data to
`youlong/episodes/2026-10-21T16-06-10_mission/`.

---

## 0. Verdict table

| # | Question | Verdict | One-line evidence |
|---|---|---|---|
| 1 | Do `boxes.xyxy` land in the **original half-image pixel space** (front 1280×960, down 1920×1080) despite YOLO's `imgsz=640` letterbox? | **CONSISTENT** | ultralytics 8.4.21 maps boxes back with `scale_boxes(...orig_img.shape)` before `Results`; vision passes the raw half image and publishes `boxes.xyxy` unmodified (`vision.py:876,917-923`) |
| 2 | Any resize/decimation between camera and `Detection.pixel_x/pixel_y`? | **NONE** | sim path: `imgmsg_to_cv2` → `[:, :mid]` slice → model; no `cv2.resize` in `vision.py` (only V4L2 `VideoCapture` in real mode) |
| 3 | Is `CAM_PARAMS` (1280×960 / 1920×1080, hfov 57.19/87.19) the pixel space the detector actually reports? | **CONSISTENT** | scene renders 1280×960 / 1920×1080 (`xunyun_fixed.scn:318-347`); relay hstacks 2× (`camera_relay.py:123`); vision splits at `w//2` (`vision.py:777-787`); position derives same intrinsics (`position.py:201-209`) as Stonefish's own `CameraInfo` (`ROS2Interface.cpp:708,729-734`) |
| 4 | Does a pixel-space mismatch exist that could explain metre-scale localization error? | **NO** — not from the pixel/intrinsics stage | 1 px = 0.0447° (front) / 0.0454° (down) → 5 px box-centre jitter at 20 m = 7.8 cm. Measured bbox sizes match the 1280-px space within ~6% (a 2× mismatch would be 0.5×/2.1×) |
| 5 | Was the down camera enabled and running in the failing run? | **YES, running** | two subscriptions created (`vision.py:355-359`, default `ENABLE_DOWN_CAMERA=True` at `:47`); 13 310 `/perception/detection/down_left` messages received by `position` during the log; down detections *did* occur (sporadic class-6) |
| 6 | Why does `observation.camera_ok.down == false`? | **NOT a camera fault — hard-coded** | `agent_node.py:719-722` literally writes `'down': False`; only the front camera is ever snapshotted (`agent_node.py:726-740`) |
| 7 | Class ids consistent with the model / launch mapping? | **Model↔mapping CONSISTENT; two semantic collisions** | model names == launch JSON (`log:90`, checkpoint re-read); but `PIPE_CLASS_ID=3` / literal `class_id == 3` now means **gate_red_stick**, and `SAUVC_sim52.pt` is a **detect** model so the line-state branch is dead |
| 8 | Systematic `world_z` bias from using bbox centre? | **CONFIRMED, −0.15 … −0.80 m** (too shallow) | flares −0.40 m, orange flare −0.80 m, gate posts −0.50 m, drums −0.15 m (front) / −0.30 m (down); `position.py:709-711,731-733` publishes that point as `world_z` |

The dominant cause of the observed metre-scale errors is **not** in this stage — it is the
degenerate-ray estimator (task-3: objects published 0.39–4 m from the vehicle regardless of
true range; 610 tracked objects). This audit shows the pixel pipeline contributes ≈0 of that.

---

## 1. Exact configuration of the failing run

Sources: `youlong/tmp/cap_sim.log` (sim+perception, 16:05:29–16:26), `youlong/tmp/cap_agent.log`,
`youlong/tmp/cap_dashboard.log`, `youlong/episodes/2026-10-21T16-06-10_mission/{meta.json,decisions.jsonl}`.

| Item | Value | Evidence |
|---|---|---|
| Scenario | `sauvc_2026_finals_flare_center.scn` (includes `xunyun_fixed.scn`) | `cap_sim.log:46-47`; `cap_dashboard.log:1` |
| Sensor set | all 4 cameras declared; front 20 Hz, down 30 Hz | `xunyun_fixed.scn:318,325,335,342` |
| Mode | GPU headed, `sim_mode:=true` (rendered cameras only work in GPU mode; the exact `window_res`/`rendering_quality` args are **not recorded** in the log — recipe values in `run_sauvc_sim.sh:11-13`, not verified for this run) | `sim_bringup.py:102-109`; `cap_sim.log:44-47`; `stonefish_simulator` "Window created" (`cap_sim.log:28`) |
| Per-model | `workspace_auv/src/datas/SAUVC_sim52.pt` | `cap_sim.log:89` |
| Model task | **DetectionModel (detect)** — *not* segmentation | checkpoint re-read: `torch.load(...)['model']` type `DetectionModel`, `train_args.imgsz=640` |
| Model classes | `{0:blue_drump,1:blue_stick,2:gate_green_stick,3:gate_red_stick,4:red_drump,5:red_stick,6:yellow_flag,7:yellow_stick}` | checkpoint + `cap_sim.log:90` |
| Launch class mapping | identical JSON | `run_sauvc_sim.sh:16` → `sim_bringup.py:55-56,106-108` → `perception_launch.py:39-44,63-65` → `position.py:164-179`; applied, `cap_sim.log:20` |
| Detection confidence | 0.55 (module default; launch passes no `confidence`) | `vision.py:86`; `perception_launch.py:51-55` |
| Pipe/class-3 extras | `PIPE_CLASS_ID=3`, `PIPE_CONFIDENCE=0.7`, `MAX_RED_DRUMS=3` | `vision.py:66-68` |
| Cameras active | front **and** down (publishers exist for both) | `vision.py:355-359,402-411`; `cap_sim.log:93,111-113`; `vision.py:47` default, never overridden by any launch |
| Underwater pose during mission | start (0.7,0,0) z≈0 → end (20,2) z≈0.9; pitch ±5–9° | `cap_sim.log:129-131,1709`; `decisions.jsonl` pose |
| Agent | backend `online` Qwen/Qwen3.5-9B, `image_source:=ros`; safety limits depth ≤1.35 m / fence 24 m / step 3 m (matches `safety_limits_sauvc_finals.yaml`); flare-center profile inferred from the scenario (not logged) | `meta.json` (`backend`, `flags.image_source`), `cap_agent.log:5,10` |
| Episode | 45 decisions, 381 s (16:06:10→16:12:31), 44 skill calls, status `success` | `meta.json`; `decisions.jsonl` |

Run-hygiene caveats found (not pixel-space, but they pollute reproducibility):

* `cap_sim.log:84` — `vision` could not bind MJPEG port 8090 (`Address already in use`),
  so `go2rtc` was never started (`vision.py:337-339`). A **previous** stack was still alive:
  `youlong/tmp/flare_center_sim.log` was last written 16:05:25, four seconds before this launch
  (16:05:29); `cap_agent.log:8` also logs *"Publisher already registered for node name: 'agent'"*
  (a stale `agent` node). The image path used here is ROS (`image_source=ros`), so frames were
  not taken from the stale MJPEG server — but a duplicate `/perception/detection/*` publisher
  from a leftover `vision` node cannot be ruled out from the log. **Re-run on a clean graph
  before trusting absolute detection rates.**
* `save_dataset` was not enabled (`cap_sim.log` has no `Dataset saving enabled`), so no
  full-resolution sim frames were recorded by `vision`; the only pixels kept are the agent's
  prompt JPEGs (downscaled, next section).

---

## 2. Pixel space: verdict CONSISTENT

### 2.1 The chain, end to end

1. **Render resolution = scene `<specs>`.** `front_cam_{left,right}`: `resolution_x="1280"
   resolution_y="960" horizontal_fov="57.19"`; `down_cam_{left,right}`: `1920×1080`,
   `horizontal_fov="87.19"` (`xunyun_fixed.scn:318-330,332-347`). Stonefish_ros2 sizes the
   `sensor_msgs/Image` from `cam->getResolution(img->width, img->height)`
   (`workspace_sim/src/stonefish_ros2/src/stonefish_ros2/ROS2Interface.cpp:703-712`) and
   memcpy's the sensor's image buffer of exactly that height
   (`ROS2SimulationManager.cpp:831-836`). No rescale on the ROS side.
2. **Stitch = horizontal concatenation only.** `camera_relay` does
   `imgmsg_to_cv2(...) → np.hstack((left, right)) → cv2_to_imgmsg` (`camera_relay.py:115-127`,
   hstack at `:123`). Stitched → 2560×960 (front) / 3840×1080 (down); the relay's own test pins
   `stitched.width == 2 × per-eye` (`workspace_sim/src/uv_sim/test/test_camera_relay.py:73-92`).
3. **Vision splits the stitched image at `mid = w // 2`, in place.**
   `vision.py:777-787`: `left_img = cv_img[:, :mid]`, `right_img = cv_img[:, mid:]`.
   Undistortion is **skipped in sim** by an explicit guard
   (`ENABLE_UNDISTORT and not self._sim_mode and K is not None and D is not None`,
   `vision.py:782-787`) and calibration constants are empty anyway (`vision.py:80-84`,
   `_init_undistort` logs "sim_mode: Stonefish images are distortion-free" at `:603-605`).
   → the detector input is exactly the 1280×960 / 1920×1080 eye view, **no resize, no crop,
   no decimation** (verified: `vision.py` contains no `cv2.resize`; only V4L2 capture calls in
   real mode, `:373-383`).
4. **YOLO call** — `results = self._model(cv_img, conf=self._confidence, verbose=False)`
   (`vision.py:876`). **No `imgsz` argument** → ultralytics default `imgsz: 640`
   (`~/.local/lib/python3.12/site-packages/ultralytics/cfg/default.yaml:16`, ultralytics
   **8.4.21**). `predictor.pre_transform` letterboxes the half image
   (`engine/predictor.py:184-201`, `data/augment.py:1596-1650`): front gain
   `r = 640/max(960,1280) = 0.5` → 640×480 network input, no padding; down
   `r = 640/max(1080,1920) = 1/3` → 640×360 (+12 px top/bottom stride padding) → 640×384.
5. **Boxes are mapped back to the original half-image pixels before `Results` exists.**
   Both the detect and the segment predictors call
   `pred[:, :4] = ops.scale_boxes(img.shape[2:], pred[:, :4], orig_img.shape)`
   (`models/yolo/detect/predict.py:121`; `models/yolo/segment/predict.py:100,104`;
   `utils/ops.py:102-127` inverts gain and padding and clips to the original shape).
   `orig_img` is the *unmodified* half image that `vision.py` passed in.
   → `result.boxes.xyxy` is in **original half-image pixels** for any `imgsz`.
   `masks.xy` (when the model is a segmentation one) is likewise scaled to `orig_img.shape`.
6. **Vision publishes the box unchanged**: `x1,y1,x2,y2 = boxes.xyxy[i]`;
   `det.pixel_x=(x1+x2)/2`, `det.pixel_y=(y1+y2)/2` (`vision.py:917-923`); no other scaling
   before `pub_det[...].publish(det_array)` (`vision.py:798-807`). `Detection` fields are
   `float32` (`workspace_auv/src/uv_msgs/msg/Detection.msg`), i.e. <10⁻³ px quantisation at
   1920 px — negligible.
7. **Position reads the same numbers and uses intrinsics for that exact size**:
   `CAM_PARAMS` front 1280×960 / hfov 57.19°, down 1920×1080 / hfov 87.19°
   (`position.py:37-58`); `fx = width / (2·tan(hfov/2))`, `fy = fx`, `cx = width/2`,
   `cy = height/2` (`position.py:201-209`), then
   `v_cam = ((px-cx)/fx, (py-cy)/fy, 1)` (`position.py:436`).

### 2.2 Numeric cross-check of the intrinsics

| | front (per eye) | down (per eye) |
|---|---|---|
| width × height | 1280 × 960 | 1920 × 1080 |
| hfov (scene) | 57.19° | 87.19° |
| `fx = fy = W/(2 tan(hfov/2))` | **1174.087** | **1008.275** |
| vfov implied (`2·atan(H/2/fy)`) | 44.47° | 56.34° |
| `cx, cy` | 640, 480 | 960, 540 |
| °/px (angular pixel pitch) | 0.04468 | 0.04541 |

Stonefish_ros2 derives its **own** `CameraInfo` with the identical formula —
`cx = W/2`, `cy = H/2`, `fx = cx/tan(hfov/2)`, `fy = cy/((H/W)·tan(hfov/2)) = fx`
(`ROS2Interface.cpp:729-734`) — so `position.py`'s hard-coded geometry reproduces the
simulator's published intrinsics (square pixels, principal point at the image centre) exactly.
The scene comment also states `horizontal_fov` acts on width and vfov follows from the aspect
ratio (`xunyun_fixed.scn:332-334`). The same value is what the real-hardware table uses
(`workspace_auv/docs/perception.md:159-168`).

**Note (audit gap, not a bug):** `vision` never consumes the `/sim/*_cam/*/camera_info` topic
(only images are used), and in `sim_mode` it also never logs the received `cv_img.shape` — the
resolution read-back warning exists only in the V4L2 path (`vision.py:1100-1114`). A future
scene/relay resolution change would therefore silently change the bearing scale. Recommended:
relay `*_cam/{left,right}/camera_info` and use it instead of constants, or at least log the first
sim frame shape.

### 2.3 Empirical confirmation from the recorded run

**(a) Stitched front width is 2560.** The agent stored its prompt image via
`RosImageSource.snapshot('front')` (full stitched frame, no split —
`camera.py:431-446,452-455`) then `resize_jpeg(max_side_px=960)` (`agent_node.py:726-740`,
`camera.py:492-520`). The saved file
`youlong/episodes/2026-10-21T16-06-10_mission/images/00000_front.jpg` is **960×360** →
aspect 2.667 = 2560/960, so the received stitched image is 2560 wide, i.e. 1280 per eye.
(If the eye were 1920 the downscaled image would be 960×480.)

**(b) Detection bbox sizes match the 1280-px/57.19° space.** Using the recorded normalised
bboxes (`{camera: [{class, conf, bbox:[x1,y1,x2,y2]}]}`), the scene geometry
(`sauvc_2026_finals_flare_center.scn`) and the recorded pose, for the far red drums
(r=0.30 m → 0.60 m diameter, true range ≈ 23.4 m):

```
observed bbox width  = 30.7–33.3 px (0.024–0.026 × 1280; one 28.2 px outlier)
predicted under CAM_PARAMS = fx·0.60/23.4 = 30.1 px   → ratio 1.02–1.11 (outlier 0.94)
predicted if pixel space were half-size / double-size → ratio ≈ 0.53 / 2.1
```

Same objects' height: 0.30 m → predicted 15 px, observed 17.3 px (0.018 × 960). At the
AUV→gate range (≈15.3 m) the 1.0 m gate post predicted 82 px of 960 vs observed 76 px.
A 2×/0.5×/normalised-coordinate mistake is excluded by an order of magnitude. The ~2–15 %
excess is ordinary box slack/oblique silhouette, not a scale error.

**(c) Agent-side normalisation uses the half-image size, not the stitched size.**
`RosImageSource.image_sizes()` reports `(width, height)` for the pair and
`(width//2, height)` for `_left`/`_right` (`camera.py:421-429`); `agent_node` attaches it as
`state['image_size']` (`agent_node.py:899-901`); `observation._normalize_bbox` divides
`bbox_x` by `image_size[0]` (`observation.py:354-369`). For the channels `front_left` etc.
that divisor is **1280×960** — same space as `CAM_PARAMS`. This run used `image_source=ros`
(`meta.json`, `cap_agent.log:10`), so the size table existed; with the `mjpeg` source (no
`image_sizes()`) pixel bboxes would be **dropped** by the `0 ≤ v ≤ 1` test (`observation.py:365-367`)
rather than mis-normalised. Saved prompt images are **not** full resolution: they are
downscaled to ≤960 px long side by `resize_jpeg` before storage (`agent_node.py:730-731`),
while `vision._save_frame` would store the full 2560×960 stitched frame
(`vision.py:1039-1063`) — that path was disabled in this run.

### 2.4 What a real mismatch *would* look like (so the negative result is discriminating)

The recorded data shows none of these; the numbers bound the sensitivity if the chain is changed:

| Hypothesised mismatch | Consequence | Numbers |
|---|---|---|
| detections in normalised [0,1] consumed as pixels | every bbox collapses to ≈ one bearing | `atan((0.5−640)/1174) = −28.6°` independent of true bearing → error ≈ 28.6° + θ |
| stitched (0…2560) `pixel_x` with half-image intrinsics | left eye unchanged, **right eye shifted** | right-eye centre `px=1920` → `atan((1920−640)/1174) = +47.5°` instead of 0° |
| image downscaled 2× before detection (e.g. 640-wide assumed 1280) | bearing halves: `θ' = atan(0.5·tanθ)` | θ=10°→5.04° (err 4.96°), 20°→10.31° (err 9.69°), 28°→14.89° (err 13.1°) |
| 3× downscale | `θ' = atan(tanθ/3)` | 20° → 6.91° (err 13.1°) |
| correct pipeline (measured) | 1 original px = 0.0447° front / 0.0454° down (0.0223° = half pixel) | 5 px box-centre jitter at 20 m = **7.8 cm** lateral; at 24 m = 9.4 cm; 1 net px of the 640 letterbox = 2 orig px front / 3 down |

**Quantified conclusion:** with the observed ~9 Hz inference and default `imgsz=640`, pixel
noise/quantisation contributes centimetres at 20 m. It cannot produce the decimetre-to-metre
errors seen; those need the estimator defects (task-3) or a ray-direction convention error
(task-1), not this stage.

---

## 3. Down camera and `camera_ok.down = false`

### 3.1 The down camera was enabled and running

* `ENABLE_DOWN_CAMERA = True` (`vision.py:47`), declared as a parameter (`vision.py:269-271`)
  and **never passed by any launch**: grep shows only `vision.py` itself references it;
  `perception_launch.py` passes only `sim_mode/model_path/enable_gortc` (`:51-55`).
  In sim mode this creates `create_subscription(Image, '/auv/down_cam/stitched', ...)`
  (`vision.py:355-359`) and publishers `/perception/detection/{down_left,down_right}` +
  `/perception/line/{down_left,down_right}` (`vision.py:402-411`).
* `camera_relay` always relays/stitches both pairs (`camera_relay.py:94-100,115-127`).
* Runtime proof from `cap_sim.log`: `position` logged *"First detection msg from down_left: 0
  detections"* and the same for `down_right` (lines 93 and 112). By the end of the log
  `down_left=13 310`, `down_right=13 310` messages had arrived (line 1709) — a *higher* rate
  than front (10 154), consistent with the down sensor's 30 Hz vs front's 20 Hz
  (`xunyun_fixed.scn:318,335`). The down pipeline (Stonefish → relay → vision → DDS) was live.

### 3.2 Did down *detections* ever arrive?

Yes, but only sporadically, and never in a decision snapshot:

* Every one of the 45 `decisions.jsonl` records reports **`down_left: []`, `down_right: []`**
  (checked all records). `observation.detection_stamps` *does* carry fresh down stamps
  (e.g. seq 0: `down_left 1792569969.599`, ~0.5 s before the observation) — the messages were
  arriving; they simply contained no detections.
* `position`'s ray log shows **one** down-camera target ever: a class-6 `yellow_flag`
  accumulated down rays from t≈1792570015.7 (1 ray) → 30 rays by t≈1792570270; it created
  exactly one object, and the position is nonsense:
  `New object: yellow_flag (id=6) via down, pos=(2.63, -6.20, -5.78), dist=8.39m` (`cap_sim.log:349`)
  — z = −5.78 is *above the water surface* (NED z>0 is down), y = −6.2 is 5 m off-track.
  Out of 611 `ray_history` keys / 2 962 rays at end of log, down contributed 1 key / 30 rays.
* Why the agent saw 0 anyway: `_det_cb` keeps a **last-message-per-camera** cache
  (`agent_node.py:405-409`) and `_build_detections` serialises that cache. Down detections were
  isolated frames among ~10–12 msgs/s, so at each decision the last message was almost always
  the empty one. Nothing is accumulated, by design.
* The down camera mostly looks at bare pool floor: at 0.7–0.9 m altitude with hfov 87.19°
  over a 1.6 m deep pool the footprint is only ≈1.5×0.9 m, and the vehicle never passed
  directly over the drums (stopped at x≈19.3; drums at x=24). A "no detections in down" state
  is expected for this trajectory and is **not** evidence of a disabled camera.

### 3.3 `camera_ok` is hard-coded, not measured

`agent_node._snapshot_state()` writes

```python
state['camera_ok'] = {
    'front': bool(self._camera is not None and getattr(self._camera, 'name', 'none') != 'none'),
    'down': False,                      # <-- constant
}
```
(`workspace_auv/src/uv_agent/uv_agent/agent_node.py:719-722`). Only `front` is refreshed by
frame availability (`obs['camera_ok']['front'] = bool(images)`, `agent_node.py:905,923`).
`_grab_images` snapshots **only** `'front'` (`agent_node.py:726-740`); nothing ever fetches a
down image, so even if the down stream were perfect the observation could not say otherwise.
`observation._build_camera_ok` merely passes the mapping through (`observation.py:518-524`),
and the prompt text already tells the model "unavailable down camera does not invalidate an
available front camera" (`prompts.py:69`).

**Verdict:** `camera_ok.down=false` is a *constant of the agent's schema*, not a measurement of
the camera; the vision node did start, both cameras were subscribed, and down messages flowed.
If down imagery is meant to be usable, the agent needs a real down snapshot + `camera_ok.down`
derived from it (and the MJPEG/ROS source has to deliver a down frame).

---

## 4. Class-id consistency and its localization semantics

### 4.1 The id chain matches (verified against the model file, not just logs)

`SAUVC_sim52.pt` re-read directly: `DetectionModel`, `train_args.imgsz=640`, and
`names = {0:'blue_drump',1:'blue_stick',2:'gate_green_stick',3:'gate_red_stick',
4:'red_drump',5:'red_stick',6:'yellow_flag',7:'yellow_stick'}` — identical to the launch JSON
(`run_sauvc_sim.sh:16`) and to `cap_sim.log:90`. `vision` logs the loaded names and derives
`_red_drum_ids` from them (`vision.py:643-654`; log `cap_sim.log:91`:
`vision red_drump ids=[4], max per frame=3`), so the red-drum cardinality logic is
**mapping-independent and correct for this scene** (3 red drums).

`position` applies the same mapping through `class_names_json`
(`position.py:164-179`; log line 20) and, seeing `{'red_drump','gate_red_stick'}`, switches its
multi-instance set to `{4}` (`position.py:184-197`; log line 21).

**Fragility (not a fault of this run):** the launch default for `class_names_json` is `''`
(`perception_launch.py:40`), and `position` then silently falls back to the WUURC
`CLASS_NAMES` (`position.py:85-89`) with `MULTI_INSTANCE_CLASSES = {0,7,5}` (`:94`). In that
state class 4 (red drums) becomes single-instance — all three drums collapsed into one track —
class 7 becomes multi-instance, and every `_camera_preference` entry (`position.py:124-129`,
keyed by SAUVC names) stops matching. Only the run script's explicit JSON keeps this correct.
The env fallback `AUV_CLASS_NAMES_JSON` (`position.py:169`) is an alternative, not set here.

### 4.2 Collision: `PIPE_CLASS_ID = 3` means `gate_red_stick` in this run

`vision.py:66` says `PIPE_CLASS_ID = 3  # 实机模型: pipe=3` — that comment refers to the
**real-hardware/WUURC** model, where 3 is `pipe`. In this run the loaded model maps
**3 = gate_red_stick**. Two consequences:

1. **The line/pipe channel is now keyed to the gate's red post.** The literal
   `det.class_id == 3` (not the constant) appears in the mask/line-state branch
   (`vision.py:926`) and the annotated drawing (`:997,999`); `LineState.center_error`/
   `heading_error_deg`/`area_ratio` (`vision.py:938-986`) would be computed on the largest
   class-3 mask. For any downstream line-follower this makes the "line" channel a
   *red-gate-post bearing* channel, not a pipe/line channel. (The same collision is already
   documented for the default WUURC weights in `docs/agent/research/perception.md:240-262`;
   it was not yet stated for the SAUVC mapping.)
2. **The extra 0.7 confidence gate now applies to `gate_red_stick` only.** `if
   det.class_id == PIPE_CLASS_ID and det.confidence < PIPE_CONFIDENCE: continue`
   (`vision.py:915-916`) drops class-3 detections below 0.70 while all other classes go down
   to the global 0.55. This makes the gate asymmetric for localization: the **red** post
   needs 0.70 to reach `position`, the **green** post only 0.55. The recorded run is
   consistent with this censor: `gate_red_stick` confidences are `min 0.757, n=35` while
   `gate_green_stick` has `min 0.652` with 2 of 22 below 0.70 (`decisions.jsonl`, all
   channels). A missing red post removes exactly the detection needed to estimate the gate
   midpoint (`prompts.py:63` tells the LLM to use the midpoint of red+green posts).

### 4.3 The line-state path is **dead** with this model (detect, not segment)

`SAUVC_sim52.pt` is a `DetectionModel`; `Results.masks` is `None` for detect models. In
`_detect`, the polygon/line branch is guarded by
`if det.class_id == 3 and masks is not None and len(masks.xy) > i` (`vision.py:926`),
`masks = getattr(result, 'masks', None)` (`vision.py:889`). With `masks is None` the branch
never runs, `best_pipe_poly` stays `None`, and `line_state.detected` is never set
(`vision.py:864-867,981`) → `/perception/line/*` publishes `detected=false` forever.
So in this run the (already mis-keyed) line channel produced no usable state at all; task
layers that rely on it are silently inert. `docs/agent/research/perception.md:36` already notes
the *default* weights are detect-only; this run's SAUVC weights are detect-only too.

### 4.4 `MAX_RED_DRUMS` and camera preference

* `MAX_RED_DRUMS=3` cap is applied per frame per eye, before the confidence filter and only to
  ids in `_red_drum_ids` (`vision.py:895-904`); log shows 35 cap events
  (`red_drump detections 4 -> 3`) — i.e. occasional duplicate/over-count is real but rare.
* `position._camera_preference` routes `red_drump` to `down` (`position.py:124-129`), but the
  down channels never carried a drum detection in this run; drums were only seen by the front
  pair, so `_broadcast_objects` falls back to front entries (`position.py:687-693`). Bottom
  objects therefore get *front-view* hypotheses (bbox-centre height bias small in azimuth,
  large in elevation, see §5).

---

## 5. Systematic bbox-centre height bias on `world_z`

A `Detection` pixel is the **bbox centre** (`vision.py:922-923`), and `position` casts the ray
through that pixel (`v_cam = ((px−cx)/fx, (py−cy)/fy, 1)`, `position.py:436`) and publishes the
intersection's z verbatim as `obj.world_z` (multi-instance path `position.py:709-711`,
single-instance path `:731-733`; no class-specific height/geometry model anywhere). Hence the
reconstructed point is the *visible bbox centre*, never the object's base on the floor.

Scene truth for this run (`sauvc_2026_finals_flare_center.scn`, NED z = down, water surface 0,
pool floor **z = 1.60**, `:53-59`):

| object | scene geometry | bbox-centre world_z | base z | **world_z bias** |
|---|---|---|---|---|
| comm flare poles (red/yellow/blue) `:199-268` | r=0.008 m, h=0.80, centre z=1.20 → spans 0.80…1.60 | 1.20 | 1.60 | **0.40 m too shallow** |
| orange flare body `:135-161` | 0.02×0.15×1.50, centre z=0.80 → spans 0.05…1.55 (weight at 1.55) | 0.80 | ≈1.55–1.60 | **0.80 m too shallow** |
| nav-gate posts `:114-131` | 0.08×0.08×1.00, centre z=1.10 → spans 0.60…1.60 | 1.10 | 1.60 | **0.50 m too shallow** |
| red/blue drums `:172-195` | r=0.30, h=0.30, centre z=1.45 → spans 1.30…1.60 | 1.45 (front/side view) | 1.60 | **0.15 m too shallow** |
| drums, down camera (top view) | visible surface is the lid at z=1.30 | 1.30 | 1.60 | **0.30 m too shallow** |

Notes:

* The bias is a *z offset*, not an x/y error: for a thin vertical pole the ray through the bbox
  centre still passes (nearly) through the pole axis, so the horizontal fix is preserved while
  z is raised to the visible-centre height. It is therefore class-dependent and deterministic
  (not noise), and no consumer can remove it after the fact because the class is known but the
  object's base is not.
* It is *view-dependent* and worse when the bbox is clipped: if a pole is cut by the image
  border or occluded by a weight/flare base, the bbox centre moves, moving `world_z` further.
  Front camera + pitch ±5–9° sees poles partially; this run's `yellow_stick` bbox y-extent
  0.584…0.977 (i.e. clipped near the bottom of frame at some steps) is an example.
* Angular size of a 0.40 m bias at range: 11.3° at 2 m, 5.7° at 4 m, 2.9° at 8 m, 1.4° at
  16 m, 0.95° at 24 m. So at the inspection distance (a few m) the bias is many degrees of
  elevation while the azimuth is preserved — a consumer that compares z with a floor-aware
  expectation will read exactly this offset.
* **In this run the bias is masked by the estimator failure**: published `world_z − AUV z`
  across 76 object sightings has median **+0.05 m** (p10 −0.18, p90 +0.13) — i.e. objects are
  reported essentially at the vehicle's own depth, not at 0.4–1.6 m below it. The 0.15–0.80 m
  table above is the systematic offset that remains *once depth is fixed*; it is not the cause
  of the current metre-scale errors.

---

## 6. Recommendations (no source edits made)

1. **Pixel space needs no fix** — keep the split-before-inference and the `hfov`-derived
   intrinsics, but make the assumption *checked*: relay and consume `/sim/*_cam/*/camera_info`
   (its formula is identical, `ROS2Interface.cpp:729-734`), or log the first sim frame shape
   and warn when `w//2` != `CAM_PARAMS[cam]['width']` (currently only the V4L2 path has that
   guard, `vision.py:1100-1114`).
2. **Stop keying the pipe/line path to class 3 blindly**: `PIPE_CLASS_ID` is a
   model-dependent constant; with the SAUVC model 3 = `gate_red_stick`. Either pass the pipe id
   / disable line state via a parameter, or detect the model's task first (this model is
   `detect`, so the mask branch can never fire). Also decide whether the 0.7 confidence gate
   should apply to `gate_red_stick` (it currently biases red vs green gate posts).
3. **`world_z` semantics**: publish the bbox-centre point but state the class height offset
   (or project the point onto the pool-bottom plane / a known object height in `position`).
   Until then, consumers must not read `world_z` as "object base depth".
4. **Agent camera status**: replace the hard-coded `'down': False` with a real down
   snapshot/health flag (`agent_node.py:719-722,726-740`); otherwise the observation can never
   say the down camera works, whatever the vision node does.
5. **Run hygiene**: the failing run had a stale previous stack (MJPEG port 8090 occupied —
   `cap_sim.log:84`; duplicate `'agent'` node name — `cap_agent.log:8`; previous
   `flare_center_sim.log` written 4 s before launch). Re-verify on a clean graph; consider
   `save_dataset:=true` for a full-resolution 2560×960 recording to make future pixel audits
   data-driven instead of aspect-ratio inference.

---

## Appendix — evidence commands (reproducible)

```bash
# camera specs / scene truth
grep -n -A6 'type="camera"' workspace_sim/src/stonefish_ros2/Data/xunyun_fixed.scn
sed -n '53,59p;114,131p;135,161p;172,195p;199,268p' \
    workspace_sim/src/stonefish_ros2/Data/sauvc_2026_finals_flare_center.scn
# run config
grep -a -n -E 'Scenario parser: Loading|YOLO model loaded|YOLO classes|red_drump ids|Vision node started|First detection msg|class mapping override|multi-instance' youlong/tmp/cap_sim.log
grep -a -n 'Address already in use' youlong/tmp/cap_sim.log          # stale stack
python3 -c "import json;m=json.load(open('youlong/episodes/2026-10-21T16-06-10_mission/meta.json'));print(m['flags'],m['backend'])"
# model class table independent of logs
python3 -c "import torch;ck=torch.load('workspace_auv/src/datas/SAUVC_sim52.pt',map_location='cpu',weights_only=False);print(type(ck['model']).__name__, ck['model'].names, ck['train_args']['imgsz'])"
# per-class confidence censor check (class-3 0.7 gate)
python3 - <<'PY'
import json, collections, statistics
recs=[json.loads(l) for l in open('youlong/episodes/2026-10-21T16-06-10_mission/decisions.jsonl')]
c=collections.defaultdict(list)
for r in recs:
    for cam,dets in (r['observation'].get('detections') or {}).items():
        for d in dets: c[d['class']].append(d['conf'])
for k,v in sorted(c.items()): print(k, len(v), min(v), statistics.median(v))
PY
# ultralytics letterbox/scale-back proof (installed version 8.4.21)
sed -n '121p' ~/.local/lib/python3.12/site-packages/ultralytics/models/yolo/detect/predict.py
sed -n '102,127p' ~/.local/lib/python3.12/site-packages/ultralytics/utils/ops.py
```
