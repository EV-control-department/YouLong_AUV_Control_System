# Camera optical frame audit — Stonefish renderer ↔ scene rpy ↔ `position.py`

**Task**: task-1 (repo `/home/origin/YouLong_AUV_Control_System`, ROS 2 Jazzy AUV).
**Scope**: establish the *authoritative* sim camera optical frame and check `position.py`'s
hard-coded `optical_to_body` against it. **No tracked source file was modified**; this file is the
only write target.
**Run data used**: `youlong/episodes/2026-10-21T16-06-10_mission/` (45 decision lines), scenario
`workspace_sim/src/stonefish_ros2/Data/sauvc_2026_finals_flare_center.scn`.

---

## 0. Verdict (TL;DR)

| Camera pair | scene `<origin rpy>` (rad) | scene-derived `optical_to_body` (= `R_b_c`) | `position.py` value | verdict |
|---|---|---|---|---|
| **front_left / front_right** | `1.5708 0 1.5708` | `[[0,0,1],[1,0,0],[0,1,0]]` | `[[0,0,1],[-1,0,0],[0,-1,0]]` | **WRONG — exactly a 180° roll about the optical axis** (`P = R_b_c @ Rz(π) = Rx(π) @ R_b_c`) |
| **down_left / down_right** | `0 0 1.5708` | `[[0,-1,0],[1,0,0],[0,0,1]]` | `[[0,-1,0],[1,0,0],[0,0,1]]` | **CORRECT** (exact match) |

1. The image published by `stonefish_ros2` is a **true optical-convention image**:
   `u` (increasing right) = sensor **+X**, `v` (increasing down) = sensor **+Y**,
   optical axis = sensor **+Z**. It is *not* flipped (§1).
2. Because of (1) the Stonefish sensor frame **is** the optical frame, so
   `optical_to_body` must be exactly the scene rotation `R_b_c = Rz(yaw)Ry(pitch)Rx(roll)` (§2).
3. Front is a 180° roll of that: it makes `position.py` interpret every front detection as the
   pixel `(1-u, 1-v)` — ray-cast left instead of right and up instead of down. Down is right.
4. Measured on 193 matched `front_left` detections from the failing run, the upright hypothesis
   gives a **4.1 px median** residual on the clean subset, while the 180°-rotated hypothesis
   (the one `position.py`'s front matrix encodes) gives **~396 px** (§4).

---

## 1. Engine: which sensor axes are the image axes, and is the published image flipped?

### 1.1 Sensor frame (`/home/origin/stonefish`)

`Library/src/sensors/vision/Camera.cpp:72-78`:

```cpp
void Camera::UpdateTransform()
{
    Transform cameraTransform = getSensorFrame();
    Vector3 eyePosition = cameraTransform.getOrigin(); //O
    Vector3 direction = cameraTransform.getBasis().getColumn(2); //Z
    Vector3 cameraUp = -cameraTransform.getBasis().getColumn(1); //-Y
    SetupCamera(eyePosition, direction, cameraUp);
}
```

So the sensor frame is: **+Z = view direction**, **−Y = image up** (therefore **+Y = image down**),
**+X = image right**. `Library/src/sensors/vision/ColorCamera.cpp:80` confirms the same defaults
(`dir=(0,0,1)`, `up=(0,-1,0)`).

With `view = glm::lookAt(eye, eye+dir, up)` (`Library/src/graphics/OpenGLRealCamera.cpp:159-162`):
`right = cross(dir, up) = cross(+Z, −Y) = +X`, `up = cross(right, dir) = X×Z = −Y`. Same result.

### 1.2 The download path applies a vertical flip

`Library/src/graphics/OpenGLRealCamera.cpp:169-191` (`DrawLDR`):

```cpp
OpenGLCamera::DrawLDR(cameraFBO, updated);
...
glDrawBuffer(GL_COLOR_ATTACHMENT1);
OpenGLState::BindTexture(TEX_POSTPROCESS1, GL_TEXTURE_2D, cameraColorTex[0]);
flipShader->Use();
flipShader->SetUniform("texSource", TEX_POSTPROCESS1);
... DrawSAQ();
...
OpenGLState::BindTexture(TEX_POSTPROCESS1, GL_TEXTURE_2D, cameraColorTex[1]);
glBindBuffer(GL_PIXEL_PACK_BUFFER, cameraPBO);
glGetTexImage(GL_TEXTURE_2D, 0, GL_RGB, GL_UNSIGNED_BYTE, NULL);
...
newData = true;
```

`Library/shaders/verticalFlip.frag:26-29`:

```glsl
void main(void)
{
    fragColor = texture(texSource, vec2(texcoord.x, 1.0-texcoord.y));
}
```

The flip exists to undo GL's bottom-up row order (`gl_FragCoord`/framebuffer y=0 is the bottom of
the view). Result: **row 0 of the downloaded buffer is the top of the view**, i.e. the direction
`−Y_sensor`. Then `OpenGLRealCamera.cpp:133-157` maps the PBO and hands it to
`ColorCamera::NewDataReady` (`ColorCamera.cpp:101-110`), and `ROS2SimulationManager.cpp:831-845`
does `memcpy(img->data.data(), cam->getImageDataPointer(), …)` into the ROS image with **no
further flip**. (There is no `PublishCamera` in this checkout's `ROS2Interface.cpp`; the color
camera publisher is `ROS2SimulationManager::ColorCameraImageReady`.)

### 1.3 Conclusion for item 1

`v` increasing (down the image) = **+Y_sensor**; `u` increasing (right) = **+X_sensor**; forward =
+Z_sensor. That is the standard optical/OpenCV convention, and it **coincides with the Stonefish
sensor frame** — there is no extra optical rotation to apply. The flip in `DrawLDR` is *required*
for this; without it the image would be `v`-flipped (upward), i.e. empirical hypothesis **H4**.
H4 measured 64-69 px median and loses to upright (§4), so the flip is demonstrably in effect.

---

## 2. Scene → `R_b_c`, vs `position.py`

### 2.1 Scene values

`workspace_sim/src/stonefish_ros2/Data/xunyun_fixed.scn:318-346`:

| sensor | line | `<origin rpy>` (rad) | `<origin xyz>` (m) | specs |
|---|---|---|---|---|
| `front_cam_left` | 318-324 | `1.5708 0 1.5708` | `0.23 -0.05 0.076` | 1280×960, hfov 57.19 |
| `front_cam_right` | 325-332 | `1.5708 0 1.5708` | `0.23 0.05 0.076` | 1280×960, hfov 57.19 |
| `down_cam_left` | 335-341 | `0 0 1.5708` | `-0.13 -0.05 0.0645` | 1920×1080, hfov 87.19 |
| `down_cam_right` | 342-348 | `0 0 1.5708` | `-0.13 0.05 0.0645` | 1920×1080, hfov 87.19 |

Stonefish composes `<origin rpy>` as `R = Rz(yaw)·Ry(pitch)·Rx(roll)` with **rpy in radians**
(Rozumienie: `docs/frames/extrinsics_reference.md` §3.1; code `uv_sim.geometry.euler_rpy_to_matrix`
/ `workspace_sim/tools/derive_extrinsics.py`). Since the sensor frame *is* the optical frame (§1),
`R_b_c = R_b_s = Rz(yaw)Ry(pitch)Rx(roll)`.

Exact (from `derive_extrinsics.derive(...)`, values rounded; the `±4e-6` terms come from the scene
writing `1.5708` instead of π/2):

```text
front: T_b_c rotation = [[-4e-06,  4e-06, 1.0],
                         [ 1.0,    0.0,   4e-06],
                         [ 0.0,    1.0,  -4e-06]]      ≈ [[0,0,1],[1,0,0],[0,1,0]]
       T_c_b rotation = [[-4e-06,  1.0,   0.0],
                         [ 4e-06,  0.0,   1.0],
                         [ 1.0,    4e-06,-4e-06]]      ≈ [[0,1,0],[0,0,1],[1,0,0]]

down:  T_b_down_cam_left rotation ≈ [[0,-1,0],[1,0,0],[0,0,1]]
```

Physical meaning of the front matrix (columns = camera axes in the body frame):
camera +X (right) = body **+Y** (starboard), camera +Y (down) = body **+Z** (down), camera +Z
(forward) = body **+X** (forward). Exactly what a forward-looking, upright camera should be.

### 2.2 `position.py` values

`workspace_auv/src/uv_perception/uv_perception/position.py:37-58` (`CAM_PARAMS`); the matrix is used
at line 440 as `v_body = optical_to_body @ v_cam`, i.e. it must be the camera→body rotation
`R_b_c`:

```python
'front_left'/'front_right': 'optical_to_body': np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])
'down_left'/'down_right'  : 'optical_to_body': np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
```

Offsets are correct (`front ∓0.05`, `down ∓0.05`, same xyz as the scene).

### 2.3 Comparison

```text
P_front = [[0,0,1],[-1,0,0],[0,-1,0]]
R_b_c   = [[0,0,1],[ 1,0,0],[ 0, 1,0]]   (scene)
P_front == R_b_c @ Rz(pi)   -> True      (also == Rx(pi) @ R_b_c)
P_front == R_b_c            -> False
P_down  == R_b_c_down       -> True      (exact)
```

So **front is `R_b_c` composed with a 180° rotation about the optical axis**: image-space it is
`(u, v) → (1-u, 1-v)`. In physical terms it would be the correct matrix for a camera mounted with
`rpy = (-1.5708, 0, -1.5708)` (image right = port, image down = up), which is *not* what the scene
nor the engine says. Down is correct.

Consequence for a detection at pixel `(u,v)` (with `x=(u-cx)/fx`, `y=(v-cy)/fy`):
`P_front @ (x,y,1) = R_b_c @ (−x,−y,1)` — the ray of the **180°-rotated pixel**. For the step-0
`blue_drump` detection (`u=0.646`, `v=0.6725`, range 22.9 m, see §4.4) the true bearing is
`9.05°` right / `8.03°` down of the optical axis; `position.py` turns it into `9.05°` **left** /
`8.03°` **up**, a ~18° azimuth error ⇒ ~7.3 m lateral miss at 23 m. All else equal, this alone
explains "3D localization far worse than expected" for `front_left`/`front_right`.

---

## 3. Do the docs/tests actually derive the front matrix, or pin literals?

**Both exist — and they contradict each other, but no test compares them.** That is why the suite
stays green.

### 3.1 `docs/frames/frame_convention.md` §7 (lines 161-181)

```markdown
| 前视左右 | `[[0,0,1], [-1,0,0], [0,-1,0]]` | 光轴 +z → 机体 +x（前） |
| 下视左右 | `[[0,-1,0], [1,0,0], [0,0,1]]` | 光轴 +z → 机体 +z（下） |
...
（列向量含义：前视下 光学 x(右)→机体 +z、光学 y(下)→机体 -x、光学 z(前)→机体 +y；
两套矩阵都由 `<origin rpy>` 严格导出，`test_frames_geometry.py` 对 `R_b_c` 与 `R_c_b`
都做了断言。）
```

The front row copies `position.py` verbatim and the claim "两套矩阵都由 `<origin rpy>` 严格导出"
is **false for the front row** (a strict derivation gives `[[0,0,1],[1,0,0],[0,1,0]]`). The
parenthetical is also internally inconsistent with its own displayed matrix (it describes
`光学 z(前)→机体 +y`, i.e. a camera pointing starboard). The same wrong matrix is copied into
`docs/agent/research/perception.md:338-343` with the claim "与源码一致".

### 3.2 `workspace_sim/src/uv_sim/test/test_frames_geometry.py` — two disjoint tests

a) **This one really derives** from the scene and asserts the *correct* matrix
(lines 229-259): `derive_extrinsics.derive(...)` → `T_b_c`:

```python
assert np.allclose(
    body_to_camera[:3, :3],
    [[0.0, 0.0, 1.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]],   # <- scene-derived, correct
    atol=1e-5,
)
...
assert np.allclose(
    camera_to_body[:3, :3],
    [[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]],   # <- transpose, correct
    atol=1e-5,
)
```

…but its docstring claims something else (lines 233-237): "This equals the transpose of
`position.py`'s `optical_to_body`, i.e. `R_c_b` -- i.e. the same matrix AQUA-SLAM's `Tbc` rotation
block and `position.py` both carry", and even describes "body +y -> optical −x" (the 180°-rolled
variant). **The assertion is right; the prose is wrong.** The down counterpart (lines 262-274)
derives and asserts the correct down matrix.

b) **This one only pins literal strings** (lines 328-348) — it never derives anything:

```python
def test_position_py_optical_matrices_still_match_the_documented_convention() -> None:
    """... The front pair uses ``[[0,-1,0],[1,0,0],[0,0,1]]`` as ``optical_to_body``
    (the transpose of ``R_c_b``), the down pair uses the yaw-90 variant. ..."""
    source = (REPO_ROOT / ... / "position.py").read_text(encoding="utf-8")
    assert "np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]])" in source, (...)   # WRONG literal
    assert "np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])" in source, (...)
```

This is a tautology against the *documented wrong* value (and its docstring even names yet a third
matrix, `[[0,-1,0],[1,0,0],[0,0,1]]`). It is what keeps the error from ever being noticed.

c) `test_extrinsics_doc_matches_the_scene` (lines 301-326) compares the **machine-readable YAML
block** of `extrinsics_reference.md` (xyz/rpy only) with the scene — it does **not** contain any
`optical_to_body`/`R_b_c` rotation matrix, so it cannot catch this. `derive_extrinsics.py --check`
is green for the same reason.

### 3.3 Test-run evidence

```bash
$ source /opt/ros/jazzy/setup.bash
$ source workspace_auv/install/setup.bash && source workspace_sim/install/setup.bash
$ python3 -m pytest workspace_sim/src/uv_sim/test/test_frames_geometry.py -q
.......................                                                  [100%]
23 passed in 0.48s
```

Without sourcing the workspaces: `22 passed, 1 failed` — only
`test_dvl_lever_arm_tool_reads_the_extrinsics_file` fails with
`ModuleNotFoundError: No module named 'uv_msgs.action'` (ROS environment), unrelated.

**Verdict for item 3**: the *scene-derived* assertions (a) are correct and encode the matrix the
code should use; the *literal-pinning* assertion (b) locks in the wrong front matrix; the docs §7
table repeats the wrong one. Nothing derives `position.py`'s front matrix from the scene, despite
the docs claiming so.

---

## 4. Empirical proof from the recorded run

### 4.1 What was recorded and how it maps to pixels

* `youlong/episodes/2026-10-21T16-06-10_mission/decisions.jsonl` — 45 JSON lines; each
  `observation` has `pose` (`x,y,z` m odom + `roll,pitch,yaw` **deg** + `origin:[x,y,z,yaw]`),
  `detections.front_left/…` (`class`, `class_id`, `conf`, `bbox:[x1,y1,x2,y2]` normalized 0..1),
  `detection_stamps`, `camera_ok`, `t`.
* Map frame = scene world frame: `map = origin + Rz(origin_yaw)·odom`, `yaw_map = origin_yaw+yaw_odom`
  (run origin `[0.69, 0, 0.039, -0.0]` ≈ scene `<include>` `robot_position="0.70 0.0 0.0"` at
  `sauvc_2026_finals_flare_center.scn:290-294`; the scene is NED, pool bottom z=1.6, robot starts at
  the water surface).
* Bboxes are **half-image pixels** (front 1280×960): `camera_relay.py:115-124` hstacks
  (`np.hstack((left_array, right_array))`, left first), `vision.py:778-807` splits
  `mid = w // 2`, `left_img = cv_img[:, :mid]` and runs YOLO on that half,
  `vision.py:918-923` publishes `bbox_*`/`pixel_*` in that half's pixels, and the agent normalizes
  with `camera.image_sizes` `= (w//2, h)` per side (`camera.py:421-429`, `observation.py:354-370`).
  Run flags: `meta.json` `"image_source": "ros"`.
* Intrinsics (as in `position.py`): `fx = fy = 1280 / (2·tan(57.19°/2)) = 1174.09 px`,
  `cx,cy = 640,480`. (Stonefish derives `fy` from `fovy = 2·atan(h/w·tan(fovx/2))`, which yields
  square pixels: `fy = fx`.)
* Front-left eye at body `(0.23, −0.05, 0.076)`; `R_b_c` from the scene (§2), i.e. the *upright*
  model. Projection: `p_cam = R_w_c^T·(p_gt − p_eye_w)`,
  `u = cx + fx·X_cam/Z_cam`, `v = cy + fy·Y_cam/Z_cam`.

### 4.2 Ground truth (static objects parseable from the scenario)

`sauvc_2026_finals_flare_center.scn` `<static>` blocks (world NED):

| detection class | scene object (line) | world xyz (m) | reference point used |
|---|---|---|---|
| `gate_red_stick` | `NavGateLeftRed` (114-119) | `16.0 1.250 1.1` | post centre (1 m post at z 0.6–1.6) |
| `gate_green_stick` | `NavGateRightGreen` (120-125) | `16.0 2.750 1.1` | post centre |
| `blue_drump` | `DrumBlue` (172-177) | `24.0 3.6 1.45` | drum centre (r=0.3, h=0.3) |
| `red_drump` | `DrumRed1/2/3` (178-196) | `24.0 1.2 / -1.2 / -3.6 1.45` | drum centre |
| `blue_stick` | `CommFlareBlue` (249-256) | `10.5 0 1.2` | pole centre |
| `yellow_stick` | `CommFlareBlueow` (look=yellow) (237-243) | `11.5 0 1.2` | pole centre |
| `red_stick` | `CommFlareRed` (205-212) | `13.0 0 1.2` | pole centre |

(`orange_flare` / `OrangeFlareBody` (142-148) `6 0 0.8` was only used to identify one
misclassification, see §4.5.)

### 4.3 Hypotheses and matching

Recorded bbox centre `(u_rec, v_rec)`; predicted upright projection `(u_pred, v_pred)`.
`H1 = (u,v)`; `H2 = (1-u, 1-v)` (180° rotated — **exactly what `position.py`'s front matrix
encodes**); `H3 = (1-u, v)` (horizontal mirror); `H4 = (u, 1-v)` (vertical flip, = what the engine
would output without `verticalFlip.frag`). Residual = `hypot((u'-u_rec)·1280, (v'-v_rec)·960)` px.
`H2` is also verified directly: the matrix test `P_front == R_b_c @ Rz(π)` is `True` (§2.3).

Matching: for classes with a single GT instance the pairing is unambiguous; for `red_drump`
(3 instances) each hypothesis picks its nearest candidate (*generous* to H2-H4, since they may
relabel the three drums). Only detections whose GT candidate projects into the image are used.
`front_right` done identically with offset `(0.23, +0.05, 0.076)` as a cross-check.

### 4.4 Residuals (front_left, 193 matches over the 45 steps)

`clean` = the detection frame is time-aligned with the pose (`obs.t − detection_stamps ≤ 0.5 s`)
and the object is not at contact range (`Z_cam ≥ 2 m`) — see §4.5 for why. `assignment-free` = only
classes with exactly one GT instance.

| hypothesis | N | median | mean | p90 | fraction <20 px |
|---|---|---|---|---|---|
| **H1 upright** (all) | 193 | **8.5 px** | 40.4 px | 97.0 px | 0.69 |
| H2 180° rotated (`position.py` front) | 193 | 410.8 px | 443.4 px | 983.5 px | 0.02 |
| H3 horizontal mirror | 193 | 391.6 px | 420.8 px | 977.3 px | 0.06 |
| H4 vertical flip | 193 | 68.3 px | 100.2 px | 225.0 px | 0.09 |
| **H1** (assignment-free) | 85 | **9.4 px** | 48.2 px | 108.4 px | 0.65 |
| H2 (assignment-free) | 85 | 666.7 px | 715.8 px | 1068.8 px | 0.00 |
| H3 (assignment-free) | 85 | 672.9 px | 702.5 px | 1065.8 px | 0.00 |
| H4 (assignment-free) | 85 | 63.9 px | 106.5 px | 286.5 px | 0.11 |
| **H1 clean (det_age ≤0.5 s, Z≥2 m)** | 116 | **4.1 px** | 8.9 px | 18.1 px | **0.93** |
| H2 clean | 116 | 395.7 px | 436.4 px | 1040.4 px | 0.03 |
| H3 clean | 116 | 383.1 px | 405.8 px | 1029.1 px | 0.09 |
| H4 clean | 116 | 68.8 px | 93.6 px | 216.2 px | 0.09 |
| **H1 clean + assignment-free** | 47 | **5.3 px** | 10.0 px | 15.7 px | **0.94** |
| H2 clean + assignment-free | 47 | 709.2 px | 752.2 px | 1070.9 px | 0.00 |
| H3 clean + assignment-free | 47 | 703.4 px | 736.4 px | 1063.9 px | 0.00 |
| H4 clean + assignment-free | 47 | 63.3 px | 99.8 px | 226.5 px | 0.11 |

Component split (all 193, median of `|Δu|`/`|Δv|` in px): H1 `1.5 / 7.5`; H2 `388.4 / 68.1`;
H3 `388.4 / 7.5`; H4 `1.5 / 68.1`. The mirror axis is the decisive one: H1 and H4 both have the
correct `u` (median `|Δu|` 1.5 px), H2/H3 are off by ~390 px in `u`; among the `u`-correct
hypotheses only H1 also gets `v` right (7.5 px vs 68.1 px).

`front_right` (195 matches, same method, body offset `+0.05`): **H1 median 7.6 px**, H2 396.6,
H3 382.4, H4 74.3 (clean subset H1 5.3 px, n=117). Both eyes agree.

### 4.5 Sample rows (step 0; robot map pose ≈ (0.69, 0, 0.04), yaw 0°, pitch +4.68°)

| class | range | recorded (u,v) | H1 prediction | H1 residual | H2 / H3 / H4 |
|---|---|---|---|---|---|
| red_drump (y=-3.6) | 22.9 m | (0.3575, 0.6720) | (0.3577, 0.6727) | **0.7 px** | 351 / 118 / 331 |
| red_drump (y=+1.2) | 22.9 m | (0.4540, 0.6720) | (0.4539, 0.6727) | **0.7 px** | 331 / 5* / 331 |
| red_drump (y=-1.2) | 22.9 m | (0.5500, 0.6725) | (0.5501, 0.6727) | **0.2 px** | 331 / 5* / 331 |
| blue_drump | 22.9 m | (0.6460, 0.6725) | (0.6463, 0.6727) | **0.4 px** | 500 / 374 / 331 |
| gate_green_stick | 14.9 m | (0.6720, 0.6815) | (0.6719, 0.6826) | **1.0 px** | 562 / 440 / 350 |

`*` the 5 px H3 values are the per-hypothesis drum *relabelling* allowed for multi-instance
`red_drump` (it can swap which drum a detection is assigned to), not evidence for a mirror.

### 4.6 Why some H1 residuals are large (data-quality, not convention)

* **Detection frames lag the pose.** `det_age = observation.t − observation.detection_stamps`
  is 0.08–1.48 s for `front_left`; the vehicle pitches 5–10°/s during dives, so a stale frame
  shifts *all* `v` values of that step by a common amount: steps with median `|Δv| > 30 px` also
  have large `det_age` (e.g. step 1: `det_age 0.90 s`, `Δv 278 px`, pitch −10.07°; step 26:
  0.80 s, 198 px, pitch −9.30°; step 7: 1.48 s, 97 px). Splitting by age: median H1 residual
  **4.2 px** for `det_age ≤ 0.5 s` (n=121) vs 58.0 px for stale frames (n=72).
* **Contact-range bboxes are clipped.** For `Z < 2 m` the 1 m gate post fills more than the image
  height, so the visible bbox centre is not the object centre (7 such detections, median 68.6 px;
  this is why the `clean` subset requires `Z ≥ 2 m`).
* **One misclassification**: at step 0 the `yellow_stick` box `(0.5095, 0.7805)` sits exactly on
  `OrangeFlareBody` `(6, 0, 0.8)` — H1 49 px to its true GT position, but 1.4 px to the orange
  flare (predicted `(0.5044, 0.7298)` for 11.5 m vs `(0.509, 0.768)` for the orange body) — an
  orange/yellow confusion, not a frame issue.

These artefacts inflate the mean but cannot create a ~390 px `u` error, which is what the
hypothesis table measures.

### 4.7 Conclusion for item 4

The recorded sim image is **upright**: `u` right = sensor +X, `v` down = sensor +Y. The
180°-rotated convention of `position.py`'s front matrix (`H2`) is rejected at ~400-710 px, i.e.
by two orders of magnitude. Therefore the front `optical_to_body` is wrong, exactly as §2 predicted.

---

## 5. Corrected matrices

```python
# front_left / front_right  (scene: <origin rpy="1.5708 0 1.5708">)
'optical_to_body': np.array([[0, 0, 1],
                             [1, 0, 0],
                             [0, 1, 0]]),
# down_left / down_right    (scene: <origin rpy="0 0 1.5708">) — unchanged, already correct
'optical_to_body': np.array([[0, -1, 0],
                             [1,  0, 0],
                             [0,  0, 1]]),
```

(With the scene's `1.5708` instead of π/2 the exact matrix carries `~4e-6` terms; the clean
integer matrix is correct at any practical precision — `derive_extrinsics.py` prints
`[[-4e-6,4e-6,1],[1,0,4e-6],[0,1,-4e-6]]`.)

If the fix is made in `position.py`, the same correction has to go to
`docs/frames/frame_convention.md` §7, `docs/agent/research/perception.md:338-343`, and the
literal-pinning test `test_frames_geometry.py:328-348` (which should instead *derive* the expected
matrix from the scene, like its sibling test at line 229 does). Recommended follow-up:
replace the literal assertion with `np.allclose(position_py_front, derived_T_b_c_rotation)`
parsed from the source, so docs/tests and scene can never diverge again. (No source was edited in
this audit.)

---

## 6. Could a real-hardware assumption justify the current front matrix?

**No documented one.** Points to check, all negative:

* One shared `CAM_PARAMS` dictionary serves sim **and** real (`position.py:37-58`); there is no
  sim/real switch for the matrix. A real-hardware-only justification would need a per-mode config
  and a scene change — neither exists.
* `docs/frames/extrinsics_reference.md:253-254` says the front camera **translation**
  `(0.23, ∓0.05, 0.076)` is "代码权威（数值未经实机复测）"; the **orientation** was never
  measured separately, and no doc/devlog records an upside-down front-camera mount.
* The independent real-robot calibration quoted in the repo — AQUA-SLAM's blue_gx5 `Tbc`
  (`docs/frames/extrinsics_reference.md` §3.2) — has rotation block
  `[[0,0,1],[1,0,0],[0,1,0]]`, i.e. it agrees with the **scene** and the sim image, **not** with
  the 180°-rolled matrix.
* The only physical install that would make the current front matrix right is a camera rotated
  180° about its optical axis (`rpy ≈ (-1.5708, 0, -1.5708)` in the scene, image right = port,
  image down = up). The scene says `(1.5708, 0, 1.5708)` and the recorded sim images are upright
  (§4), so for the sim runs that produced the bad 3D fixes the current matrix is simply wrong.
  If the real front cameras really are inverted, that is a *separate* configuration (and the
  scene must be fixed too) — it cannot justify using the same matrix for both.

---

## 7. Reproduction

```bash
cd /home/origin/YouLong_AUV_Control_System
# scene → extrinsics (green; prints OK, matrices as §2.1)
python3 workspace_sim/tools/derive_extrinsics.py --check
# frame tests (needs the built workspaces sourced)
source /opt/ros/jazzy/setup.bash
source workspace_auv/install/setup.bash && source workspace_sim/install/setup.bash
python3 -m pytest workspace_sim/src/uv_sim/test/test_frames_geometry.py -q   # 23 passed
```

Residual experiment (pure numpy, no ROS) — condensed version of the script used; every constant
above is in it:

```python
import json, math
import numpy as np

EP = 'youlong/episodes/2026-10-21T16-06-10_mission/decisions.jsonl'
lines = [json.loads(l) for l in open(EP)]

def Rz(a): c,s = math.cos(a), math.sin(a); return np.array([[c,-s,0],[s,c,0],[0,0,1]])
def Ry(a): c,s = math.cos(a), math.sin(a); return np.array([[c,0,s],[0,1,0],[-s,0,c]])
def Rx(a): c,s = math.cos(a), math.sin(a); return np.array([[1,0,0],[0,c,-s],[0,s,c]])
def rpy_rad(r,p,y): return Rz(y) @ Ry(p) @ Rx(r)
def rpy_deg(r,p,y): return rpy_rad(*map(math.radians,(r,p,y)))

R_b_c = rpy_rad(1.5708, 0.0, 1.5708)          # scene front_cam_left, rpy is RADIANS
P_front = np.array([[0,0,1],[-1,0,0],[0,-1,0]], float)
assert np.allclose(P_front, R_b_c @ Rz(math.pi), atol=1e-4)   # the 180° roll

OFF = np.array([0.23, -0.05, 0.076]); FX = FY = 1280/(2*math.tan(math.radians(57.19)/2))
CX, CY, W, H = 640., 480., 1280., 960.
GT = {  # class -> world (x,y,z) reference points, from the <static> blocks
 'gate_red_stick': [(16.0,1.250,1.1)], 'gate_green_stick': [(16.0,2.750,1.1)],
 'blue_drump': [(24.0,3.6,1.45)],
 'red_drump': [(24.0,1.2,1.45),(24.0,-1.2,1.45),(24.0,-3.6,1.45)],
 'blue_stick': [(10.5,0,1.2)], 'yellow_stick': [(11.5,0,1.2)], 'red_stick': [(13.0,0,1.2)],
}
def hyp(u,v,k):
    return {'H1':(u,v), 'H2':(1-u,1-v), 'H3':(1-u,v), 'H4':(u,1-v)}[k]

res = {k: [] for k in ('H1','H2','H3','H4')}
for line in lines:
    obs = line['observation']; pose = obs['pose']; org = pose['origin']
    dets = obs['detections'].get('front_left', [])
    p_map = np.array(org[:3]) + Rz(math.radians(org[3])) @ np.array([pose['x'],pose['y'],pose['z']])
    R_w_b = rpy_deg(pose['roll'], pose['pitch'], pose['yaw'] + org[3])
    R_w_c = R_w_b @ R_b_c
    for d in dets:
        if d.get('class') not in GT or 'bbox' not in d: continue
        b = d['bbox']; ru, rv = (b[0]+b[2])/2, (b[1]+b[3])/2
        cands = []
        for g in GT[d['class']]:
            pc = R_w_c.T @ (np.array(g,float) - (p_map + R_w_b @ OFF))
            if pc[2] <= 0: continue
            u, v = (CX+FX*pc[0]/pc[2])/W, (CY+FY*pc[1]/pc[2])/H
            if -0.02 <= u <= 1.02 and -0.02 <= v <= 1.02: cands.append((u,v))
        if not cands: continue
        for k in res:
            res[k].append(min(math.hypot((hyp(u,v,k)[0]-ru)*W, (hyp(u,v,k)[1]-rv)*H)
                              for u,v in cands))
for k, a in res.items():
    print(k, len(a), 'median %.1f px, mean %.1f px' % (np.median(a), np.mean(a)))
# H1 193 median 8.5 px, mean 40.4 px | H2 410.8/443.4 | H3 391.6/420.8 | H4 68.3/100.2
```

---

## 8. Limitations

* Item 4 is measured on **one run** (`front_left` and `front_right` both, 193/195 matches) in one
  scenario; the pose↔detection timestamp lag (§4.6) makes ~1/3 of the pairs noisy, but the
  hypothesis gap (≈4 px vs ≈400 px) is far larger than any such noise.
* **Down cameras could not be tested empirically**: `camera_ok.down = False` in all 45 lines and
  every `down_*` detection list is empty (the down stream never produced in that run). The down
  verdict rests on the scene+engine derivation (§1-§2) and is an exact match.
* The `1.5708` vs π/2 rounding (`4e-6`) is irrelevant at pixel level.
