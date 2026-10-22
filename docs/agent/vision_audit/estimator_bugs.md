# `position.py` estimator audit — why 3-D object localisation is far worse than the stated uncertainty

**Task**: task-3. **Scope**: the multi-frame ray-intersection estimator
`workspace_auv/src/uv_perception/uv_perception/position.py` — association,
triangulation, smoothing, broadcast. **No tracked source file was modified by this
task**; the only write targets are this file and
`docs/agent/vision_audit/scratch/` (numpy-only repro scripts).

**Status / time-of-writing**: 2026-10-21 ~16:45 CST. Line numbers below are from
`docs/agent/vision_audit/scratch/position_shipped_snapshot.py`, an exact copy of
`position.py` **as it was when the audited mission ran** (2026-10-21T16:06:10
episode) — i.e. *before* the 16:35 front-camera extrinsic fix that teammate
`cam-convention` applied to the shared tree (see `docs/agent/vision_audit/cam_convention.md`).
The current working-tree file has moved; use the symbol anchors (`position.py:_associate_ray`
etc.) plus this snapshot for line refs.

Evidence sources:

* `youlong/episodes/2026-10-21T16-06-10_mission/decisions.jsonl` — 45 mission
  snapshots (map pose + published `/perception/objects` + normalised YOLO bboxes).
* `youlong/tmp/cap_sim.log` — live `position` DEBUG summary. **This file is being
  appended to by the still-running simulation**; every log number below is from a
  `cp` snapshot taken at 16:31:50 (`/tmp/cap_sim_snapshot.log`, 526 DEBUG lines,
  t = 1792569937.6 … 1792571512.6, i.e. 1575 s). The `position` process still runs
  the **old** module image (egg-link was re-read only at launch), so the explosion
  continues until the node is restarted.
* Scene ground truth: `workspace_sim/src/stonefish_ros2/Data/sauvc_2026_finals_flare_center.scn`
  — red drums `(24, 1.2, 1.45)`, `(24, -1.2, 1.45)`, `(24, -3.6, 1.45)`, blue drum
  `(24, 3.6, 1.45)`, gate posts `(16, 1.25/2.75, 1.1)`, flares `x = 6, 10.5, 11.5, 13`.

All repro scripts are in `docs/agent/vision_audit/scratch/`; they import the real
`position.py` with stub `rclpy`/`uv_msgs` modules (`harness.py`), so the shipped
code paths are executed, not re-implemented. Reproduction commands in §9.

---

## 0. TL;DR — ranked defects

| # | Defect (shipped snapshot) | Measured impact | Minimal fix |
|---|---|---|---|
| **D0** | Front `optical_to_body` is the scene extrinsic **rolled 180° about the optical axis** (`position.py:41,46`, shipped value `[[0,0,1],[-1,0,0],[0,-1,0]]`; scene-derived `[[0,0,1],[1,0,0],[0,1,0]]`). Coupled to task-1/`cam-convention`, **now fixed in the tree**. | Makes every front bearing `(u,v)→(-u,-v)`: stereo disparity changes sign (pseudoscopic) and the LS depth flips sign — a drum at 8–20 m triangulates to **−7.6 / −11.5 / −15.5 / −19.5 m** (§2.2). In the 50-step replay it is the difference between **30 red instances / 20.9 % ghosts / 8.1 m median error** and **1 instance / 0 ghosts / 0.07 m error** (§5). Real YOLO boxes match the documented matrix to **1–4 px** and the shipped one to **~300–540 px** (§2.1). | Correct the matrix (already done). My estimator fixes **do not depend on it** (§7). |
| **D1** | `_intersect_rays_3d` fallback has **no forward (`t>0`) constraint** and accepts `cond(A) < 1e5`, which corresponds to an effective direction spread of only **0.72° (N=2) … 0.97° (N=4)** — while the pairwise branch deliberately demands **20°**. `position.py:621–645` (`cond` at 639–643), dispatch at 603–604. | The fallback is the *only* depth source in practice: **100 %** of 3-ray bundles reach it, and only **2 of 19 246** intersection attempts in the log return `None` (0.01 %). With a correct extrinsic it still publishes metre-scale error: 3-ray bundle, 10 Hz, bbox jitter 1–3 px → median depth error **2.0–7.3 m at 16 m** and **5.7–11.4 m at 20 m**; 12–76 % of these are accepted and published (`MAX_DISTANCE=50`). With the D0 matrix it shows up as "behind the vehicle": **71.9 %** of solutions have a ray with `t≤0`, **39.1 %** land within 1 m of a recorded vehicle pose (real recorded detections, §3.3). | Reject bundles below the *same* `min_parallax_deg` the pair branch uses, require `t_i>0` and `t_i < MAX_DISTANCE` for every ray (`_intersect_rays_3d`). |
| **D2** | `_associate_ray` 50° direction gate + unconditional "fill the fewest-ray instance" + **unbounded** instance creation (`position.py:106–108, 315–399`; blind fill at 390–393; new id at 395–399). | At 3–10 m the three red drums span **25–47°** (< 50°), so the gate cannot separate them; a ghost 0.2–0.4 m ahead has `cos≈1` and hijacks rays from the real 8–20 m drums. Stale garbage positions are mostly *behind* the ray (median `cos = −0.97` over 249 calls), so phase 2 fails, phase 3 blind-fills (49 % of calls) or phase 4 creates a new instance: **30 red instances in 50 steps / in 5 s**; in the real log **610 red instances, 88 % of them holding exactly 3 rays**, growing **1.6 ids/s** while moving, **0.03/s** parked, ≈**23 new ids per metre travelled**. | `angle_match_threshold` 50→10°; scene cardinality cap (red 3, everything else 1); drop a ray that matches nothing when the cap is reached; remove the blind fill. |
| **D3** | `MAX_DISTANCE = 50` is applied as a **symmetric Euclidean distance to the vehicle** (`position.py:486`), not as range along the ray. | Accepts behind-camera solutions — the recorded `blue_drump` published **11.8 m behind** the vehicle (step 31) and all 138 measured fallback solutions on recorded detections pass the gate. | Range along the ray: `0 < t_fwd < MAX_DISTANCE` (and reject `t_i≤0` upstream). |
| **D4** | EMA `alpha=0.3` with **first-measurement-commits** and `object_memory` **never invalidated/expired**; `confidence` published is the **YOLO detection confidence**, not a geometric quality (`position.py:487–502, 670–738`). | A correct 24 m estimate becomes **16.9 m after one** ghost update, **8.4 m after three** (0.3 s at 10 Hz), and keeps **17 %** of the truth after 5 frames. Every hypothesis is re-published at 10 Hz forever (age grows, position frozen). The red-drum cap sorts by `(YOLO confidence, observations)` (`position.py:698–703`), so it selects the **freshest ghost** — the episode published red instance ids 3, 45, 69, 70, 90, 235, 268, 371, 391, each at **0.09–0.38 m from the vehicle**, while ~600 hypotheses existed. | Innovation gate (`jump > 1 m + 25 % range` ⇒ reject), require ≥2 accepted observations before publishing, expire un-refreshed keys, publish geometric confidence. |
| **D5** | `MIN_BASELINE = 0.1 m` skip (`position.py:60, 457–463`) is numerically **equal to the stereo camera pair separation** (offsets `±0.05 m` in y). | 74 % of detections (58 161 / 58 161+20 482) never enter history. The left↔right alternation is exactly at the threshold: the origin distance is 0.1 m to within 1 ulp, so **23 % of attitudes skip the stereo pair outright**, and rays are only added once the vehicle has moved >0.1 m. This forces 3-ray bundles over ~0.1 m baselines, which is precisely what keeps depth ill-conditioned. | `MIN_BASELINE` must be ≪ the stereo baseline (e.g. 0.02 m) or replaced by a time/baseline policy that always keeps the opposite-eye ray. |
| **D6** | Broadcast policy (`position.py:686–703`): camera preference `red_drump/blue_drump → 'down'`, red cap of 3 by confidence. | The 45 producer snapshots contain **no down detections at all** (`down_*: []`, and task-2 found the agent hard-codes `camera_ok.down=false` while the down camera did emit sporadic class-6 detections to `position`), so no drum reached the down branch and the preference silently no-ops here — but if the down camera ever detects a drum it *discards* the valid front hypothesis (preferred entries win unconditionally). The cap hides the state explosion from consumers (≤10 objects published out of 610 stored). | Preference only when the preferred camera's instance has been updated recently; sort by geometric validity, not YOLO confidence; publish an explicit "uncertain" flag instead of a single point. |
| **D7** | `num_observations` is `len(history)` (saturates at `max_history=30`) and is used both as quality evidence and as the red-cap tiebreaker (`position.py:493, 701–702, 721–725`). | 15 of 610 red instances sit at the 30-ray cap and still publish ghosts (e.g. episode step 15: `red_drump iid=268 num_obs=29` at **0.09 m from the vehicle**). | Keep a true observation counter independent of the pruned history. |
| **D8** | `_prune_rays` score `Σ cos/(dist+1e-3) / w` (`position.py:511–537`) has no term that rewards *origin separation*, and treats antiparallel rays (`abs(dot)`) as redundant. | Minor: middle rays of a straight track are pruned first; the rays that carry the largest baseline are not protected. Only applies once >30 rays, which none of the 88 % 3-ray instances reach. | Optional: keep the pair with the largest origin separation per class/instance. |

Root-cause chain seen in the audited run:
**D0 (mirrored bearings → pseudoscopic depth) × D1 (unconstrained LS accepts it) → garbage
positions behind/at the vehicle → D2 (50° gate + blind fill + unbounded create) turns every
3 rays into a new hypothesis → D3/D4 (symmetric distance, EMA, no invalidation, YOLO
confidence) publish the garbage as a confident object → D6/D7 mask the explosion from the
consumer while keeping the worst 3 hypotheses visible.**

That is exactly the observed symptom set: estimates glued 0.1–0.4 m in front of the
camera, a 11.8 m-behind vehicle "drum", instance ids in the hundreds, step-31
`blue_drump` 20 m from GT (4.07, 0.56, 0.94 vs 24.0, 3.6, 1.45).

---

## 1. Measured facts (baseline before any fix)

### 1.1 The recorded mission (`decisions.jsonl`, 45 snapshots, 24 m travelled)

Map pose = `origin + Rz(origin_yaw)·odom` (the same reconstruction `_pose_cb` does).
GT error = distance to the nearest scene object of that class.

| step | published object | pose (map) | distance to vehicle | GT error |
|---|---|---|---|---|
| 0 | `red_drump iid=3` `(0.48, −0.08, 0.27)` | `(0.69, 0.00, 0.04)` | **0.32 m** | 23.6 m |
| 4 | `red_drump iid=45` `(2.11, −1.33, 0.88)` | `(2.00, −1.33, 0.75)` | **0.17 m** | 21.9 m |
| 12 | `red_drump iid=235` `(11.02, −1.33, 0.87)` | `(10.94, −1.33, 0.77)` | **0.12 m** | 13.0 m |
| 15 | `red_drump iid=268` `(12.67, −1.33, 0.86)` | `(12.63, −1.33, 0.78)` | **0.09 m** | 11.4 m |
| 31 | `blue_drump iid=0` `(4.07, 0.56, 0.94)` | `(15.83, 1.96, 1.03)` | **11.8 m behind** | 20.2 m (GT `(24, 3.6, 1.45)`) |
| 32 | `red_drump iid=371` `(16.21, 1.92, 1.12)` | `(16.41, 1.97, 1.02)` | **0.24 m** | 7.8 m |
| 33 | `red_drump iid=391` `(17.35, 2.05, 1.09)` | `(16.98, 1.98, 1.03)` | **0.38 m** | 6.7 m |

Aggregates over the whole episode:

* **`red_drump`: all 9 published instances are ghosts** — distance to the vehicle
  0.09–0.38 m (median **0.24 m**), GT error 6.7–23.6 m (median **19.2 m**).
  They are *re-created* one after another, so the object the mission sees is
  effectively glued to the vehicle.
* **`blue_drump` (single-instance class): 31 publications, median GT error 19.1 m**,
  distance to the vehicle 0.30…14.4 m — a frozen/behind-camera ghost, not a drum.
* Other classes are also wrong by 2–16 m during transit (`blue_stick` 5.4 m at
  step 4, `red_stick` 16.2 m, `gate_green_stick` 15.3 m), i.e. this is not a
  red-drum-only problem.
* The mission prompt itself already carries a workaround: *"Do not steer toward
  implausible triangulated ghosts near the vehicle just because `objects` contains
  them."*

### 1.2 The estimator log (`/tmp/cap_sim_snapshot.log`, 526 samples over 1575 s)

First line (t = 1792569937.6, vehicle `(0.7, 0.0, 0.0)`):

```
objects=15  total_rays=187 (added=282, skipped_base=249)
intersect: attempts=251 fails=0  rejected[b=29058,p=29029]  history_keys=16
rays=[blue_drump(0)#0/front=30, red_drump(4)#0/front=15, red_drump(4)#1/front=3, …]
```

Last line (t = 1792571512.6, vehicle `(20.0, 2.0, 0.9)`):

```
objects=617  total_rays=2984 (added=20482, skipped_base=58161)
intersect: attempts=19246 fails=2  rejected[b=290315,p=6966456]  history_keys=618
det_msgs=[down_left=18648, down_right=18648, front_left=14236, front_right=14236]
```

Derived time series (parsed from all 526 lines):

| quantity | value |
|---|---|
| stored objects / ray-history keys | 15 → **617** / 16 → **618** |
| rays added / skipped by `MIN_BASELINE` | 282 → 20 482 / 249 → **58 161** (**74.0 %** dropped) |
| intersection attempts / failures | 19 246 / **2** (**99.99 %** of attempts returned a position) |
| pair-gate rejections | baseline 290 315, parallax **6 966 456** |
| `red_drump` instances / max instance id | 12 → **610** / 11 → **609** |
| red instance ray histogram at end | **3 rays: 538 (88 %)**, 30 rays: 15, other: 57 |
| red-instance growth | 0.38 ids/s overall; **1.6 ids/s** in the first 200 s of motion; **0.03 ids/s** parked |
| red ids created per metre of sampled path | **≈23 ids/m** (598 new ids / 25.8 m) |

The "exactly 3 rays" signature is the fingerprint of D2: each hypothesis gets its
3 rays, the third ray triggers one intersection (D1) that stores a garbage
position, that position never matches again, and the next ray creates a new
hypothesis.

### 1.3 Reproduced from the real detections

Replaying the 45 recorded snapshots (real YOLO bboxes, real poses) through the
shipped snapshot (`scratch/replay_real_detections.py`, `instrument_intersections.py`):

* 29 object-memory keys, 21 of them `red_drump`, 16 with exactly 3 rays;
  red instance GT error median **11.0 m** (max 24.8 m), **38 %** of instances
  within 1 m of a recorded vehicle pose.
* every intersection attempt that reached `_intersect_rays_3d` returned a
  position (`fails=0`); 138 fallback calls for 163 attempts (**85 %**),
  directions spread median 26.5°, `cond<1e5` for **100 %**, **84.1 %** of
  solutions have at least one ray with `t≤0`, **39.1 %** are within 1 m of a
  recorded vehicle pose, GT error median **19.8 m**.
* sparse-snapshot caveat: the snapshots are 4–60 s apart, so ray bundles span
  large attitude changes; this replay exaggerates mixing compared with the 10 Hz
  stream. It is used only as an independent *real-detection* reproduction, never
  as the quantitative rate.

### 1.4 Cross-check: the 180° front-camera matrix (D0, task-1's finding)

Independent confirmation from the recorded boxes before the fix landed: project
the scene GT objects through `position.py`'s own camera model and compare with
the actually recorded YOLO box centres (front_left, step 4, vehicle `(2.0,−1.33,0.75)`):

| GT object | documented `R_b_c` prediction | shipped matrix prediction | recorded YOLO box |
|---|---|---|---|
| blue drum `(24,3.6,1.45)` | `(909, 461)` | `(371, 447)` | `(907, 469)` |
| gate red post `(16,1.25,1.1)` | `(865, 451)` | `(416, 457)` | `(863, 460)` |
| gate green post `(16,2.75,1.1)` | `(993, 451)` | `(288, 457)` | `(991, 459)` |
| red drum `(24,−1.2,1.45)` | `(521, 461)` | `(759, 447)` | `(519, 470)` |

The documented matrix reproduces the real boxes to **1–9 px**; the shipped matrix is
**~300–540 px** away. This independently verifies task-1's verdict (4.1 px vs
~396 px median) and explains why `scratch/synthetic_replay.py` renders pixels with
the documented matrix for "faithful" runs.

---

## 2. D1 — the 3-D least-squares fallback is not constrained like the pair branch

### 2.1 Code path

```
_process_detection()                         position.py:477–509
  position = _intersect_rays_pairwise(history)        :480
    pair loop: rejects baseline <0.08 m and parallax <20°, rejects t≤0   :548–601
    if no pair survives -> return _intersect_rays_3d(rays)              :603–604
_intersect_rays_3d(rays)                     :621–645
  A = Σ w (I − d dᵀ),  b = Σ w (I − d dᵀ) o
  if cond(A) > 1e5: return None                                      :639–643
  return solve(A, b)              # ← no t>0 check, no parallax check
```

### 2.2 What `cond(A) < 1e5` corresponds to

`A = Σ w_i (I − d_i d_iᵀ)`; for `N` directions spread over a total angle `θ`, the
smallest eigenvalue is `≈ Σ θ_i²`, the largest `≈ N`, so
`cond ≈ N / Σθ_i²`. Solving that numerically (`scratch/fallback_mc.py`):

| spread θ (total, symmetric fan) | cond(A), N=2 | N=3 | N=4 | accepted by 1e5? |
|---|---|---|---|---|
| 0.10° | 1.31e6 | 1.97e6 | 2.36e6 | no |
| 0.20° | 3.28e5 | 4.92e5 | 5.91e5 | no |
| 0.36° | 1.01e5 | 1.52e5 | 1.82e5 | no (borderline) |
| 0.50° | 5.25e4 | 7.88e4 | 9.46e4 | **yes** |
| 1.00° | 1.31e4 | 1.97e4 | 2.36e4 | yes |
| 2.00° | 3.28e3 | 4.93e3 | 5.91e3 | yes |
| 20.0° | 33 | 50 | 60 | yes |

`cond = 1e5` is reached at a **total direction spread of 0.72° (N=2), 0.89° (N=3),
0.97° (N=4)**. The pairwise branch, by the same constant, rejects everything below
**20°** (where `cond ≈ 33–60`). So the fallback accepts bundles with **20–27× less
parallax** than the policy the code documents two functions earlier
(`position.py:62–65`: *"better no 3D estimate than a confidently wrong near-biased
one"*).

Why that matters for the AUV: the parallax on offer is tiny.

* stereo pair baseline: `b = 0.10 m` → `atan(b/R)` = **1.15° at 5 m, 0.72° at 8 m,
  0.36° at 16 m, 0.29° at 20 m** — i.e. *below or at* the 1e5 boundary, so the
  fallback is needed exactly when it is least trustworthy;
* forward motion contributes **zero** parallax; only motion perpendicular to the
  line of sight counts (a 1 m translation gives 7.1° at 8 m and 2.9° at 20 m);
* reaching 20° needs a baseline `b = 2R tan(10°)` = **2.8 m at 8 m, 5.6 m at 16 m,
  7.0 m at 20 m**.

The recorded run's only lateral sweep was 3.3 m during ACQUIRE (steps 19–28), which
gives ≥20° only inside `R ≤ 3.3/0.3527 ≈ 9.4 m`; the rest of the run had no
valid pair by design, hence `rejected[p] = 6.97e6` vs 19 246 attempts.

### 2.3 Depth error produced by the fallback on a good (correct-extrinsic) bundle

Monte-Carlo on the shipped `_intersect_rays_pairwise` (hence the real
`_intersect_rays_3d`): one drum, 3 consecutive frames at 10 Hz (front_left,
front_right, front_left), vehicle translating `s = 0.25/0.5/1.0 m` toward the drum
at 8–20 m, bbox-centre jitter σ = 1/2/3 px, attitude jitter 0.2°/0.5°/0.3°
(3000 trials each; `scratch/fallback_mc.py`). Selected rows — full table in the
script output:

| R | s | σ_px | median depth err | p90 err | ghost<1 m | ray behind | accepted by `MAX_DISTANCE` |
|---|---|---|---|---|---|---|---|
| 8 | 0.25 | 1 | **0.41 m** | 0.99 | 0 % | 0 % | 100 % |
| 8 | 0.25 | 3 | **1.37 m** | 2.73 | 0 % | 0 % | 99.6 % |
| 12 | 0.50 | 2 | **2.02 m** | 3.90 | 0 % | 0 % | 92.7 % |
| 16 | 0.25 | 1 | **2.37 m** | 4.05 | 0 % | 0 % | 51.5 % |
| 16 | 1.00 | 3 | **6.87 m** | 10.0 | 0.9 % | 1 % | 76.1 % |
| 20 | 0.25 | 1 | **5.83 m** | 7.30 | 0 % | 0 % | 13.6 % |
| 20 | 0.50 | 2 | **8.77 m** | 11.4 | 0 % | 0 % | 42.6 % |
| 20 | 1.00 | 3 | **11.15 m** | 14.9 | 1.3 % | 2 % | 62.4 % |

Every accepted solution is published as a single confident point (D4) — there is no
covariance field in `uv_msgs/ObjectPosition`. With D0 present, the same fallback is
worse: **71.9 %** of solutions have `t≤0` (synthetic faithful replay) and
**84.1 %** on the recorded detections, i.e. the object is placed behind the camera.

**Why "behind" turns into a *near-vehicle* ghost** (the observed 0.1–0.4 m
distances) is a separate algebraic fact, tested in `scratch/lemmas.py` (L1):

> If all rays of a bundle share the same origin `o`, then
> `b = Σ(I−ddᵀ)o = A o`, so the minimiser is exactly `p = o` — independent of the
> directions. With the two cameras 0.10 m apart the solution collapses to within a
> few 0.1 m of the vehicle.

Measured: a 3-ray bundle mixing the three drums (which D2's 50° gate + blind fill
produces), from the recorded step-33 pose, pairwise angles 19.3°/19.9°/39.2°,
`cond = 13.3` → LS solution **0.375 m from the vehicle** with `t = 0.13/0.16/0.14 m`
(shared-origin limit residual `3.6e-15 m`). That is the signature of the published
ghosts (0.09–0.38 m), and it explains why they are *not* at the drums and *not*
at the image of the drums either.

---

## 3. D2 — the association gate: why red drums explode into hundreds of instances

### 3.1 The three gates, in the shipped order

```
_associate_ray(class_id, camera_pair, ray_origin, v_world)      position.py:315–399
  not multi-instance class            -> 0                       :329–330
  phase 1  no instances               -> 0                       :347–349
  phase 2  every stored position: cos(v_world, dir_to_position)
           best cos > cos(50°)=0.643 -> that instance             :351–365
  phase 3  incomplete instances (rays, no position):
           best ray-direction cos > 0.643 -> that instance       :376–388
           else -> instance with fewest rays  (BLIND FILL)       :390–393
  phase 4  all instances complete and none matched -> NEW ID     :395–399
```

`_multi_instance_classes` is `{4}` for SAUVC (`position.py:184–187`), so
`red_drump` is the only class routed through this machinery (blue drum, gate
posts, flares/sticks all collapse into instance 0).

### 3.2 The 50° threshold cannot separate the three red drums

Bearing of drum `i` from vehicle `(x_v, y_v)`: `β_i = atan2(y_i − y_v, 24 − x_v)`.
The three red drums are at `y = 1.2, −1.2, −3.6` (2.4 m apart, 4.8 m across).

| vehicle (range) | bearings | max span | separable by 50°? |
|---|---|---|---|
| `(19.0, 2.0)` (5.0 m) | −9.1° / −32.6° / −48.2° | **39.1°** | **no** (adjacent = 23.5° / 15.6°) |
| `(17.0, 1.97)` (7.0 m) | −6.3° / −24.4° / −38.5° | 32.2° | no |
| `(21.0, 2.0)` (3.0 m) | −14.9° / −46.8° / −61.8° | 46.9° | no |
| `(14.3, 1.98)` (9.7 m) | −4.6° / −18.2° / −29.9° | 25.3° | no |

The row only subtends 50° when closer than `R = 4.8/tan(50°) = 4.03 m`.
So **at every operating range the gate passes a wrong drum**, and the decision is
made only by "which of the stored hypotheses has the largest cosine" — which is
fine while the stored positions are correct, and catastrophic once they are not:

* a ghost 0.2–0.4 m **on the ray** gives `cos ≈ 1` and beats the true drum at
  8–20 m (`cos = 0.75–0.99`) — the ghost *hijacks* every subsequent ray;
* a garbage position **behind** the vehicle gives `cos ≈ −1` and matches nothing —
  measured median `max_cos = −0.97` over the 249 calls that had hypotheses
  (`scratch/synthetic_replay.py`, faithful run), i.e. **92.4 %** of calls are
  outside even a 10° gate.

### 3.3 The runaway, step by step (measured)

Faithful 50-step replay (10 Hz, 0.30 m/s, 3 red + 1 blue drum, documented render
matrix, shipped snapshot), instrumented `_associate_ray` and `_intersect_rays_3d`:

| quantity | value |
|---|---|
| `_associate_ray` calls / new instances | 257 / **31** (**12.1 %** of rays create a new instance) |
| phase-2 hit / phase-3 direction hit / **blind fill** | 99 / 0 / **127 (49 %)** |
| red instances after 50 steps | **30**, max id 29 |
| red instance ray histogram | **3 rays: 28**, 1 ray: 1, 4 rays: 1 |
| fallback calls | 97 of 97 attempts (100 %) |
| fallback solutions with a ray behind (`t≤0`) | **71.9 %** |
| published objects / within 1 m of the vehicle | 191 / **20.9 %** |
| published red GT error | median **8.1 m**, max 9.1 m |

The same replay with the lateral sweep (45 further steps after 3.5 m sideways)
reaches **45 red instances** and 17.2 % ghosts. In the real run, with a *moving*
vehicle, the rate is **1.6 new ids/s** and **≈23 ids per metre travelled**, and
the 88 %-hold-3-rays histogram (§1.2) shows each instance dies exactly at its
first post-intersection ray.

Mechanism, in the exact phase language of the task:

1. Rays 1–3 of a new hypothesis → `len(history) == 3` → intersection runs.
2. D0/D1 make the 3-ray intersection a garbage position (behind, mirrored, or
   collapsed near the vehicle).
3. Next ray: phase 2 fails (`cos` median −0.97), phase 3 has no *incomplete*
   hypothesis (the garbage one now *has* a position) → phase 4 → new id.
4. The new id's 3 rays repeat step 2. → instance count grows with every ~3 added
   rays, forever. The only natural brake would be the 74 % baseline skip (D5);
   there is no logical brake at all.
5. Whenever the garbage happens to fall *on* the current ray (cos≈1), phase 2
   matches it, the vehicle drives past it (direction reverses → cos<0.643) and the
   cycle restarts — which is why the published red position keeps being recreated
   just ahead of the camera.

### 3.4 Why "phase 3 blind fill" is not a harmless fallback

`position.py:390–393` returns the incomplete instance with the fewest rays even
when *no* stored ray direction is within the 50° gate. Consequences measured in
the replay: 49 % of all rays were merged into an existing hypothesis that they do
**not** belong to. This is what creates the mixed bundles of §2.3 (L1) and it is
also why red instance #0 carries 15 rays and the 15 saturated instances carry 30
rays, of mutually incompatible bearings
while 28 other instances sit at 3 rays. A ray that matches nothing should be
*new* or *dropped*, never silently appended to an unrelated hypothesis.

### 3.5 Bounded fix for D2

* `angle_match_threshold`: **50 → 10°**. Adjacent red drums (2.4 m apart) subtend
  `atan(2.4/R)` = 26.5° at 5 m, 16.7° at 8 m, 13.5° at 10 m, so 10° separates them
  for every range below **13.6 m**, while bbox-centre jitter is only 0.07–0.15°
  (1.5–3 px) and attitude jitter 0.2–0.5°. Parameter stays overridable.
* **Cardinality cap** per `(class, camera_pair)`: `{4: 3}`, everything else 1
  (this is already the assumption of `_broadcast_objects` and of the scene).
  New id only below the cap; at the cap, fall back to the best (closest-angle)
  hypothesis or **drop the ray** (`_associate_ray → None`, handled by
  `_process_detection`).
* **Remove the blind fill** (phase 3 falls through instead of returning
  `fewest_iid`).
* Optional range-continuity check in phase 2 (`range` may not jump by more than
  `v·dt + tolerance` between updates) — prevents a ghost from ever being accepted
  as the continuation of a real object.

---

## 4. D3–D8 — secondary defects, with numbers

### D3 — `MAX_DISTANCE` is symmetric (accepts behind-camera solutions)

`position.py:486`: `dist = ||position − det_pos||; if dist < 50` — the sign of the
range is lost. A solution 19.45 m *behind* the camera (L2) has distance 19.45 m
and passes. Measured on recorded detections: **all 138** fallback solutions pass
(including the 84 % with `t≤0`); on the synthetic faithful replay all 97 pass.
Correct test: `0 < dot(position − ray_origin, v_world) < MAX_DISTANCE`, plus the
per-ray `t_i>0` test in the fallback itself.

### D4 — EMA + no invalidation + confidence semantics

`alpha = 0.3` (`position.py:487`), first intersection commits the position
immediately, and `object_memory` has **no timestamp/expiry** (`:148`), so
`_broadcast_objects` re-publishes every stored key at 10 Hz forever. Measured
decay of a correct 24 m estimate fed a 0.3 m ghost (`scratch/lemmas.py` L4):

| ghost updates | published estimate | weight left on truth |
|---|---|---|
| 1 | 16.9 m | 0.70 |
| 2 | 11.9 m | 0.49 |
| 3 | 8.4 m | 0.34 |
| 5 | 4.3 m | 0.17 |
| 10 | 0.7 m | 0.03 |

`confidence` is `det.confidence` from YOLO (`:492, 500`) — geometry contributes
nothing — and the red cap sorts by `(confidence, observations)` (`:698–703`), so
it preferentially publishes the freshest ghost (episode ids 371/391, `nobs` 3/8,
`d_veh` 0.24/0.38 m). Fixes: innovation gate `jump > 1 m + 0.25·range ⇒ reject`,
publish only after ≥2 accepted measurements, expire keys not refreshed for e.g.
10 s, and set `confidence` from geometry (e.g. `1/σ_z`, or keep YOLO confidence in
a separate field).

### D5 — `MIN_BASELINE = 0.1 m` is exactly the stereo pair separation

`position.py:60` and `:457–463`: a ray is dropped if its origin is `< 0.1 m` from
the last stored origin of the same instance. The two front cameras are at
`y = ±0.05 m` with the same x/z, so `||o_left − o_right|| = 0.10 m` **exactly**
(rotation preserves the norm: `0.10000000000000003`, or `0.09999999999999998`
depending on the attitude's floating-point rounding — measured **23 %** of random
attitudes fall below the gate). Consequences:

* 74 % of all detections never enter a history (58 161 skipped / 20 482 added);
* the opposite-eye ray — the only source of *known* 0.1 m baseline — is
  coin-flip dropped;
* a history can therefore only grow in ≥0.1 m origin steps: at 10 Hz and
  0.06–0.3 m/s a same-camera repeat is 0.6–3 cm (**always** dropped), so the next
  accepted ray is either the opposite eye (0.10 m) or ~0.1 m of vehicle travel.
  The gate cannot tell a duplicate frame apart from the only useful stereo pair,
  so the bundle baseline is whatever survives by rounding — which keeps the bundle
  below the fallback's 1e5 conditioning boundary and feeds D1.

Fix: `MIN_BASELINE = 0.02 m` (a ray should only be dropped for *duplicate*
detections of the same frame), or split the rule: always keep the opposite-eye
ray, require ≥0.1 m for a new same-eye ray.

### D6 — `_broadcast_objects` camera preference and red cap

* `red_drump`/`blue_drump` prefer the **down** camera (`position.py:124–129`).
  The down camera ran (18 648 messages reached `position`) and task-2 found it did
  emit sporadic class-6 detections, but the 45 producer snapshots contain no down
  detections at all and no `(4, 'down')` / `(0, 'down')` ray-history key exists in
  the log → on this run the preference is a no-op and the front hypotheses are
  used. If a drum is ever detected by the down camera the preference *discards*
  the valid front hypothesis (preferred entries win unconditionally), and the
  `(4, 'front')` instances then vanish from the published array.
* red cap ≤3 by `(confidence, observations)` → published count is bounded (≤10
  objects) while the internal state grows to 617 keys — the explosion is invisible
  to the mission except through the 3 ghosts that make it through.
* single-instance classes average front+down hypotheses weighted by
  `max(1, num_observations)` (`:715–736`); there is no geometric weight, so a
  garbage 30-ray hypothesis outvotes a good 3-ray one.

### D7 — `num_observations` is a truncated history length

`observations = len(history)` at the last successful intersection (`:493, 501`),
capped by `max_history=30` and not incremented for rays that never re-intersect.
Two different things ("how many rays are in the bundle now" vs "how many times has
this object been confidently localised") are conflated, and the value is used as
the red-cap tiebreaker (`:701–702`). Episode evidence: step 15 publishes
`red_drump iid=268 nobs=29` at **0.09 m** from the vehicle.

### D8 — `_prune_rays` scoring

`score = Σ_j |d_i·d_j| / (||o_i−o_j|| + 1e-3) / w_i` (`:519–533`). Two notes:
`abs(dot)` treats antiparallel rays as "redundant"; and the score has no term
rewarding *large* origin separation, so the ray most valuable for conditioning is
not protected. It only runs with >30 rays, which none of the 88 % 3-ray instances
reaches, so its measured impact is ~0 — keep as a low-priority cleanup.

---

## 5. Minimal patch — diff sketch and measured effect

Two files are provided under `docs/agent/vision_audit/scratch/`:

* `position_shipped_snapshot.py` — exact shipped code (reference / A-B baseline);
* `position_patched.py` — shipped code + the patch below (executable).

Functional diff (~60 lines, excluding comments); `diff -u position_shipped_snapshot.py
position_patched.py` reproduces it exactly. Because the 16:35 extrinsic fix landed
while this audit was running, the patched file also carries the documented front
matrix; the estimator hunks are independent of that.

```diff
@@ position.py:_associate_ray
-        self.declare_parameter('angle_match_threshold', 50.0)
+        self.declare_parameter('angle_match_threshold', 10.0)          # PATCH 1
+        self.declare_parameter('max_instances_json', '{"4": 3}')        # PATCH 2
+        self._max_instances_per_class = {...}                           #   {4:3}
...
-            # No clear match — fill the instance with fewest rays first
-            fewest_iid = min(incomplete.keys(), key=lambda i: len(incomplete[i]))
-            return fewest_iid
+            pass                                    # PATCH 3: no blind fill, fall through
...
-        new_id = self._next_instance_id.get(pair_key, 0)
-        self._next_instance_id[pair_key] = new_id + 1
-        return new_id
+        cap = self._max_instances_per_class.get(class_id)               # PATCH 4
+        if cap is None or len(all_instance_ids) < cap:
+            new_id = self._next_instance_id.get(pair_key, 0)
+            self._next_instance_id[pair_key] = new_id + 1
+            return new_id
+        if best_pos_match is not None:
+            return best_pos_match
+        return None                       # at the cardinality cap: DROP the ray

@@ position.py:_process_detection
             instance_id = self._associate_ray(...)
+            if instance_id is None:                                     # PATCH 4b
+                self._ray_dropped_unassociated += 1
+                continue
...
-                    dist = np.linalg.norm(position - det_pos)
-                    if dist < MAX_DISTANCE:
+                    t_fwd = float(np.dot(position - ray_origin, v_world))  # PATCH 5
+                    if not (0.0 < t_fwd < MAX_DISTANCE):
+                        self._intersect_fails += 1
+                        continue
...
-                        smoothed = old_pos * (1.0 - alpha) + position * alpha
+                        old_range = float(np.linalg.norm(old_pos - det_pos))  # PATCH 6
+                        if np.linalg.norm(position - old_pos) > 1.0 + 0.25 * old_range:
+                            continue                                    # innovation gate
+                        smoothed = old_pos * (1.0 - alpha) + position * alpha

@@ position.py:_intersect_rays_3d            (the important one)
+        # PATCH 7a — same parallax policy as the pairwise branch
+        max_pair_deg = max(angle(d_i, d_j) for all i<j)
+        if max_pair_deg < self._min_parallax_deg:      # 20 deg
+            return None
...
-            if cond > 1e5:
+            if cond > 1e3:                                  # PATCH 7b
                 return None
             position = np.linalg.solve(A, b)
+        # PATCH 7c — every ray must have its foot point ahead of the camera
+        for ray in rays:
+            t = float(np.dot(position - ray['origin'], ray['direction']))
+            if t <= 0.0 or t > MAX_DISTANCE:
+                return None
         return position
```

(Also recommended but not implemented: D4 expiry/age-out, D5 `MIN_BASELINE=0.02`,
D6 geometric confidence; these change the published contract and should be decided
with the mission consumer.)

### 5.1 Measured effect (same synthetic scenarios, `scratch/fix_validation.py`)

50 steps at 10 Hz, 0.30 m/s, 4 drums, 1.5 px bbox jitter, attitude jitter,
documented render pixels:

| scenario | red instances | published | ghost (<1 m) | red GT error |
|---|---|---|---|---|
| **shipped snapshot** | **30** (max id 29) | 191 | **20.9 %** | median 8.1 m, max 9.1 |
| extrinsic fixed only (tracked file) | 1 | 98 | 0 % | median 0.07 m, max 0.8 |
| extrinsic fixed only, from 22 m (START x=2) | 1 | 55 | 0 % | median **6.5 m**, p90 7.8 |
| **patched**, forward only | **2** (cap 3) | **0** (honest refusal: no bundle reaches 20°) | 0 % | — |
| **patched**, forward + 3.5 m lateral sweep | **3** (cap 3) | 26 | 0 % | median **0.01 m**, max 0.01 |
| shipped + 3.5 m sweep | 45 | 331 | 17.2 % | median 8.1 m |

Interpretation:

* The patch removes the ghosts and bounds the instance count **and still localises
  accurately when real parallax exists** (3.5 m sweep → 1 cm median error).
* Forward-only driving now produces **no** estimate instead of a wrong one. That
  is exactly the stated design intent of `MIN_PARALLAX_DEG` ("better no 3D
  estimate than a confidently wrong near-biased one"), but it is a behaviour change
  the mission layer must expect: the agent has to perform the documented 2.5–3.5 m
  lateral sweep (the audited mission already did 3.3 m in ACQUIRE, but *before*
  pointing at the drums).
* With the extrinsic fixed but the estimator unpatched, range >15 m still yields
  5–6.5 m median error published as a confident point (§2.3 Monte-Carlo) — the
  patch is needed for *honesty at range*, not only for the ghosts.

---

## 6. Interaction with the front-camera optical matrix question

Assumption used here: the front `optical_to_body` is a **180° roll about the
optical axis** relative to what actually rendered the image (task-1 verified it,
§1.4 independently confirms it with the recorded boxes; it has since been fixed in
the tree).

Do the proposed fixes still hold if the matrix is (or stays) wrong? **Yes — all of
them are invariant to that error, for these reasons:**

* PATCH 7a (direction-spread gate) and the `cond(A)` gate depend only on the
  **scalar products between the rays of one bundle**. A 180° roll about the
  (common) front-camera boresight applies the same orthogonal transform to every
  front ray direction, so all pairwise angles, `A`'s spectrum and the conditioning
  are unchanged. The 20° ↔ 0.72–0.97° algebra of §2.2 is untouched.
* PATCH 7c (`t>0`) and PATCH 5 (range along the ray) are sign-of-projection tests
  in the (consistent) estimator frame; whether that frame is rotated relative to
  the scene does not matter for "is the solution in front of the camera".
* PATCH 1–4 (association angle/cardinality/dropping) compare directions and
  positions that were all produced by the same estimator model; a global rotation
  of the model does not change the association decisions. That is why the audited
  run went wrong *silently*: the estimator was self-consistent, just consistently
  wrong.
* What the matrix error does change is the **meaning** of the output: it mirrors
  the published lateral/vertical coordinates and (because of the non-mirrored
  stereo baseline) inverts stereo depth (pseudoscopic, L2). That is why the
  recorded estimates are 8–20 m wrong / behind the vehicle and *then* fed the
  association + smoothing cascade. With the matrix wrong, the patch will still
  stop the ghosts/explosion (the garbage never gets accepted), but positions will
  stay mirrored; with the matrix fixed, the same patch produces §5.1 numbers.

One caveat for the fix ordering: the mirrored bearings were the **trigger** for the
observed 610-instance explosion. If only the extrinsic is fixed and the estimator
is left as-is, the explosion will mostly disappear from clean detections (the
50-step replay goes 30 → 1 instances), but (a) far-range calls remain
metre-wrong-but-confident (§2.3), and (b) a single false-positive detection that
lands on a different bearing can still seed a garbage position and restart the
3-ray cascade because D2/D3 are unchanged (sparse real-detection replay with the
fixed matrix: 15 red instances, 33 % still within 1 m of the vehicle — the sparse
timing exaggerates mixing, but the mechanism is present). So: fix the matrix
(done), apply D1/D2/D3/D4, then re-tune `angle_match_threshold`/instance cap to the
scene.

---

## 7. What did **not** matter (checked, so nobody re-does it)

* **Pose time-alignment** `_lookup_pose` (`position.py:288–313`) — binary search
  in a 2 s buffer is correct; recorded detection stamps lag the decision snapshot by
  ≤1.48 s (median 0.24 s), well inside the buffer, and the map reconstruction in `_pose_cb` (`:226–254`) is correct
  (angles/offset signs verified against the recorded `origin`/odom data).
* **`_euler_to_rotation_matrix`** (`:70–82`) — the ZYX composition matches
  `workspace_sim/src/uv_sim/uv_sim/geometry.py`; the recorded pitch/yaw reproduce
  the rendered boxes to 1–9 px (§1.4).
* **Ray-origin model** (camera offsets, `R_robot @ offset`) — consistent with the
  documented extrinsics (0.23/±0.05/0.076); the residual vertical pixel offset seen
  before the matrix fix is the matrix error, not an offset error.
* **`weight` (Gaussian pixel weight)** — smoothly bounded in [0.1, 1]; it only
  scales pair weights and does not change the ranking of solutions materially.
* **`MIN_RAYS_FOR_INTERSECTION=3`** — the first usable bundle; lowering to 2
  would make it worse (single stereo pairs are the least conditioned), raising it
  to 5 would help but is not needed once the spread gate exists.
* **`_debug_summary` / counters** — no effect; note `objects=` in the log is the
  *internal* object-memory size, not the published count.

## 7b. Cross-references (so the reports do not contradict each other)

* D0 (front matrix 180°) is task-1's finding (`docs/agent/vision_audit/cam_convention.md`);
  §1.4 here is an independent confirmation from the recorded boxes.
* Pixel space / intrinsics / class ids were checked by task-2
  (`docs/agent/vision_audit/pixel_pipeline.md`): boxes are in the original half-image
  pixel space, 1 px = 0.045°, and a 5 px bbox-centre jitter at 20 m is only 7.8 cm —
  the pixel stage therefore contributes ≈0 of the observed metre-scale error, which is
  consistent with §2.3.
* The estimator consumes **bbox-centre** rays, so `world_z` also inherits task-2's
  bbox-centre-vs-object-centre bias (**−0.15 … −0.80 m**, biased shallow); that is a
  separate defect owned by `pixel_pipeline.md`, not by this file.
* Task-2 also found why `camera_ok.down=false` in the episodes (hard-coded in
  `agent_node.py`), which is why D6's down-camera preference could not be observed here.

## 8. Limitations of this audit

* No access to the raw 10 Hz detection stream with pixel timestamps: the log
  records only ray-count summaries per instance, `decisions.jsonl` only 45
  snapshots. The explosion rate was therefore measured in (a) the log's counters
  over time and (b) an instrumented 50-step replay that uses the shipped code and
  the documented rendering model; the two agree in kind and magnitude.
* The synthetic replay renders with the documented optical matrix (verified against
  the real boxes, §1.4) and uses a single drum texture/pose model; real YOLO also
  produces false positives/misclassifications, which will *add* mixing (D2) and
  therefore can only make the shipped behaviours worse.
* Numbers quoted from `cap_sim.log` come from a 16:31:50 cut while the file is
  still being appended; re-parsing the same file later will give larger counts.
  The running node still holds the pre-fix module, so the explosion continues
  until `position` is restarted.
* The patch's `min_parallax_deg=20°` policy trades availability for correctness.
  If the mission needs forward-driving depth, the right alternative is an
  uncertainty-aware gate (reject when the bundle-implied `σ_z > max(1 m, 0.25·z)`),
  which needs a per-detection angular noise model (bbox jitter + attitude jitter)
  and would be a larger change than the minimal fix validated here.

## 9. Reproduction

```bash
cd /home/origin/YouLong_AUV_Control_System/docs/agent/vision_audit/scratch
python3 lemmas.py                     # L1 mixed-bundle ghost, L2 pseudoscopic depth, L3 bearing algebra, L4 EMA
python3 fallback_mc.py                # cond(A) <-> parallax, depth-error distribution of the fallback
python3 synthetic_replay.py           # 50-step replay: self-consistent / shipped / patched
python3 fix_validation.py             # shipped vs extrinsic-fixed vs patched, forward + lateral sweep
python3 replay_real_detections.py     # 45 recorded snapshots replayed (shipped vs fixed)
python3 instrument_intersections.py   # per-call geometry / t_i of the fallback on recorded detections
```

Files written by this task (only these):

* `docs/agent/vision_audit/estimator_bugs.md` (this file)
* `docs/agent/vision_audit/scratch/{harness,synthetic_replay,fallback_mc,lemmas,fix_validation,replay_real_detections,instrument_intersections}.py`
* `docs/agent/vision_audit/scratch/{position_shipped_snapshot,position_patched}.py`

No tracked source file was modified by task-3.
