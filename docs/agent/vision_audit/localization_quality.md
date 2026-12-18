# Localization geometry contract

`ObjectPosition.confidence` remains the latest YOLO detection confidence. It
does **not** measure depth accuracy. `num_observations` remains the retained ray
count, capped by `max_history`, and does not count independent measurements.

The new `localization_quality` is an **uncalibrated engineering score**, not the
probability that the point is correct, a confidence interval, or a metric error
bound. The quality score does not bypass triangulation acceptance gates. The configurable
minimum parallax default was reduced from 20° to 5° on 2026-10-22 to improve
availability; both pairwise and least-squares branches use the same threshold. A 2D detection without sufficient depth evidence still
does not create an `ObjectPosition`.

## Fields

| Field | Type | Meaning |
|---|---|---|
| `localization_quality` | float32, 0..1 | Baseline-dominated geometric score below |
| `baseline_m` | float32 | Raw camera-centre separation of the supporting pair with greatest effective baseline |
| `effective_baseline_m` | float32 | Smaller baseline projection perpendicular to either endpoint's sightline to the published point |
| `parallax_deg` | float32 | Smaller of measured bearing separation and point-implied sightline separation, for the same pair |
| `independent_views` | uint32 | Geometrically supporting spatial camera-centre groups, separated by at least 0.1 m |
| `observation_frames` | uint32 | Number of distinct nonzero image timestamps in retained history; simultaneous stereo stamps count once |
| `ray_residual_m` | float32 | RMS of each spatial group's median point-to-ray distance, including unsupported groups |
| `support_ratio` | float32, 0..1 | Fraction of spatial groups whose median point-to-ray distance is ≤0.5 m and median angular residual is ≤3° |
| `last_observed` | builtin_interfaces/Time | Newest supporting image timestamp at the last accepted position update |

Spatial groups use farthest-point sampling, then assign all rays to their nearest
sampled camera centre. Identical views repeated across many frames do not create
extra geometric evidence or reduce an estimated error by `sqrt(ray_count)`.
`independent_views` describes spatial separation only: these observations can
still share pose, detector and calibration errors. `observation_frames` is a
history diagnostic and does not increase the score.

The baseline fields describe a **single pair**, not independently maximized
statistics that could combine an axial long baseline with a different noisy
high-parallax pair. For a baseline vector `b` and sightline unit vectors `u1,u2`:

```
B_eff = min(norm(cross(b, u1)), norm(cross(b, u2)))
```

Driving directly toward the target can increase raw baseline by metres while
keeping `B_eff` and parallax zero. Rotating a camera in place creates no baseline.

## Score and provisional interpretation

```
b = min(B_eff / 1.0 m, 1)
p = min(sin(min(parallax, 90°)) / sin(45°), 1)
v = min(independent_views / 3, 1)
c = support_ratio / (1 + (ray_residual_m / 0.25 m)^2)
localization_quality = b^0.7 * p^0.2 * v^0.1 * c
```

Baseline has the largest exponent, and residual disagreement penalizes even a
large-baseline bundle. Reference scales are 1 m transverse baseline, 45°
parallax, three spatial views and 0.25 m residual. They are deliberately visible
policy constants in `uv_perception/localization_quality.py`; they are not derived
from an empirically calibrated sensor noise model.

For prompting and display, `<0.35` can be described as **weak geometry**,
`0.35–0.70` as **moderate geometry**, and `≥0.70` as **strong geometry**. These are
provisional descriptions, not validated passage/safety thresholds. The agent
must also inspect age, baseline, residual and semantic agreement. A score of
0.8 does not mean 80% probability or 0.2 m uncertainty. Unknown/legacy geometry
must remain unknown rather than being inferred from YOLO confidence.

Example with exact rays to a target 5 m ahead: a lateral sweep from y=-1 to y=1
with an intermediate view gives baseline 2 m, effective baseline ≈1.961 m,
parallax ≈22.62°, three spatial views, zero residual, and score ≈0.885. Repeating
those frames does not improve the score. A 2 m axial approach yields zero
effective baseline and zero score (the existing solver rejects that bundle).

## Time, smoothing and limitations

Diagnostics are recomputed for the **final EMA-smoothed point** after an accepted
update. An innovation-gate rejection does not change cached evidence. An outlier
image that is inconsistent with that point cannot refresh `last_observed`.
The 10 Hz publisher copies cached diagnostics and timestamps, so repeated
publication is not a fresh observation. A zero timestamp means unknown age.

Single-instance publication keeps the best complete hypothesis and its geometry
together after the existing camera preference filter; it no longer averages
front/down positions by retained ray count. The red-drum instance cap likewise
prefers geometry score and measurement time over YOLO confidence.

This diagnostic cannot detect a common pose/calibration bias, consistently wrong
class/instance association, bbox-centre versus physical-centre offset, or scene
motion. No `sigma_m`/covariance is claimed until angular, pose and association
noise models have been calibrated. Message consumers must be rebuilt after
updating `uv_msgs`; builtin_interfaces is already a declared build dependency.

Numerical regression tests run without ROS:

```
python3 -m pytest workspace_auv/src/uv_perception/test -q
```

## Agent and dashboard integration

The ROS adapter carries all eight geometry diagnostics into
`objects[].localization`, alongside the existing detector `confidence`, capped
`num_obs`, world position and measurement-derived `age_s`. The English system
prompt version `2026-10-21.5-en` explains the fields and their limitations. Nearby
duplicate objects prefer geometric quality over detector score. Both the agent
and skill server use the actual `last_observed` timestamp; legacy messages retain
a conservative position/count-change fallback. Unknown legacy geometry is null.
The dashboard shows score, effective baseline, parallax, spatial views and age;
hover details include raw baseline, residual, support and frame count.

The simulator's generated `install/setup.bash` records an external AUV2026
underlay. The simulation, agent and dashboard launch scripts now source that
chain first, then this repository's AUV `local_setup.bash`, so the local message
interface takes precedence. Restart the stack after a message schema change.

Validation on 2026-10-21: `uv_msgs`, `uv_perception` and `uv_agent` rebuilt;
combined agent/control/perception/camera-geometry/dashboard suite: 405 passed,
1 existing skip. A live DDS probe in isolated domain 96 delivered the actual
position publisher's synthetic geometry through `ObjectPositionArray` to the
agent observation adapter: score 0.885, baseline 2 m, effective baseline 1.961 m,
parallax 22.62°, 3 spatial views. Repeated publication preserved measurement time.
Probe evidence: `youlong/tmp/localization_quality_20261021/dds_pipeline_check.json`.
This probe is a wiring check, not a simulated gate-passage result.

## Latest failed mission reviewed

Episode `2026-10-21T20-10-48_mission` ended with
`align stage step budget exhausted` after 39 decisions / 38 skill calls. The
vehicle reached staging near map (13, 2), but never entered CROSS. All ten ALIGN
decisions lacked a green gate-post detection in the front cameras (19 red
post detections across those views, zero green, 33 yellow-stick detections).
A tall post on the expected right side was repeatedly labeled `yellow_stick`:
this suggests semantic confusion and requires detector review; the quality
metric cannot establish its true class. Missing-pair scans repeatedly triggered
heading recovery, revisiting the same directions until the action budget expired.
Only 10 of all 39 decisions contained fresh 3D objects. The shutdown exception
traces occur after the mission failure and are not its trigger.

Review evidence: `youlong/tmp/localization_quality_20261021/latest_failure_review.json`.
These diagnostics improve visibility into geometry and fix measurement freshness;
they do not fix the detector's semantic confusion or certify a crossing.
