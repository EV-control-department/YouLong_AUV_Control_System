# Recovering gate acquisition with an unreliable green-post class

The last two pre-fix episodes were `2026-10-21T20-10-48_mission` and
`2026-10-21T20-30-50_mission`. Both reached the staging line, then failed with
`align stage step budget exhausted`. Their ten ALIGN decisions contained,
respectively, 19/18 red gate-post detections and 0/1 green gate-post detections
across the two front cameras. The tall right post was often labeled
`yellow_stick`. Saved pictures show the green, black-banded right gate post.
The original executive required two consecutive correctly labeled pairs; a
miss reset accumulated evidence. Its missing-pair scan also fought its own
heading-recovery branch.

## Alternative image-backed pair

`uv_perception/gate_evidence.py` supplies a separate gate observation. It does
not rewrite any YOLO class, detector confidence, or 3D point. Required evidence:

- A current red gate-post YOLO anchor with confidence at least 0.6.
- A right-hand post with matching apparent height (ratio 0.8–1.25), top/bottom
  edges within 12% of anchor height, and a sufficiently separated same-view pair.
- Green pixels over at least 35% of the sampled column rows and two or more
  interior dark bands, each bounded by green-bearing rows.
- One unambiguous candidate; a bare green/yellow communication flare is rejected.

Candidates come from existing stick detections or image-derived green columns,
so the right post may be missed or mislabeled by YOLO. This is an explicit
appearance heuristic, not a trained probability model. Lighting, occlusion,
nonstandard markings and false red anchors remain limitations.

Vision publishes `/perception/gate_evidence` as `std_msgs/String` JSON:
`camera`, actual image `stamp`, and nullable `evidence`. The agent adds fresh
observations to `gate_evidence`; entries older than 0.75 seconds or future-dated
are discarded. `mission_guard.gate_pair.source` identifies the alternate source.
Two gate classes in a single camera remain a valid original evidence path.

## Phase behavior

Two distinct fresh acceptable measurements can accumulate within a six-second
stationary window. A short missing frame does not reset the first good frame;
expiration, a significant translation (>8 cm), turn (>3 degrees), or loss of the
alignment corridor does. Cached timestamps never count twice. Search headings
are absolute -12°, +12°, 0°, with a settled observation at each, rather than
incremental turns immediately canceled by the normal-heading recovery branch.

The opening-centering, water-depth and heading limits, incremental crossing
steps, swept obstacle envelopes, full-stern clearance and post-crossing
verification remain active. A single post or an unverified survey still cannot
unlock crossing. The prompt is version `2026-10-21.6-en`; the default clear-gate
mission describes the alternative evidence source.

## Verification

Numerical/image tests cover class confusion, complete green-label loss, plain
coloured flares, wrong height/order, stale evidence, short dropout, duplicate
frames, reset after movement and a complete bounded scan. The existing adversarial
phase tests also run.

Saved JPEGs were re-inferred locally (20 camera views per episode). The alternative
path found 7/20 and 8/20 image-supported pairs. These JPEG replays differ from the
original full-resolution live inference, so their YOLO counts (7 and 4 green
views) must not be substituted for the original 0 and 1 logged green detections.
Evidence: `youlong/tmp/gate_evidence_20261021/saved_image_replay.json` and
`replay_summary.json`. Replay availability alone is not a passage certificate.
