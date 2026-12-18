# English prompt and live gate verification

2026-10-21. Previous run 2026-10-21T01-52-35 stopped in acquire after two thought-only JSON objects (missing skill/params), not a confirmed gate collision.

Prompt version 2026-10-21.3-en uses English instructions, English thought/report, a detailed stage contract and complete action examples. Guarded missions expose only their six supported skills. Output ceiling increased from128 to384 tokens. Schema errors can recover via a separately validated phase recommendation for at most two consecutive decision rounds; backend failures and safety-invalid states still hold. The malformed model response remains in the log and is never interpreted as a motion command.

Recorded simulation-image replay: original steps10,9,2 all yielded complete English skill calls on the first attempt. Latencies were approximately29.2,17.5,10.8 seconds; this sample does not establish general English superiority.357 regression tests passed,1 skipped.

Live verification is ongoing from the existing pool pose near map x10,y-1; no simulator ground-truth positions are injected into runtime guidance. The pre-launch rounded survey remains unchanged.

Additional live findings and fixes:
- A two-second startup /models timeout discarded an otherwise working configured backend. The configured backend is now retained; actual chat retries and safe-hold policy remain bounded.
- The previous staging line left insufficient clearance after the controller's0.1m arrival residual. Staging moved from map x14.0 to14.3; obstacle margins were retained.
- BMOVE bmovexyzrz used the previous command target while its action target and skill safety predictor used measured pose. START also left the old target in the prior odom frame. Corrected both and added direct regressions. The contaminated resumed trajectory was archived as invalid_old_target_pose_audit.jsonl and is NOT counted as passage.
- At the57.19-degree camera HFOV, real close gate posts can span almost the full image; the pair geometry check accepts that view, while keeping same-camera class/order/freshness and alignment requirements.

The clean full run begins at episode2026-10-21T02-18-27_mission. Independent audit is observational only.

Depth/route feedback iteration:
The initial bypass at y=-1 had only a narrow uncertainty-inflated margin near the yellow flare after a9cm tracking residual. It is now y=-0.75. Search moves explicitly retain the absolute0.8m command depth. Vertical correction is not scaled away by a distant horizontal waypoint, and crossing retains a fixed commanded entry depth instead of relatching measured depth. Added repeated8cm depth-arrival-residual regression cases. The earlier depth-ratcheting attempt surfaced and is archived separately as invalid_depth_drift_pose_audit.jsonl, never counted as success.

Current clean attempt:2026-10-21T02-28-04_mission, started at the original starting zone.

First independently verified physical gate passage:
Episode2026-10-21T02-28-04_mission crossed between the real scene posts at map x16. Audit:136 samples while the conservative vehicle envelope overlapped the gate slab; y1.9448..1.9495m, depth1.0119..1.0663m, no post-departure surface breach. Saved report:first_physical_pass_audit_report.json. This is evidence of physical passage, not a successful software mission: the verify phase later failed because the vehicle settled about5cm below the additional exit target threshold. The episode result remains failure.

Exit convergence fix: command an additional20cm beyond the verification line and require that this stable exit target was successfully commanded before entering verify. Do not command reverse motion merely because the target was reached during inference. A10cm arrival-residual regression proves verification remains beyond its evidence line.

## Final verified complete attempt

Episode:2026-10-21T02-39-00_mission. The agent traversed all phases and ended with success at02:47:33 Asia/Shanghai.40 successful skill calls plus one final decision; gate_passed=true and observation_done=true. Independent continuous-trajectory audit also verified physical passage and no surface breach after departure. Crossing samples:map y1.99877..2.00280m, depth1.00462..1.05846m. Model unchanged:Qwen/Qwen3.5-9B.

Saved evidence:
- youlong/tmp/english_20261021/verified_success.json (source hashes, phase counts and audit)
- youlong/tmp/english_20261021/gate_audit_report.json
- youlong/episodes/2026-10-21T02-39-00_mission/decisions.jsonl (full observations, raw model output, proposed/applied actions, images)
- youlong/tmp/english_20261021/dashboard_success.png

Final regression:366 passed,1 skipped. The successful result applies to this configured simulation scene and pre-launch survey. It is not a claim of hardware readiness or success on unseen layouts. The expanded prompt's token budget should be checked before using the local AGX server's context size.

## Relocated-layout verification

Prompt version2026-10-21.4-en removes the original layout's hardcoded obstacle/gate coordinates and bypass sign from the shared mission. The active static survey and fresh recommended action are the source for that attempt. The model and phase evidence thresholds are unchanged.

Second scene:`sauvc_2026_finals_agent_relocated.scn`. Gate centre shifted4.45m across the pool to actual map(16,-2.45), with rounded survey(16,-2.5). All four flare groups moved, including weights and balls; the blue drum was reordered; the green target mat was removed. The clear bypass changes fromy=-0.75 toy=+0.75. Offline layout_validation.json verifies geometry and survey error bounds; no runtime scene truth is fed to the agent.

Episode2026-10-21T02-58-23_mission completed at03:07:21 Asia/Shanghai with success:44 decisions,43 successful skill calls, all eight phases traversed, gate_passed=true, observation_done=true.13 proposals were replaced by phase constraints, chiefly because motion during inference made their parameters stale. The median model latency was7477.6ms. No model upgrade or manual movement was used.

Independent trajectory verification:113 samples in the conservative gate slab; mapy=-2.57058..-2.56694m, depth1.00789..1.06323m; positive conservative geometric clearance and no post-departure surface breach. This clearance is an offline geometric calculation, not centimetre-level sensor accuracy or an official collision judgement. The reusable auditor reproduces the first layout's passage result and gate clearances exactly.

Evidence:youlong/tmp/relocated_20261021/{verified_success.json,gate_audit_report.json,layout_validation.json,run_manifest.json,pose_audit.jsonl,dashboard_success.png}. Reproduction commands are in scripts/agent_e2e/README.md. Regression:367 passed,1 skipped, including an adversarial always-forward model on both profiles.

Both configured layouts have one fully successful attempt. This demonstrates navigation and passive observation with a supplied coarse pre-launch survey; it does not establish an unseen-layout success rate or completion of all SAUVC tasks.
