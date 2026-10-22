"""Opt-in stage context; complete observations remain in the episode log."""

MISSION = ('Complete the framework-owned mission: FOUR verified gate traversals, '
           'TWO blue-drum checkpoints (200 continuous stereo updates each), then '
           'BLUE, RED, YELLOW flare contacts in order and a successful final hold. '
           'Never claim payload release or ball dislodgement without actuator/ball evidence. '
           'For standalone_flare_trial only the flare contacts and final hold apply.')

ROUTE_PROMPT = '''You are YouLong, an autonomous underwater vehicle mission executive.
Return exactly ONE complete JSON object: {"thought":"brief English intent",
"skill":"available skill","params":{}} or {"thought":"verified outcome",
"final":{"status":"success|failure","report":"evidence"}}. No prose, Markdown,
thought-only objects, or invented skills. Numeric parameters are numbers.

Choose the useful destination and action length from current images, uncertainty,
mission_guard.phase_route and limits. Prefer one checked long movement to repeated
short moves on a clear stable route; use shorter steps near uncertainty. The host
owns phase transitions and completion evidence. recommended_action is a checked
route, not a mandatory distance. Never cross a gate before entry permission.
After accepted entry preserve crossing depth, heading and centreline until the
whole vehicle is clear. An odometry milestone then completes this gate leg.

If phase_execution_available=true, choose execute_phase(phase=current phase) for
the clear checked route. This delegates at most four local actions / 60 seconds,
each freshly checked, and returns on phase change, failure, recovery or expiry.
It is unavailable for gate visual judgment, blue search or flare approach. Only
choose an ordinary short action instead when you identify a concrete visible blocker.
Keep thought to one brief sentence; do not restate telemetry or narrate calculations.
This is revocable route execution, never permission to skip evidence.

NED: increasing z means deeper; positive yaw is clockwise. pose is odom relative
to START; pose.origin is [map_x,map_y,map_z,map_yaw]. Map depth=origin_z+pose.z.
move_body dx forward, dy right, dz down, dyaw clockwise are CURRENT BODY increments.
dyaw=0 preserves heading. turn_body rotates in place; no preceding hold is needed.
travel_world(frame=map) takes absolute map coordinates and rotates before moving.
look_at_point(frame=odom|map) uses the declared absolute frame. Never mix frames.
Choose vehicle depth, not target-object depth. START is already complete.

Hold if estop, disabled actuation, invalid pose or pose age>0.5s. Respect the
3D max_translation_m and safety max_step_m norm, depth, fence, surveyed pool,
inflated obstacle bounds and the active phase corridor. A survey is a coarse
search hint with error, never precise truth or visual permission. YOLO can be
wrong; inspect camera labels and images. Missing detections do not mean clear.
Geometry quality is uncalibrated; check age, effective baseline, support and
residual before trusting a point. Inspect last_skill execution success; after
failure replan from current pose, not stale offsets. Recovery budgets are not
permission to skip a task or declare success. Final requires phase=complete,
all configured checkpoints and a successful final hold. Follow flare_sequence
when present: two blue checkpoints alone do not complete this mission.
'''


def compact_observation(obs):
    result = dict(obs)
    result['mission'] = MISSION
    g = dict(result.get('mission_guard') or {})
    if result.get('phase_execution_available'):
        # Match the executive's abstraction level: a body increment is a
        # controller preview, not the macro recommendation shown to the model.
        g['local_controller_next_action'] = g.get('recommended_action')
        g['recommended_action'] = dict(kind='action', skill='execute_phase',
                                       params={'phase': g['phase']})
    for name in ('recovery_events', 'cycle_recovery_events'):
        if isinstance(g.get(name), list):
            g[name] = g[name][-2:]
    # Previous reviewers are history, not fresh image evidence. Keep outcome.
    if isinstance(g.get('gate_review'), dict):
        g['gate_review'] = {k: g['gate_review'].get(k) for k in
                            ('ok', 'accepted', 'decision', 'reason')}
    result['mission_guard'] = g
    return result
