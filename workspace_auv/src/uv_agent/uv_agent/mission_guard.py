"""Opt-in SAUVC phase executive. Model text never advances a phase.

All coordinates here are map. A surveyed gate is a search region, not evidence
of passage. Crossing needs a measured approach, primary multimodal visual judgments (or legacy paired front detections) and a
bounded trajectory, then two independent post-crossing observations.
"""
from __future__ import annotations

import math
from dataclasses import replace
from typing import Mapping

from .policy import Decision


def map_pose(obs):
    p = obs.get('pose', {})
    o = p.get('origin')
    if not isinstance(o, (list, tuple)) or len(o) < 4:
        raise ValueError('map origin unavailable')
    x, y, z, yaw = (float(p[k]) for k in ('x', 'y', 'z', 'yaw'))
    a = math.radians(float(o[3]))
    return (float(o[0]) + math.cos(a)*x - math.sin(a)*y,
            float(o[1]) + math.sin(a)*x + math.cos(a)*y,
            float(o[2]) + z, wrap(yaw + float(o[3])))


def wrap(a):
    return (a + 180) % 360 - 180


def action(skill, params, thought):
    return Decision(kind='action', skill=skill, params=params, thought=thought)


def front_pair(obs):
    """Both posts must belong to the SAME front camera frame."""
    if obs.get("primary_vision"):
        from .visual_assessment import gate_pair
        return gate_pair(obs)
    for camera, items in obs.get('detections', {}).items():
        if not camera.startswith('front'):
            continue
        posts = {}
        for d in items:
            name = d.get('class')
            b = d.get('bbox')
            if name in ('gate_red_stick', 'gate_green_stick') and b and (d.get('conf') or 0) >= .6:
                if name not in posts or d['conf'] > posts[name]['conf']:
                    posts[name] = d
        if len(posts) != 2:
            continue
        r, g = posts['gate_red_stick']['bbox'], posts['gate_green_stick']['bbox']
        rc, gc = (r[0]+r[2])/2, (g[0]+g[2])/2
        overlap = min(r[3], g[3]) - max(r[1], g[1])
        if .06 <= gc-rc <= .98 and overlap > .02:
            return {'camera': camera, 'center_error': (rc+gc)/2-.5,
                    'span': gc-rc, 'stamp': obs.get('detection_stamps', {}).get(camera)}
    for camera, evidence in obs.get('gate_evidence', {}).items():
        if evidence.get('source') != 'red_anchor_green_pixels_black_bands':
            continue
        r, g = evidence.get('red_bbox', []), evidence.get('green_bbox', [])
        stamp = evidence.get('stamp')
        if len(r) != 4 or len(g) != 4 or stamp is None:
            continue
        if obs.get('t') is None or not 0 <= obs['t']-stamp <= .75:
            continue
        rh, gh = r[3]-r[1], g[3]-g[1]
        rc, gc = (r[0]+r[2])/2, (g[0]+g[2])/2
        if (camera.startswith('front') and rh > .12 and .8 <= gh/rh <= 1.25
                and .12 <= gc-rc <= .85 and abs(g[1]-r[1]) <= .12*rh
                and abs(g[3]-r[3]) <= .12*rh
                and evidence.get('dark_bands', 0) >= 2
                and evidence.get('green_row_fraction', 0) >= .35):
            return {'camera': camera, 'center_error': (rc+gc)/2-.5,
                    'span': gc-rc, 'stamp': stamp, 'source': evidence['source']}
    return None


def segment_distance(a, b, p):
    dx, dy = b[0]-a[0], b[1]-a[1]
    t = max(0., min(1., ((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy or 1)))
    return math.hypot(p[0]-a[0]-t*dx, p[1]-a[1]-t*dy)


GUARDED_SKILLS = frozenset({'hold', 'wait', 'remember', 'move_body', 'nudge_body', 'turn_body'})


class MissionGuard:
    def __init__(self, profile: Mapping):
        self.profile = dict(profile)
        self.survey = profile['survey']
        self.gate = self.survey['gate']
        self.cfg = profile['mission']
        self.vehicle = profile['vehicle']
        self.phase = 'dive'
        self.phase_steps = 0
        self.idle_steps = 0
        self.aligned_frames = 0
        self.last_alignment_stamp = None
        self.last_alignment_time = None
        self.scan_index = 0
        self.last_frame = None
        self.cross_started = False
        self.cross_depth_m = self.cfg["crossing_depth_m"]
        self.cross_y_m = self.gate["y"]
        self.cross_valid = True
        self.exit_commanded = False
        self._pending_exit_command = False
        self.exit_frames = 0
        self.observed_frames = 0
        self.gate_passed = False
        self.observation_done = False
        self.failure = ''
        self.last_override = ''
        self.context = {}
        self.review_calls = 0
        self.last_gate_review = None
        self.entry_authority = None

    def _phase(self, value):
        if self.phase != value:
            self.phase, self.phase_steps, self.idle_steps = value, 0, 0

    def _new_frame(self, obs):
        # A cached detection cannot count as a second independent observation.
        stamps = obs.get('detection_stamps', {})
        if obs.get('primary_vision'):
            visual = obs.get('visual_assessment', {}).get('gate') or {}
            stamps = {visual.get('camera', 'front_left'): visual.get('stamp')} if visual else {}
        token = tuple(sorted((k, v) for k, v in stamps.items() if k.startswith('front')))
        new = bool(token) and token != self.last_frame
        if new:
            self.last_frame = token
        return new

    def update(self, obs):
        try:
            x, y, z, yaw = map_pose(obs)
        except (ValueError, TypeError, KeyError):
            self.failure = 'missing map pose/origin'
            return self._context(obs)
        pair = front_pair(obs)
        new_frame = self._new_frame(obs)
        g, c = self.gate, self.cfg
        if self.phase_steps >= c['stage_steps'].get(self.phase, 10):
            self.failure = f'{self.phase} stage step budget exhausted'
        if self.failure:
            self._phase('failed')
        elif self.phase == 'dive' and abs(z-c['search_depth_m']) <= .15:
            self._phase('transit')
        elif self.phase == 'transit' and x >= c['transit_end_x']-.2:
            self._phase('acquire')
        elif self.phase == 'acquire' and math.hypot(x-c['staging_x'], y-g['y']) <= .4:
            self._phase('align')
        elif self.phase == 'align':
            good = (pair and abs(pair['center_error']) <= .09 and
                    abs(y-g['y']) <= .15 and abs(yaw) <= 8 and
                    abs(z-c['crossing_depth_m']) <= .15)
            if good and pair["stamp"] is not None and pair["stamp"] != self.last_alignment_stamp:
                # Brief detector dropout must not erase a verified frame. Two
                # good measurements still need to fit inside a short window.
                stamp_time = float(obs.get('t', pair['stamp']))
                if self.last_alignment_time is not None and stamp_time-self.last_alignment_time > (30.0 if obs.get("primary_vision") else 6.0):
                    self.aligned_frames = 0
                self.aligned_frames += 1
                self.last_alignment_stamp = pair["stamp"]
                self.last_alignment_time = stamp_time
            elif not good and new_frame:
                now = obs.get('t')
                if (self.last_alignment_time is None or now is None
                        or now-self.last_alignment_time > (30.0 if obs.get("primary_vision") else 6.0)
                        or abs(y-g['y']) > .35 or abs(yaw) > 10):
                    self.aligned_frames = 0
            if self.aligned_frames >= 2:
                self.cross_started = True
                self.cross_depth_m, self.cross_y_m = c["crossing_depth_m"], y
                self.entry_authority = 'paired_visual_frames'
                self._phase('cross')
        elif self.phase == 'cross':
            if abs(y-g['y']) > .35 or abs(yaw) > 10 or abs(z-c['crossing_depth_m']) > .15:
                self.cross_valid = False
                self.failure = 'crossing corridor/depth/heading lost'
                self._phase('failed')
            elif x >= self.exit_x and self.exit_commanded:
                self._phase('verify')
        elif self.phase == 'verify' and new_frame:
            ahead = any(d.get('class') in ('gate_red_stick', 'gate_green_stick')
                        for k, ds in obs.get('detections', {}).items() if k.startswith('front')
                        for d in ds if (d.get('conf') or 0) >= .6)
            if x >= self.exit_x and self.cross_started and self.cross_valid and not ahead:
                self.exit_frames += 1
            else:
                self.exit_frames = 0
            if self.exit_frames >= 2:
                self.gate_passed = True
                self._phase('observe')
        elif (self.phase == 'observe' and new_frame
              and x >= c['observation_min_x'] - .1):
            # A 7 mm position residual below the rounded survey boundary is not
            # a different target region.  The 16:56 run stopped at x=19.993
            # and burned the observe budget although drums were visible; allow
            # the normal arrival residual.
            drums = any(d.get('class') in ('red_drump', 'blue_drump') and
                        (d.get('conf') or 0) >= .6 and d.get('bbox')
                        for ds in obs.get('detections', {}).values() for d in ds)
            self.observed_frames = self.observed_frames+1 if drums else 0
            if self.observed_frames >= 2:
                self.observation_done = True
                self._phase('complete')
        return self._context(obs)

    @property
    def exit_x(self):
        return self.gate['x'] + self.gate['x_error_m'] + self.vehicle['half_length_m'] + .2

    @property
    def exit_goal_x(self):
        # Command beyond the evidence line so a 10cm arrival residual cannot
        # make a completed crossing oscillate around its verification boundary.
        return self.exit_x + .20

    def _context(self, obs):
        self.context = {
            'profile': self.profile['name'], 'phase': self.phase,
            'phase_steps': self.phase_steps, 'gate_passed': self.gate_passed,
            'alignment_frames': self.aligned_frames, 'exit_frames': self.exit_frames,
            'gate_pair': front_pair(obs),
            'gate_review': self.last_gate_review,
            'entry_authority': self.entry_authority,
            'observation_done': self.observation_done, 'failure': self.failure,
            'poolside_survey': self.survey,
            'allowed_skills': ['hold', 'wait', 'remember', 'move_body', 'nudge_body', 'turn_body'],
            'max_translation_m': self.max_step(obs),
            'crossing_exit_map_x': round(self.exit_x, 2),
            'last_override': self.last_override,
            'rule': 'The framework owns phase transitions. Follow the complete recommended action within this phase corridor; never skip evidence.',
            'recommended_action': self.recommend(obs).to_dict(),
        }
        return dict(self.context)

    def max_step(self, obs):
        try:
            x = map_pose(obs)[0]
        except (ValueError, TypeError, KeyError):
            return 0
        return min(float(obs.get('safety', {}).get('limits', {}).get('max_step_m', 3)),
                   1.5 if self.phase in ('transit', 'observe') and x < 12 else .5)

    def review_eligible(self, obs, *, completed_call=False):
        cfg = self.profile.get('gate_review') or {}
        if (not cfg.get('enabled') or self.phase != 'align' or self.failure
                or self.review_calls >= int(cfg.get('max_calls', 2)) + int(completed_call)
                or self.phase_steps < int(cfg.get('trigger_after_steps', 2))):
            return False
        if (not completed_call and obs.get('primary_vision') and self.aligned_frames > 0
                and self.last_alignment_time is not None
                and 0 <= obs.get('t', 0)-self.last_alignment_time <= 30):
            return False
        pair = front_pair(obs)
        if not completed_call and pair and abs(pair['center_error']) <= .09 and self.aligned_frames > 0:
            # A fresh ordinary second frame is cheaper and stronger evidence
            # than a long review that lets the first frame's window expire.
            return False
        try:
            x, y, z, yaw = map_pose(obs)
            return (abs(x-self.cfg['staging_x']) <= .4
                    and abs(y-self.gate['y']) <= .35 and abs(yaw) <= 8
                    and abs(z-self.cfg['crossing_depth_m']) <= .15
                    and obs.get('pose', {}).get('valid')
                    and (obs['pose'].get('stamp_age_s') or 0) <= .5
                    and obs.get('camera_ok', {}).get('front')
                    and not obs.get('safety', {}).get('estop')
                    and obs.get('safety', {}).get('actuation_enabled') is True)
        except (KeyError, ValueError, TypeError):
            return False

    def apply_gate_review(self, review, inspected_obs, current_obs):
        """A VLM can replace visual entry evidence, never physical constraints."""
        from .gate_review import parse_review
        import json
        self.review_calls += 1
        self.last_gate_review = {**review, 'accepted': False}
        if not review.get('ok') or not self.review_eligible(current_obs, completed_call=True):
            return False
        try:
            verified = parse_review(json.dumps(review))
            before, after = map_pose(inspected_obs), map_pose(current_obs)
            stable = (math.dist(before[:3], after[:3]) <= .12
                      and abs(wrap(before[3]-after[3])) <= 3)
            if verified['decision'] != 'go' or not stable:
                return False
        except (ValueError, TypeError, KeyError):
            return False
        self.cross_started = True
        self.cross_depth_m, self.cross_y_m = self.cfg['crossing_depth_m'], after[1]
        self.entry_authority = 'vlm_gate_review'
        self.last_gate_review['accepted'] = True
        self._phase('cross')
        return True

    def _move(self, obs, target, thought):
        x, y, z, yaw = map_pose(obs)
        delta = [target[0]-x, target[1]-y, target[2]-z]
        step = self.max_step(obs)
        horizontal = math.hypot(delta[0], delta[1])
        # Keep the absolute depth command intact instead of attenuating its
        # correction by the distance to a far-away waypoint.
        dz = max(-step, min(step, delta[2]))
        if horizontal > .001:
            dz = max(-.25, min(.25, dz))
        horizontal_budget = math.sqrt(max(0., step*step-dz*dz))
        scale = min(1., horizontal_budget/(horizontal or 1))
        a = math.radians(yaw)
        dx, dy = delta[0]*scale, delta[1]*scale
        return action('move_body', {'dx': round(math.cos(a)*dx+math.sin(a)*dy, 3),
                                    'dy': round(-math.sin(a)*dx+math.cos(a)*dy, 3),
                                    'dz': round(dz, 3), 'dyaw': 0}, thought)

    def recommend(self, obs):
        try:
            x, y, z, yaw = map_pose(obs)
        except (ValueError, TypeError, KeyError):
            return action('hold', {}, 'Hold: a reliable pose is unavailable.')
        c, g, phase = self.cfg, self.gate, self.phase
        if self.failure or phase == 'failed':
            return Decision(kind='final', status='failure', report=self.failure,
                            thought='Failure: the phase requirements could not be satisfied.')
        if phase == 'dive':
            return self._move(obs, (x, y, c['search_depth_m']), 'Dive: reach search depth before horizontal departure.')
        if phase in ('transit', 'acquire') and abs(z-c['search_depth_m']) > .15:
            return self._move(obs, (x, y, c['search_depth_m']), 'Search: restore the fixed search-depth reference before horizontal motion.')
        if phase == 'transit':
            if abs(y-c['bypass_y']) > .2:
                return self._move(obs, (x, c['bypass_y'], c['search_depth_m']), 'Transit: first sidestep into the surveyed obstacle bypass corridor.')
            return self._move(obs, (c['transit_end_x'], y, c['search_depth_m']), 'Transit: follow the bypass corridor and stop long steps at the search boundary.')
        if phase == 'acquire':
            if x < c['staging_x']-.2 and abs(y-c['bypass_y']) > .12:
                return self._move(obs, (x, c['bypass_y'], c['search_depth_m']), 'Acquire: restore the centre of the clear bypass corridor.')
            if x < c['staging_x']-.2:
                return self._move(obs, (c['staging_x'], y, c['search_depth_m']), 'Acquire: reach the gate staging line along the clear outside corridor.')
            return self._move(obs, (x, g['y'], c['search_depth_m']), 'Acquire: sidestep toward the surveyed gate centre while preserving heading.')
        if phase == 'align':
            if abs(z-c['crossing_depth_m']) > .15:
                return self._move(obs, (x, y, c['crossing_depth_m']), 'Align: adjust to the opening depth without moving forward.')
            if abs(y-g['y']) > .10:
                return self._move(obs, (x, g['y'], z), 'Align: correct lateral displacement toward the gate centre.')
            pair = front_pair(obs)
            if pair and abs(yaw) > 5:
                return action('turn_body', {'dyaw': round(max(-15., min(15., -yaw)), 2)}, 'Align: recover the gate-normal heading.')
            if pair and abs(pair['center_error']) > .09:
                # Translate for alignment; turning alone could aim diagonally through a post.
                return self._move(obs, (x, y+(.15 if pair['center_error'] > 0 else -.15), z), 'Align: sidestep slightly toward the paired-post image midpoint.')
            if not pair:
                if (self.aligned_frames and self.last_alignment_time is not None
                        and obs.get('t') is not None
                        and 0 <= obs['t']-self.last_alignment_time <= (30. if obs.get('primary_vision') else 6.)):
                    return action('wait', {'duration_s': .3}, 'Align: hold the verified pose through a brief detector dropout.')
                target = (-12., 12., 0.)[self.scan_index % 3]
                if abs(wrap(target-yaw)) <= 3:
                    return action('wait', {'duration_s': .3}, 'Align: inspect a settled frame at the bounded scan heading.')
                delta = max(-24., min(24., wrap(target-yaw)))
                return action('turn_body', {'dyaw': round(delta, 2)}, 'Align: scan to the next absolute search heading without forward motion.')
            return action('wait', {'duration_s': .3}, 'Align: wait for an independent second frame of both gate posts.')
        if phase == 'cross':
            if x >= self.exit_goal_x:
                return action('wait', {'duration_s': .3}, 'Cross: stern clearance reached; wait for the verification transition.')
            return self._move(obs, (min(self.exit_goal_x, x+.5), self.cross_y_m, self.cross_depth_m), 'Cross: advance through the validated opening, preserving depth and heading.')
        if phase == 'verify':
            return action('wait', {'duration_s': .3}, 'Verify: confirm the stern has cleared the gate and collect two post-crossing frames.')
        if phase == 'observe':
            if x < c['observation_min_x']:
                return self._move(obs, (c['observation_min_x'], y, z), 'Observe: crossing is verified; approach the surveyed target region.')
            return action('wait', {'duration_s': .3}, 'Observe: collect two independent drum observations within the target area.')
        last = obs.get('last_skill', {})
        if last.get('name') != 'hold' or not last.get('ok'):
            return action('hold', {}, 'Complete: evidence is verified; hold before terminating.')
        return Decision(kind='final', status='success', report='The executive verified the crossing trajectory and two target-area observations.',
                        thought='Complete: required evidence and final hold are confirmed.')

    def _motion_target(self, decision, obs):
        x, y, z, yaw = map_pose(obs)
        p = decision.params
        a = math.radians(yaw)
        dx, dy, dz = (float(p.get(k, 0)) for k in ('dx', 'dy', 'dz'))
        return (x+math.cos(a)*dx-math.sin(a)*dy, y+math.sin(a)*dx+math.cos(a)*dy,
                z+dz, wrap(yaw+float(p.get('dyaw', 0))))

    def violation(self, d, obs, reference, *, min_depth_m=.35):
        safety, pose = obs.get('safety', {}), obs.get('pose', {})
        if (not pose.get('valid') or (pose.get('stamp_age_s') or 0) > .5 or
                safety.get('estop') or safety.get('actuation_enabled') is False):
            return 'safety observation invalid'
        if not obs.get('camera_ok', {}).get('front'):
            return 'front frame unavailable'
        if d.kind == 'final':
            return '' if d.status == 'failure' or (self.phase == 'complete' and
                        self.gate_passed and self.observation_done and reference.kind == 'final') else 'success lacks phase evidence'
        if d.skill in ('hold', 'wait', 'remember'):
            if d.skill == 'wait' and float(d.params.get('duration_s', 0)) > 2:
                return 'wait exceeds 2s'
            return 'idle budget exceeded' if self.idle_steps >= 2 and reference.skill not in ('hold', 'wait') else ''
        if d.skill == 'turn_body':
            new_yaw = wrap(map_pose(obs)[3] + float(d.params.get('dyaw', 0)))
            if self.phase not in ('align', 'acquire') or abs(new_yaw) > 25 or abs(float(d.params.get('dyaw', 0))) > 24:
                return 'turn not allowed in this phase'
            if self.phase == 'align':
                if reference.skill != 'turn_body':
                    return 'turn conflicts with current opening evidence'
                delta = float(d.params.get('dyaw', 0))
                expected = float(reference.params.get('dyaw', 0))
                if delta*expected <= 0 or abs(delta) > abs(expected)+1:
                    return 'turn leaves current scan target'
            return ''
        if d.skill not in ('move_body', 'nudge_body') or reference.skill not in ('move_body', 'nudge_body'):
            return 'skill bypasses phase corridor'
        start, end, ref = map_pose(obs), self._motion_target(d, obs), self._motion_target(reference, obs)
        length = math.dist(start[:3], end[:3])
        if length > self.max_step(obs)+.005 or length < .03:
            return 'phase translation limit'
        pool, v = self.survey['pool'], self.vehicle
        if not (min_depth_m <= end[2] <= pool['bottom_z']-pool['depth_error_m']-v['half_height_m']-.15):
            return 'depth clearance'
        if not (pool['x_min']+.4 <= end[0] <= pool['x_max']-.8 and pool['y_min']+.8 <= end[1] <= pool['y_max']-.8):
            return 'pool boundary'
        if self.phase in ('transit', 'acquire') and abs(end[2]-self.cfg['search_depth_m']) > .035:
            # A shallow observation pose may need several bounded vertical
            # increments before reaching gate depth. Keep horizontal departure
            # blocked while accepting progress toward the same depth reference.
            vertical_progress = (math.dist(start[:2], end[:2]) <= .015
                and abs(end[2]-self.cfg['search_depth_m'])
                    < abs(start[2]-self.cfg['search_depth_m'])-.02)
            if not vertical_progress:
                return 'search depth must track the fixed absolute reference'
        if self.phase == 'cross' and abs(end[2]-self.cross_depth_m) > .035:
            return 'crossing depth must track the fixed entry reference'
        if abs(wrap(end[3]-start[3])) > .1:
            return 'translation must preserve heading'
        # Endpoint must lie on the bounded reference segment, not just anywhere under a step limit.
        vec = [ref[i]-start[i] for i in range(3)]
        norm2 = sum(t*t for t in vec)
        t = sum((end[i]-start[i])*vec[i] for i in range(3))/(norm2 or 1)
        error = math.sqrt(sum((end[i]-start[i]-t*vec[i])**2 for i in range(3)))
        if not .03 <= t <= 1.05 or error > .10:
            return 'motion leaves current phase route'
        for ob in self.survey.get('obstacles', []):
            clearance = ob['radius_m']+ob['error_m']+v['radius_m']+.15
            if segment_distance(start, end, (ob['x'], ob['y'])) < clearance:
                return f'poolside obstacle envelope: {ob["name"]}'
        if self.phase not in ('cross', 'verify', 'observe', 'complete') and end[0] > self.cfg['staging_x']+.25:
            return 'gate stop line; alignment not verified'
        if self.phase == 'cross' and (abs(end[1]-self.gate['y']) > .35 or abs(end[3]) > 10):
            return 'crossing alignment corridor'
        return ''

    def enforce(self, proposed, obs):
        reference = self.recommend(obs)
        parse_recovery = (proposed.kind == 'safe_hold' and
                          proposed.reason.startswith('invalid_output:'))
        reason = (proposed.reason if parse_recovery else self.violation(proposed, obs, reference))
        chosen = proposed
        if self.failure:
            chosen, reason = reference, self.failure
        elif reason:
            chosen = reference
            # Never let a fallback bypass the same checks imposed on the model.
            fallback_error = self.violation(chosen, obs, reference)
            if fallback_error:
                chosen = action('hold', {}, 'Hold: the current phase route is unsafe or unavailable; observe again.')
        self._pending_exit_command = (self.phase == 'cross' and
            chosen.kind == 'action' and chosen.skill in ('move_body', 'nudge_body') and
            self._motion_target(chosen, obs)[0] >= self.exit_x-.02)
        self.last_override = reason
        if chosen is not proposed:
            chosen = replace(chosen, raw_text=proposed.raw_text, backend=proposed.backend,
                             model=proposed.model, latency_ms=proposed.latency_ms,
                             usage=dict(proposed.usage), attempts=proposed.attempts)
        return chosen, reason

    def record_result(self, decision, result):
        if self.phase == 'align' and decision.skill in ('move_body', 'nudge_body', 'turn_body'):
            if (math.hypot(float(decision.params.get('dx', 0)), float(decision.params.get('dy', 0))) > .08
                    or abs(float(decision.params.get('dyaw', 0))) > 3):
                self.aligned_frames = 0
                self.last_alignment_time = None
        if self.phase == 'align' and result.get('success') and decision.skill == 'wait':
            self.scan_index += 1
        if self.phase == 'cross' and self._pending_exit_command and result.get('success'):
            self.exit_commanded = True
        self._pending_exit_command = False
        self.phase_steps += 1
        self.idle_steps = self.idle_steps+1 if decision.skill in ('hold', 'wait', 'remember') else 0
        if self.phase == 'cross' and not result.get('success'):
            self.cross_valid = False
            self.failure = 'crossing skill failed; passage cannot be certified'
