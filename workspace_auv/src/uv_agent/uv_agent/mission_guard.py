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
from .recovery import ProgressWatch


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


def motion_policy(cfg):
    policy=cfg.get('motion_policy',{})
    return policy if policy.get('enabled') else {}


def long_motion_ready(obs):
    """Long steps require a successful last action and fresh, level telemetry."""
    pose=obs.get('pose',{});safe=obs.get('safety',{})
    if (obs.get('last_skill',{}).get('ok') is not True or not pose.get('valid')
            or (pose.get('stamp_age_s') or 0)>.5 or safe.get('estop')
            or safe.get('actuation_enabled') is not True
            or not obs.get('camera_ok',{}).get('front')):return False
    for axis in ('roll','pitch'):
        value=pose.get(axis)
        if type(value) not in (int,float) or not math.isfinite(value) or abs(value)>12:return False
    return True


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


GUARDED_SKILLS = frozenset({'hold', 'wait', 'remember', 'move_body', 'nudge_body', 'turn_body', 'look_at_point', 'travel_world', 'align_to_class', 'bump_flare'})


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
        self.recovery_attempts = {}
        self.recovery_events = []
        self.phase_budget = 0
        self.progress_watch = ProgressWatch()
        self.recovery_hold = False
        self.recovery_strategy = None
        self.verify_mode = 'forward'
        self.lookback_frames = 0
        self.recovery_waypoint = None

    def _phase(self, value):
        if self.phase != value:
            self.phase, self.phase_steps, self.idle_steps = value, 0, 0
            self.progress_watch.reset()
            self.recovery_hold = False
            self.recovery_strategy = None
            self._budget_override = None
            self.recovery_waypoint = None

    def _new_frame(self, obs):
        # A cached detection cannot count as a second independent observation.
        stamps = obs.get('detection_stamps', {})
        if obs.get('primary_vision'):
            assessment = obs.get('visual_assessment', {})
            frame = assessment.get('frame_ids', {}).get('front')
            visual = assessment.get('gate') or {}
            stamps = {'front_left': frame} if frame else (
                {visual.get('camera', 'front_left'): visual.get('stamp')} if visual else {})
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
        if self.recovery_waypoint and math.dist((x,y,z),self.recovery_waypoint)<=.15:
            self.recovery_waypoint=None
        pair = front_pair(obs)
        new_frame = self._new_frame(obs)
        g, c = self.gate, self.cfg
        phase_before = self.phase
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
            elif x >= self.exit_x and self.exit_commanded and self.cross_started and self.cross_valid:
                if self.cfg.get('crossing_completion')=='entry_permit_and_odometry':
                    if (obs.get('pose',{}).get('valid') and (obs['pose'].get('stamp_age_s') or 0)<=.5
                            and not obs.get('safety',{}).get('estop')
                            and obs.get('safety',{}).get('actuation_enabled') is True):
                        self.gate_passed=True
                        self._phase('observe')
                else:self._phase('verify')
        elif self.phase == 'verify':
            if self.verify_mode == 'look_back' and abs(wrap(yaw-math.degrees(math.atan2(g['y']-y,g['x']-x)))) <= 4:
                self.verify_mode = 'inspect_back'
            if self.verify_mode == 'inspect_back' and new_frame:
                v = obs.get('visual_assessment', {}).get('gate') or {}
                visible = (v.get('visible') is True and v.get('certainty') in ('high','medium')
                           and len(v.get('post_centers') or []) == 2
                           and .06 <= v['post_centers'][1]-v['post_centers'][0] <= .98)
                if x >= self.exit_x and self.cross_started and self.cross_valid and visible:
                    self.lookback_frames += 1
                else:
                    self.lookback_frames = 0
                if self.lookback_frames >= 2:
                    self.verify_mode = 'restore_heading'
            elif self.verify_mode == 'restore_heading' and abs(yaw) <= 4:
                self.gate_passed = True
                self._phase('observe')
            elif self.verify_mode == 'forward' and new_frame:
                if obs.get('primary_vision'):
                    visual = obs.get('visual_assessment', {}).get('gate') or {}
                    # Unknown is not visual proof of absence. A model judgment
                    # replaces detector labels; YOLO cannot veto it.
                    clear = visual.get('visible') is False and visual.get('certainty') in ('high','medium')
                else:
                    clear = not any(d.get('class') in ('gate_red_stick', 'gate_green_stick')
                        for k, ds in obs.get('detections', {}).items() if k.startswith('front')
                        for d in ds if (d.get('conf') or 0) >= .6)
                if x >= self.exit_x and self.cross_started and self.cross_valid and clear:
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
        if self.phase == phase_before and not self.failure:
            self._recover_budget(obs)
        return self._context(obs)

    def _progress_score(self, obs):
        x,y,z,yaw = map_pose(obs)
        if self.phase == 'dive':return -abs(z-self.cfg['search_depth_m'])
        if self.phase == 'transit':return x-abs(y-self.cfg['bypass_y'])-4*abs(z-self.cfg['search_depth_m'])
        if self.phase == 'acquire':return -math.hypot(x-self.cfg['staging_x'], y-self.gate['y'])
        if self.phase == 'align':return 3*self.aligned_frames-abs(y-self.gate['y'])-4*abs(z-self.cfg['crossing_depth_m'])-abs(yaw)/180
        if self.phase == 'cross':return x
        if self.phase == 'verify':
            if self.verify_mode == 'look_back':return -abs(wrap(yaw-180))/10
            if self.verify_mode == 'restore_heading':return -abs(yaw)/10
            return 3*(self.lookback_frames if self.verify_mode=='inspect_back' else self.exit_frames)
        return x+3*self.observed_frames

    def _recover_budget(self, obs):
        if self.phase in ('failed', 'complete'):
            return
        base = int(self.cfg['stage_steps'].get(self.phase, 10))
        cfg = self.cfg.get('recovery', {})
        increment = int(cfg.get('extra_steps', {}).get(self.phase, base))
        attempt = self.recovery_attempts.get(self.phase, 0)
        limit = base + attempt*increment
        if getattr(self, '_budget_override', None) and self._budget_override[0] == self.phase:
            limit = self._budget_override[1]
        self.phase_budget = limit
        enabled = cfg.get('enabled', False)
        stalled = self.progress_watch.observe((self.phase,self.verify_mode), self.phase_steps,
            self._progress_score(obs), int(cfg.get('stall_steps', 6))) if enabled else False
        if self.phase_steps < limit and not stalled:
            return
        maximum = int(cfg.get('max_attempts_per_stage', 2)) if enabled else 0
        if attempt >= maximum:
            self.failure = f'{self.phase} stage budget and {attempt} recovery attempts exhausted'
            self._phase('failed')
            return
        self.recovery_attempts[self.phase] = attempt + 1
        # A retry always gets its full allowance, even when triggered by a stall.
        self.phase_budget = max(limit, self.phase_steps) + increment
        self._budget_override = (self.phase, self.phase_budget)
        strategies = {'align':'hold_restore_heading_then_scan_and_review',
            'verify':'hold_clear_stern_then_look_back', 'cross':'hold_then_continue_validated_crossing',
            'dive':'hold_then_restore_depth', 'transit':'hold_then_restore_bypass',
            'acquire':'hold_then_reacquire_staging'}
        self.recovery_strategy = strategies.get(self.phase,'hold_then_refresh_observation')
        self.recovery_events.append({'phase': self.phase, 'attempt': attempt+1,
            'at_step': self.phase_steps, 'new_limit': self.phase_budget,
            'trigger':'no_progress' if stalled else 'step_budget',
            'strategy':self.recovery_strategy,
            'reason':'Reobserve and recover without declaring an unverified checkpoint.'})
        if self.phase == 'align':self.scan_index += 1
        if self.phase == 'verify' and cfg.get('verify_lookback', False):
            self.verify_mode = 'look_back'
            self.lookback_frames = 0
        if self.phase in ('transit','acquire'):
            x,y,_,_=map_pose(obs)
            candidates=[(x,y-.5,self.cfg['search_depth_m']),
                        (x,y+.5,self.cfg['search_depth_m']),
                        (x-.4,y,self.cfg['search_depth_m'])]
            for target in candidates:
                candidate=self._move(obs,target,'Recovery: use a checked local detour before rejoining the corridor.')
                if not self.violation(candidate,obs,candidate):
                    self.recovery_waypoint=target
                    self.recovery_events[-1]['waypoint']=list(target)
                    break
        self.recovery_hold = True
        self.progress_watch.reset()
        self.idle_steps = 0

    def _rotation_clear(self, obs):
        x,y,z,_ = map_pose(obs)
        radius = math.hypot(self.vehicle['half_length_m'], self.vehicle['radius_m'])+.15
        pool = self.survey['pool']
        if (x-radius < self.gate['x']+self.gate['x_error_m']+.1
                or not pool['x_min']+radius <= x <= pool['x_max']-radius
                or not pool['y_min']+radius <= y <= pool['y_max']-radius
                or abs(z-self.cross_depth_m) > .15):return False
        return all(math.hypot(x-ob['x'],y-ob['y']) >= radius+ob['radius_m']+ob['error_m']
                   for ob in self.survey.get('obstacles', []))

    @property
    def exit_x(self):
        if self.cfg.get('crossing_completion')=='entry_permit_and_odometry':
            return self.gate['x']+float(self.cfg.get('passage_exit_offset_m',1.0))
        return self.clearance_x

    @property
    def clearance_x(self):
        return self.gate['x'] + self.gate['x_error_m'] + self.vehicle['half_length_m'] + .2

    @property
    def exit_goal_x(self):
        # Command beyond the evidence line so a 10cm arrival residual cannot
        # make a completed crossing oscillate around its verification boundary.
        return self.exit_x + .20

    def _context(self, obs):
        self.context = {
            'profile': self.profile['name'], 'phase': self.phase,
            'stage_budget': (self._budget_override[1] if getattr(self,'_budget_override',None) and self._budget_override[0]==self.phase else int(self.cfg['stage_steps'].get(self.phase,10))),
            'recovery_strategy':self.recovery_strategy,
            'recovery_hold':self.recovery_hold,
            'no_progress_steps':max(0,self.phase_steps-self.progress_watch.last_progress_step),
            'verification_mode':self.verify_mode,
            'lookback_frames':self.lookback_frames,
            'recovery_attempt': self.recovery_attempts.get(self.phase, 0),
            'recovery_events': list(self.recovery_events),
            'phase_steps': self.phase_steps, 'gate_passed': self.gate_passed,
            'alignment_frames': self.aligned_frames, 'exit_frames': self.exit_frames,
            'gate_pair': front_pair(obs),
            'gate_review': self.last_gate_review,
            'entry_authority': self.entry_authority,
            'observation_done': self.observation_done, 'failure': self.failure,
            'poolside_survey': self.survey,
            'allowed_skills': ['hold', 'wait', 'remember', 'move_body', 'nudge_body', 'turn_body', 'look_at_point'],
            'max_translation_m': self.max_step(obs),
            'long_motion_ready':long_motion_ready(obs),
            'crossing_exit_map_x': round(self.exit_x, 2),
            'vehicle_clearance_map_x':round(self.clearance_x,2),
            'crossing_completion':self.cfg.get('crossing_completion','visual_verification'),
            'phase_route':{'bypass_map_y':self.cfg['bypass_y'],
                'transit_end_map_x':self.cfg['transit_end_x'],'staging_map_x':self.cfg['staging_x'],
                'gate_center_map_y':self.gate['y'],'search_depth_m':self.cfg['search_depth_m'],
                'crossing_depth_m':self.cross_depth_m,'entry_stop_map_x':self.cfg['staging_x']+.25},
            'distance_authority':'agent chooses any safe length up to max_translation_m; recommendation is guidance',
            'last_override': self.last_override,
            'rule': 'The framework owns phase transitions. Choose your own safe action length within max_translation_m and this stage corridor; recommended_action is guidance, not an exact command.',
            'recommended_action': self.recommend(obs).to_dict(),
        }
        return dict(self.context)

    def max_step(self, obs):
        try:
            x = map_pose(obs)[0]
        except (ValueError, TypeError, KeyError):
            return 0
        default=1.5 if self.phase in ('transit','observe') and x<12 else .5
        configured=float(self.cfg.get('max_translation_m',{}).get(self.phase,default))
        if motion_policy(self.cfg).get('enabled') and not long_motion_ready(obs):
            configured=min(configured,3.)
        return min(float(obs.get('safety', {}).get('limits', {}).get('max_step_m',3)),configured)

    def review_eligible(self, obs, *, completed_call=False):
        cfg = self.profile.get('gate_review') or {}
        if (not cfg.get('enabled') or self.phase != 'align' or self.failure or self.recovery_hold
                or self.review_calls >= int(cfg.get('max_calls', 2)) + self.recovery_attempts.get('align',0) + int(completed_call)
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
        vector=[round(math.cos(a)*dx+math.sin(a)*dy,3),
                round(-math.sin(a)*dx+math.cos(a)*dy,3),round(dz,3)]
        length=math.sqrt(sum(v*v for v in vector))
        if length>step:
            # Independent millimetre rounding can push a 3D step above the
            # executor's exact norm limit. Reserve one quantization unit.
            scale=max(0.,step-.001)/length
            vector=[round(v*scale,3) for v in vector]
        return action('move_body', dict(zip(('dx','dy','dz','dyaw'),[*vector,0])), thought)

    def recommend(self, obs):
        try:
            x, y, z, yaw = map_pose(obs)
        except (ValueError, TypeError, KeyError):
            return action('hold', {}, 'Hold: a reliable pose is unavailable.')
        c, g, phase = self.cfg, self.gate, self.phase
        if self.recovery_hold and not self.failure:
            return action('hold',{},'Recovery: stop before refreshing observations and changing strategy.')
        if self.failure or phase == 'failed':
            return Decision(kind='final', status='failure', report=self.failure,
                            thought='Failure: the phase requirements could not be satisfied.')
        if self.recovery_waypoint and phase in ('transit','acquire'):
            return self._move(obs,self.recovery_waypoint,'Recovery: follow the checked local detour before rejoining the corridor.')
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
            if self.recovery_attempts.get('align',0)>=2 and abs(x-c['staging_x'])>.2:
                return self._move(obs,(c['staging_x'],g['y'],c['crossing_depth_m']),'Recovery: reacquire the staging pose before requesting another gate review.')
            if abs(z-c['crossing_depth_m']) > .15:
                return self._move(obs, (x, y, c['crossing_depth_m']), 'Align: adjust to the opening depth without moving forward.')
            if abs(y-g['y']) > .10:
                return self._move(obs, (x, g['y'], z), 'Align: correct lateral displacement toward the gate centre.')
            pair = front_pair(obs)
            if self.recovery_attempts.get('align',0) and abs(yaw)>5:
                return action('turn_body',{'dyaw':round(max(-20.,min(20.,-yaw)),2)},'Recovery: restore gate-normal heading before rescanning.')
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
            target_x=(self.clearance_x+.2 if motion_policy(self.cfg).get('clear_gate_in_one_route') else self.exit_goal_x)
            if x >= target_x:
                return action('wait', {'duration_s': .3}, 'Cross: stern clearance reached; wait for the verification transition.')
            return self._move(obs, (min(target_x, x+self.max_step(obs)), self.cross_y_m, self.cross_depth_m), 'Cross: advance through the validated opening toward the straight clearance target, preserving depth and heading.')
        if phase == 'verify':
            if self.verify_mode in ('look_back','restore_heading'):
                if not self._rotation_clear(obs):
                    if abs(yaw) > 4:
                        return action('hold',{},'Recovery: rotation clearance lost; hold for a fresh safe pose.')
                    target_x=min(self.exit_x+2, self.survey['pool']['x_max']-.8, x+.4)
                    if target_x-x < .03:return action('hold',{},'Recovery: no clear rotation position is available.')
                    return self._move(obs,(target_x,self.cross_y_m,self.cross_depth_m),
                        'Recovery: advance clear of the gate and obstacle envelopes before looking back.')
                point=(g['x'],g['y']) if self.verify_mode=='look_back' else (x+5,y)
                return action('look_at_point',{'x':point[0],'y':point[1],'frame':'map','allow_behind':True},
                    'Recovery: look directly at the surveyed gate, then restore the travel heading.')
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

    def _flexible_route_error(self,start,end):
        c,g=self.cfg,self.gate
        if self.phase=='transit':
            overlap=float(motion_policy(c).get('transit_boundary_overlap_m',.2))
            if not start[0]-.05<=end[0]<=min(c['transit_end_x']+overlap,c['staging_x']+.25):
                return 'transit endpoint leaves its progress region'
            if abs(end[1]-c['bypass_y'])>max(.5,abs(start[1]-c['bypass_y'])-.05):
                return 'transit must join or remain in the bypass corridor'
        elif self.phase=='acquire':
            if end[0]<start[0]-.05 or end[0]>c['staging_x']+.25:
                return 'acquire endpoint leaves staging region'
            if end[0]<c['staging_x']-.4 and abs(end[1]-c['bypass_y'])>max(.5,abs(start[1]-c['bypass_y'])-.05):
                return 'early acquire motion must remain in the bypass corridor'
            if end[0]>=c['staging_x']-.4:
                low,high=sorted((c['bypass_y'],g['y']))
                if not low-.35<=end[1]<=high+.35:return 'acquire endpoint leaves lateral approach corridor'
        elif self.phase=='cross':
            if not start[0]+.02<=end[0]<=self.clearance_x+.201:
                return 'crossing endpoint leaves the permitted straight exit region'
            if abs(end[1]-self.cross_y_m)>float(c.get('cross_centerline_tolerance_m',.15)):return 'crossing must retain the entry centreline'
        return ''

    def violation(self, d, obs, reference, *, min_depth_m=.35):
        safety, pose = obs.get('safety', {}), obs.get('pose', {})
        if (not pose.get('valid') or (pose.get('stamp_age_s') or 0) > .5 or
                safety.get('estop') or safety.get('actuation_enabled') is False):
            return 'safety observation invalid'
        if not obs.get('camera_ok', {}).get('front'):
            return 'front frame unavailable'
        if self.recovery_hold and d.skill != 'hold':return 'recovery requires a successful hold first'
        if d.kind == 'final':
            if d.status=='failure' and self.cfg.get('recovery',{}).get('enabled') and not self.failure:
                return 'model requested early failure; framework recovery is still available'
            return '' if d.status == 'failure' or (self.phase == 'complete' and
                        self.gate_passed and self.observation_done and reference.kind == 'final') else 'success lacks phase evidence'
        if d.skill in ('hold', 'wait', 'remember'):
            if d.skill == 'wait' and float(d.params.get('duration_s', 0)) > 2:
                return 'wait exceeds 2s'
            return 'idle budget exceeded' if self.idle_steps >= 2 and reference.skill not in ('hold', 'wait') else ''
        if d.skill=='look_at_point':
            p=d.params;r=reference.params
            if (self.phase!='verify' or self.verify_mode not in ('look_back','restore_heading')
                    or reference.skill!='look_at_point' or not self._rotation_clear(obs)):
                return 'look-at is only allowed in the cleared verification area'
            if p.get('frame')!='map' or p.get('allow_behind') is not True:
                return 'verification look-at requires explicit map frame and look-back permission'
            try:error=math.hypot(float(p['x'])-r['x'],float(p['y'])-r['y'])
            except (TypeError,ValueError,KeyError):return 'invalid look-at target'
            return '' if error<=.03 else 'look-at target differs from verification target'
        if d.skill == 'turn_body' and self.phase=='verify':
            if (self.verify_mode not in ('look_back','restore_heading') or not self._rotation_clear(obs)
                    or reference.skill!='turn_body'):return 'verification rotation clearance unavailable'
            delta=float(d.params.get('dyaw',0));expected=float(reference.params.get('dyaw',0))
            return '' if 0 < abs(delta) <= 20 and delta*expected>0 and abs(delta)<=abs(expected)+1 else 'turn leaves verification target'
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
        if length > self.max_step(obs)+1e-6 or length < .03:
            return 'phase translation limit'
        pool, v = self.survey['pool'], self.vehicle
        # Body increments are rounded to millimetres in _move. Allow that
        # quantization at the depth boundary, not extra physical clearance.
        if not (min_depth_m-.001 <= end[2] <= pool['bottom_z']-pool['depth_error_m']-v['half_height_m']-.15+.001):
            return 'depth clearance'
        if not (pool['x_min']+.4 <= end[0] <= pool['x_max']-.8 and pool['y_min']+.8 <= end[1] <= pool['y_max']-.8):
            return 'pool boundary'
        if self.phase in ('transit', 'acquire') and abs(end[2]-self.cfg['search_depth_m']) > float(self.cfg.get('search_command_depth_tolerance_m',.035)):
            # A shallow observation pose may need several bounded vertical
            # increments before reaching gate depth. Keep horizontal departure
            # blocked while accepting progress toward the same depth reference.
            vertical_progress = (math.dist(start[:2], end[:2]) <= .015
                and abs(end[2]-self.cfg['search_depth_m'])
                    < abs(start[2]-self.cfg['search_depth_m'])-.02)
            if not vertical_progress:
                return 'search depth must track the fixed absolute reference'
        if self.phase == 'cross' and abs(end[2]-self.cross_depth_m) > float(self.cfg.get('cross_command_depth_tolerance_m',.035)):
            return 'crossing depth must track the fixed entry reference'
        if abs(wrap(end[3]-start[3])) > .1:
            return 'translation must preserve heading'
        # Endpoint must lie on the bounded reference segment, not just anywhere under a step limit.
        vec = [ref[i]-start[i] for i in range(3)]
        norm2 = sum(t*t for t in vec)
        t = sum((end[i]-start[i])*vec[i] for i in range(3))/(norm2 or 1)
        error = math.sqrt(sum((end[i]-start[i]-t*vec[i])**2 for i in range(3)))
        flexible=(self.cfg.get('agent_selects_distance',False) and self.phase in ('transit','acquire','cross')
                  and not self.recovery_waypoint and reference.skill in ('move_body','nudge_body')
                  and (self.phase=='cross' and self.cross_started
                       or self.phase!='cross' and abs(start[2]-self.cfg['search_depth_m'])<=.15))
        if flexible:
            route_error=self._flexible_route_error(start,end)
            if route_error:return route_error
        elif not .03 <= t <= 1.05 or error > .10:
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
        if self.recovery_hold and decision.skill=='hold' and result.get('success'):
            self.recovery_hold=False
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
        if self.phase == 'verify' and decision.skill in ('move_body','nudge_body','turn_body','look_at_point') and not result.get('success'):
            self.failure='verification maneuver failed; passage remains unverified'
        if self.phase == 'cross' and not result.get('success'):
            self.cross_valid = False
            self.failure = 'crossing skill failed; passage cannot be certified'
