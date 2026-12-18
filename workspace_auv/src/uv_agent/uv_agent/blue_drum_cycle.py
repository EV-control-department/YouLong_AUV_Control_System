"""Three verified gate traversals with two visually confirmed blue-drum hovers.

The middle gate leg uses a virtual map rotated by 180 degrees; all actual skills
remain current-body increments. Scene truth is never read by this coordinator.
"""
from copy import deepcopy
from dataclasses import replace
import math

from .mission_guard import MissionGuard, action, front_pair, map_pose, wrap, segment_distance, long_motion_ready, motion_policy
from .policy import Decision
from .recovery import ProgressWatch


class BlueDrumCycle:
    def __init__(self, profile):
        self.profile = deepcopy(profile)
        self.survey = self.profile['survey']
        self.cfg = self.profile['mission']
        self.hover_depth = float(self.cfg.get('blue_hover_depth_m', .2))
        self.vehicle = self.profile['vehicle']
        self.gate = self.survey['gate']
        self.leg = MissionGuard(self.profile)
        self.leg_number = 1
        self.direction = 1
        self.mode = 'gate'
        self.traversals = 0
        self.deliveries = 0
        self.blue_hint = None
        self.blue_candidate = None
        self.blue_frames = 0
        self.last_blue_stamp = None
        self.mode_steps = 0
        self.search_index = 0
        self.failure = ''
        self.context = {}
        self.last_gate_review = None
        self.mode_recoveries = {}
        self.recovery_events = []
        self.progress_watch = ProgressWatch()
        self.recovery_hold = False
        self.mode_budget = None
        self.recovery_strategy = None
        self.last_blue_target = None
        self.last_blue_seen_step = None
        self.blue_visible = False
        self.use_coarse_search = False
        self.reobserve_target = None
        self.world_travel_failures = 0
        self.alignment_failures = 0
        self.last_blue_completion=None

    @property
    def phase(self):
        if self.failure:
            return 'failed'
        if self.mode == 'gate':
            return self.leg.phase
        return self.mode

    @property
    def phase_steps(self):
        return self.leg.phase_steps if self.mode == 'gate' else self.mode_steps

    def _virtual(self, obs):
        if self.direction == 1:
            return obs
        transformed = deepcopy(obs)
        x, y, z, yaw = map_pose(obs)
        transformed['pose'].update(x=2*self.gate['x']-x, y=2*self.gate['y']-y,
                                  z=z, yaw=wrap(yaw-180), origin=[0,0,0,0])
        # Only the internal canonical matcher swaps identities; original
        # detector classes in the model observation/log are preserved.
        for ds in transformed.get('detections', {}).values():
            for d in ds:
                if d.get('class') == 'gate_green_stick':d['class']='gate_red_stick'
                elif d.get('class') == 'gate_red_stick':d['class']='gate_green_stick'
        transformed.pop('gate_evidence', None)
        return transformed

    def _map_decision(self, decision):
        if (self.direction!=-1 or decision.skill not in ('look_at_point','travel_world')
                or decision.params.get('frame','map')!='map'):return decision
        params=dict(decision.params)
        if any(type(params.get(k)) not in (int,float) or not math.isfinite(params[k]) for k in ('x','y')):return decision
        params['x']=2*self.gate['x']-params['x']
        params['y']=2*self.gate['y']-params['y']
        return replace(decision,params=params)

    def _travel_violation(self, decision, obs, reference):
        p=decision.params;r=reference.params;x,y,z,_=map_pose(obs)
        safe=obs.get('safety',{});pose=obs.get('pose',{})
        if (not pose.get('valid') or (pose.get('stamp_age_s') or 0)>.5
                or safe.get('estop') or safe.get('actuation_enabled') is not True
                or not obs.get('camera_ok',{}).get('front')):return 'fresh safe observation required for world travel'
        if (self.mode!='blue_hover' or reference.skill!='travel_world'
                or p.get('frame','map')!='map'):return 'world travel is restricted to the checked blue search route'
        try:
            start=(x,y,z);end=tuple(float(p[k]) for k in ('x','y','z'))
            ref=tuple(float(r[k]) for k in ('x','y','z'))
        except (TypeError,ValueError,KeyError):return 'invalid absolute travel target'
        distance=math.dist(start,end)
        maximum=self._world_step(obs)
        if not .03<=distance<=maximum+.005:return 'world travel distance limit'
        # Allow a shorter point on the same checked route, never a new route.
        vec=[ref[i]-start[i] for i in range(3)];norm=sum(v*v for v in vec)
        t=sum((end[i]-start[i])*vec[i] for i in range(3))/(norm or 1)
        if not .02<=t<=1.02 or math.dist(end,tuple(start[i]+t*vec[i] for i in range(3)))>.08:
            return 'world travel leaves current search route'
        if abs(z-self.hover_depth)>.06 or abs(end[2]-self.hover_depth)>.025:return 'world travel requires observation depth first'
        pool=self.survey['pool'];radius=math.hypot(self.vehicle['half_length_m'],self.vehicle['radius_m'])+.15
        if x-radius < self.gate['x']+self.gate['x_error_m']+.1:return 'world travel rotation is too close to gate'
        if not (pool['x_min']+radius<=x<=pool['x_max']-radius and pool['y_min']+radius<=y<=pool['y_max']-radius):return 'world travel rotation violates pool boundary'
        if not (self.leg.clearance_x<=end[0]<=pool['x_max']-.8 and pool['y_min']+.8<=end[1]<=pool['y_max']-.8):return 'world travel destination leaves post-gate area'
        for ob in self.survey.get('obstacles',[]):
            if math.hypot(x-ob['x'],y-ob['y']) < radius+ob['radius_m']+ob['error_m']:return 'world travel rotation intersects obstacle envelope'
            if segment_distance(start,end,(ob['x'],ob['y'])) < ob['radius_m']+ob['error_m']+self.vehicle['radius_m']+.15:return 'world travel path intersects obstacle envelope'
        return ''

    def _world_step(self,obs):
        policy=motion_policy(self.cfg)
        maximum=float(policy.get('world_travel_max_m',2.5))
        if policy.get('enabled') and not long_motion_ready(obs):maximum=min(maximum,2.5)
        return min(maximum,float(obs.get('safety',{}).get('limits',{}).get('max_step_m',3)))

    def _turn_limit(self,obs):
        maximum=min(180.,float(motion_policy(self.cfg).get('turn_max_deg',20.)))
        if motion_policy(self.cfg).get('enabled') and not long_motion_ready(obs):maximum=min(maximum,20.)
        return maximum

    def _new_leg(self, direction, obs):
        self.direction = direction
        self.leg_number += 1
        profile = deepcopy(self.profile)
        if direction == -1:
            s = profile['survey'];g = self.gate
            s['pool']['x_min'],s['pool']['x_max'] = 2*g['x']-s['pool']['x_max'], 2*g['x']-s['pool']['x_min']
            s['pool']['y_min'],s['pool']['y_max'] = 2*g['y']-s['pool']['y_max'], 2*g['y']-s['pool']['y_min']
            for ob in s.get('obstacles',[]):
                ob['x'],ob['y'] = 2*g['x']-ob['x'],2*g['y']-ob['y']
            profile['mission'].update(search_depth_m=self.cfg['crossing_depth_m'],
                bypass_y=g['y'],staging_x=g['x']-3.,transit_end_x=g['x']-5.)
        else:
            profile['mission']['staging_x'] = map_pose(obs)[0]
        self.leg = MissionGuard(profile)
        self.leg.phase = 'acquire' if direction == -1 else 'align'
        self.mode,self.mode_steps = 'gate',0

    def _clearance_pending(self,obs):
        return (self.leg.cfg.get('crossing_completion')=='entry_permit_and_odometry'
                and self.mode in ('blue_hover','turn_to_forward') and self.leg.gate_passed
                and map_pose(self._virtual(obs))[0]<self.leg.clearance_x)

    def _clearance_action(self,obs):
        virtual=self._virtual(obs);x,y,z,yaw=map_pose(virtual)
        return self.leg._move(virtual,(self.leg.clearance_x+.2,self.leg.cross_y_m,self.leg.cross_depth_m),
            'Depart gate: the odometry milestone is accepted; continue straight at crossing depth until the vehicle can turn or change depth.')

    def _remember_blue(self, obs):
        target = self.survey['target_area']
        for obj in obs.get('objects',[]):
            if obj.get('class') != 'blue_drump':continue
            q = obj.get('localization') or {}
            if self.use_coarse_search and (q.get('localization_quality') or 0)<.35:
                continue
            world = obj.get('world') or []
            if (len(world) == 3 and (q.get('localization_quality') or 0) >= .08
                    and (q.get('support_ratio') or 0) >= .6
                    and (q.get('effective_baseline_m') or 0) >= .5
                    and (q.get('ray_residual_m') or 0) <= .8
                    and all(isinstance(v,(int,float)) and math.isfinite(v) for v in world)
                    and self.gate['x']+2 < world[0] < self.survey['pool']['x_max']-.7
                    and 1.1 < world[2] < self.survey['pool']['bottom_z']+.2
                    and math.hypot(world[0]-target['x'],world[1]-target['y']) <= target['error_m']+2):
                strong=q['localization_quality'] >= .35
                previous=self.blue_candidate
                if strong or (previous and math.dist(previous,world)<=.75):
                    if strong:self.use_coarse_search=False
                    self.blue_hint = {'world':list(world),'source':'historical_geometry_search_hint',
                                      'quality':q['localization_quality'],
                                      'uncertainty_m':max(.5,2*(q.get('ray_residual_m') or 0)),
                                      'tentative':not strong}
                self.blue_candidate=list(world)

    def alignment_allowed(self,obs):
        v=(obs.get('visual_assessment') or {}).get('blue_drum') or {}
        pose=obs.get('pose',{});safe=obs.get('safety',{})
        return (self.mode=='blue_hover' and self.alignment_failures<2 and not self.recovery_hold
                and not self._clearance_pending(obs) and pose.get('valid')
                and (pose.get('stamp_age_s') or 0)<=.5 and not safe.get('estop')
                and safe.get('actuation_enabled') is True and obs.get('camera_ok',{}).get('down')
                and abs(map_pose(obs)[2]-self.hover_depth)<=.06
                and v.get('visible') is True and v.get('camera')=='down_left'
                and v.get('certainty')=='high' and len(v.get('center',[]))==2
                and bool(self._tracked_blue_view(obs))
                and (not self.profile.get('blue_review',{}).get('enabled') or v.get('source')=='focused_vlm'))

    def _blue_view_region(self, obs):
        target=self.survey['target_area']
        x,y,_,_=map_pose(obs)
        radius=float(target['error_m'])+2.0
        # This is a coarse survey plus a generous down-camera footprint;
        # it rejects impossible remote sightings, never establishes identity.
        plausible=math.hypot(x-target['x'],y-target['y'])<=radius
        hint=(self.blue_hint or {}).get('world')
        if hint and not self.use_coarse_search:
            plausible=plausible or math.hypot(x-hint[0],y-hint[1])<=2.0
        return dict(center=[target['x'],target['y']],radius_m=radius,
                    current_down_sighting_plausible=plausible)

    def _tracked_blue_view(self, obs):
        if not self._blue_view_region(obs)['current_down_sighting_plausible']:
            return None
        return self._blue_view(obs)

    @staticmethod
    def _blue_view(obs):
        if obs.get('primary_vision'):
            v = obs.get('visual_assessment', {}).get('blue_drum')
            if not v or not v['visible'] or v['certainty'] not in ('high', 'medium') or 'center' not in v:
                return None
            return dict(camera=v['camera'], u=v['center'][0], v=v['center'][1],
                        stamp=v['stamp'], source=v.get('source','primary_vlm'), overhead=v.get('overhead', False) and v['certainty']=='high' and (not v.get('clipped',False) or v.get('clipped_center_supported',False)),
                        clipped=v.get('clipped',False),edge=v.get('edge','none'))
        candidates=[]
        for camera,ds in obs.get('detections',{}).items():
            if not camera.startswith('down'):continue
            for d in ds:
                b=d.get('bbox')
                if d.get('class')=='blue_drump' and (d.get('conf') or 0)>=.6 and b:
                    candidates.append(((b[2]-b[0])*(b[3]-b[1]),camera,b))
        if not candidates:return None
        _,camera,b=max(candidates)
        return {'camera':camera,'u':(b[0]+b[2])/2,'v':(b[1]+b[3])/2,
                'stamp':obs.get('detection_stamps',{}).get(camera)}

    def update(self, obs):
        self._remember_blue(obs)
        mode_before = self.mode
        if self.reobserve_target and math.dist(map_pose(obs)[:3],self.reobserve_target)<=.04:
            self.reobserve_target=None
        if self.mode == 'gate':
            self.leg.update(self._virtual(obs))
            if self.leg.failure:self.failure=self.leg.failure
            elif self.leg.phase == 'observe' and self.leg.gate_passed:
                self.traversals += 1
                if self.direction == 1:
                    self.mode,self.mode_steps,self.blue_frames='blue_hover',0,0
                else:
                    self.mode,self.mode_steps='turn_to_forward',0
        elif self.mode == 'blue_hover':
            blue=self._tracked_blue_view(obs)
            self.blue_visible=bool(blue)
            if blue:
                x,y,_,yaw=map_pose(obs);a=math.radians(yaw)
                dx,dy=-.7*(blue['v']-.5),.7*(blue['u']-.5)
                self.last_blue_target=(x+math.cos(a)*dx-math.sin(a)*dy,
                    y+math.sin(a)*dx+math.cos(a)*dy,self.hover_depth)
                self.last_blue_seen_step=self.mode_steps
            if (blue and abs(blue['u']-.5)<=.12 and abs(blue['v']-.5)<=.12
                    and abs(map_pose(obs)[2]-self.hover_depth)<=.08
                    and (not obs.get('primary_vision') or blue.get('overhead'))):
                if blue['stamp'] is not None and blue['stamp']!=self.last_blue_stamp:
                    self.blue_frames += 1;self.last_blue_stamp=blue['stamp']
            else:self.blue_frames=0
            if self.blue_frames>=2:
                self._accept_blue_checkpoint('visual_frames')
        elif self.mode in ('turn_to_return','turn_to_forward'):
            target = 180 if self.mode=='turn_to_return' else 0
            if abs(wrap(target-map_pose(obs)[3]))<=float(motion_policy(self.cfg).get('turn_finish_tolerance_deg',4.)):
                if target==180:
                    self.direction=-1
                    self.mode,self.mode_steps='return_departure',0
                else:
                    self._new_leg(1,obs)
        elif self.mode=='return_departure':
            x,y,_,_=map_pose(obs)
            if x <= self.gate['x']+4.65 and abs(y-self.gate['y'])<=.2:
                self._new_leg(-1,obs)
        if self.mode != mode_before:
            self.progress_watch.reset()
            self.recovery_hold=False
            self.mode_budget=None
            self.recovery_strategy=None
            self.last_blue_target=None
            self.last_blue_seen_step=None
            self.reobserve_target=None
            self.world_travel_failures=0
            self.alignment_failures=0
        if self.mode == mode_before and not self.failure and self.mode not in ('gate', 'complete'):
            self._recover_mode_budget(obs)
        return self._context(obs)

    def _accept_blue_checkpoint(self,basis,result=None):
        self.deliveries+=1
        self.last_blue_completion={'basis':basis,'checkpoint':self.deliveries,
                                   'alignment_result':result}
        self.mode,self.mode_steps=('complete' if self.deliveries>=2 else 'turn_to_return'),0
        self.progress_watch.reset();self.recovery_hold=False;self.recovery_strategy=None
        self.mode_budget=None;self.last_blue_target=None;self.last_blue_seen_step=None
        self.reobserve_target=None;self.world_travel_failures=0;self.alignment_failures=0

    def _recover_mode_budget(self, obs):
        base = 65 if self.mode == 'blue_hover' else 20
        key = (self.mode, self.traversals, self.deliveries)
        attempt = self.mode_recoveries.get(key, 0)
        cfg = self.cfg.get('recovery', {})
        x,y,z,yaw=map_pose(obs)
        if self.mode.startswith('turn_to_'):
            target=180 if self.mode=='turn_to_return' else 0
            score=-abs(wrap(target-yaw))/10
            key_watch=key
        elif self.mode=='return_departure':
            score=-math.dist((x,y,z),(self.gate['x']+4.5,self.gate['y'],self.hover_depth))
            key_watch=key
        else:
            blue=self._tracked_blue_view(obs)
            if abs(z-self.hover_depth)>.06:
                score=-abs(z-self.hover_depth);key_watch=(*key,'depth')
            elif blue:
                score=3*self.blue_frames-math.hypot(blue['u']-.5,blue['v']-.5)
                key_watch=(*key,'visible')
            else:
                hint=None if self.use_coarse_search else (self.blue_hint or {}).get('world')
                target=hint or (self.survey['target_area']['x'],self.survey['target_area']['y'])
                score=-math.hypot(x-target[0],y-target[1]);key_watch=(*key,'search',self.search_index)
        stalled=self.progress_watch.observe(key_watch,self.mode_steps,score,
            int(cfg.get('stall_steps',6))) if cfg.get('enabled') else False
        limit=self.mode_budget or base*(1+attempt)
        if self.mode_steps < limit and not stalled:return
        maximum = int(cfg.get('max_attempts_per_stage', 2)) if cfg.get('enabled', False) else 0
        if attempt >= maximum:
            self.failure = f'{self.mode} stage budget and {attempt} recovery attempts exhausted'
            return
        self.mode_recoveries[key] = attempt+1
        self.mode_budget=max(limit,self.mode_steps)+base
        self.recovery_strategy=('reobserve_then_expand_search' if attempt==0 else
            'discard_tentative_hint_and_search_coarse_area') if self.mode=='blue_hover' else 'hold_then_resume_bounded_route'
        self.recovery_hold=True
        self.progress_watch.reset()
        self.recovery_events.append({'phase':self.mode, 'attempt':attempt+1,
            'at_step':self.mode_steps, 'new_limit':self.mode_budget,
            'trigger':'no_progress' if stalled else 'step_budget',
            'strategy':self.recovery_strategy,
            'reason':'Continue bounded recovery; unverified checkpoints remain incomplete.'})
        if self.mode == 'blue_hover':
            if self._tracked_blue_view(obs):
                a=math.radians(yaw)
                shift=.12 if attempt==0 else -.12
                self.reobserve_target=(x-math.sin(a)*shift,y+math.cos(a)*shift,self.hover_depth)
                self.recovery_events[-1]['viewpoint_target']=list(self.reobserve_target)
            self.search_index += 1
            self.last_blue_target=None
            self.last_blue_seen_step=None
            if attempt>=1 and (self.blue_hint or {}).get('tentative'):
                self.use_coarse_search=True
                self.blue_hint=None
                self.blue_candidate=None

    def _context(self, obs):
        if self.mode=='gate':
            ctx=self.leg._context(self._virtual(obs))
        else:
            ctx={'phase':self.phase,'phase_steps':self.mode_steps,'failure':self.failure,
                 'allowed_skills':['hold','wait','move_body','turn_body','travel_world'],
                 'max_translation_m':.5}
        if self.mode != 'gate':
            attempts = self.mode_recoveries.get((self.mode, self.traversals, self.deliveries), 0)
            ctx.update(recovery_attempt=attempts, recovery_events=list(self.recovery_events),
                       stage_budget=self.mode_budget or (65 if self.mode=='blue_hover' else 20)*(1+attempts),
                       recovery_strategy=self.recovery_strategy,recovery_hold=self.recovery_hold,
                       no_progress_steps=max(0,self.mode_steps-self.progress_watch.last_progress_step))
        if self._clearance_pending(obs):ctx['max_translation_m']=self.leg.max_step(self._virtual(obs))
        elif self.mode=='blue_hover' and self.recommend(obs).skill=='travel_world':ctx['max_translation_m']=self._world_step(obs)
        if self.mode.startswith('turn_to_'):
            ctx.update(max_turn_deg=self._turn_limit(obs),turn_target_map_yaw_deg=180 if self.mode=='turn_to_return' else 0)
        ctx['long_motion_ready']=long_motion_ready(obs)
        ctx.update(post_gate_clearance_pending=self._clearance_pending(obs),cycle_recovery_events=list(self.recovery_events),phase=self.phase, round=self.deliveries+1,gate_traversals=self.traversals,
                   blue_hover_checkpoints=self.deliveries,travel_direction='forward' if self.direction==1 else 'return',
                   blue_checkpoint_evidence=self.last_blue_completion,
                   gate_passed=self.traversals>=1,observation_done=self.deliveries>=2,
                   poolside_survey=self.survey,blue_target_hint=self.blue_hint,
                   blue_down_view_region=self._blue_view_region(obs),
                   alignment_available=self.alignment_allowed(obs),
                   alignment_updates=200,alignment_cumulative_translation_limit_m=None,
                   alignment_completion='Successful stereo tracking directly accepts this checkpoint; stable image offset is acceptable, no extra centred frames.',
                   alignment_precondition='Current DOWN_LEFT must confirm blue drum with high certainty; host supplies a one-shot permit. No blind search.',
                   blue_alignment_frames=self.blue_frames,
                   gate_review=self.last_gate_review or self.leg.last_gate_review,
                   recommended_action=self.recommend(obs).to_dict())
        if self.mode=='blue_hover' and not self._clearance_pending(obs):
            ctx['allowed_skills']=[*ctx['allowed_skills'],'align_to_class']
        self.context=ctx
        return dict(ctx)

    def recommend(self, obs):
        if self.failure:return Decision(kind='final',status='failure',report=self.failure)
        if self.mode=='gate':return self._map_decision(self.leg.recommend(self._virtual(obs)))
        if self.mode=='complete':
            last=obs.get('last_skill',{})
            if last.get('name')=='hold' and last.get('ok'):
                return Decision(kind='final',status='success',report='Three gate traversals and two blue-drum hover checkpoints verified; no physical payload actuator was used.')
            return action('hold',{},'Hold: both blue-drum hover checkpoints and the return crossing are verified.')
        x,y,z,yaw=map_pose(obs)
        if self.recovery_hold:return action('hold',{},'Recovery: stop and refresh both camera observations before replanning.')
        if self._clearance_pending(obs):return self._clearance_action(obs)
        if self.mode.startswith('turn_to_'):
            target=180 if self.mode=='turn_to_return' else 0
            limit=self._turn_limit(obs)
            delta=max(-limit,min(limit,wrap(target-yaw)))
            return action('turn_body',{'dyaw':round(delta,2)},'Turn in place for the next verified gate traversal.')
        if self.mode=='return_departure':
            return self.leg._move(obs,(self.gate['x']+4.5,self.gate['y'],self.hover_depth),
                'Depart: leave the blue drum at observation depth before descending toward the return gate.')
        if abs(z-self.hover_depth) > .06:
            return self.leg._move(obs,(x,y,self.hover_depth),'Hover: establish the shallow observation depth for a complete down view of the drum.')
        if self.reobserve_target:
            return self.leg._move(obs,self.reobserve_target,'Recovery: take a small checked viewpoint change and reassess the visible drum.')
        blue=self._tracked_blue_view(obs)
        if blue:
            if blue.get('clipped') and abs(blue['u']-.5)<=.12 and abs(blue['v']-.5)<=.12:
                edge=blue.get('edge');dx=.15 if edge=='top' else -.15 if edge=='bottom' else 0
                dy=.15 if edge=='right' else -.15 if edge=='left' else 0
                if dx or dy:
                    a=math.radians(yaw)
                    return self.leg._move(obs,(x+math.cos(a)*dx-math.sin(a)*dy,y+math.sin(a)*dx+math.cos(a)*dy,self.hover_depth),
                        'Track: bring the clipped blue drum fully into the down view before confirming a hover.')
            if abs(blue['u']-.5)<=.12 and abs(blue['v']-.5)<=.12:
                return action('wait',{'duration_s':.3},'Hover: confirm the blue drum is centred in a second down-camera frame.')
            dx,dy=-.7*(blue['v']-.5),.7*(blue['u']-.5)
            a=math.radians(yaw)
            target=(x+math.cos(a)*dx-math.sin(a)*dy,
                    y+math.sin(a)*dx+math.cos(a)*dy,self.hover_depth)
        else:
            lost_steps=self.mode_steps-(self.last_blue_seen_step if self.last_blue_seen_step is not None else -100)
            if self.last_blue_target and lost_steps<=2:
                return action('wait',{'duration_s':.3},'Recovery: briefly reacquire the recently visible blue drum without moving away.')
            if self.last_blue_target and lost_steps<=4:
                if math.dist((x,y,z),self.last_blue_target)>.04:
                    return self.leg._move(obs,self.last_blue_target,'Recovery: use one bounded last-seen image correction, then reacquire.')
            hint=None if self.use_coarse_search else (self.blue_hint or {}).get('world')
            if hint:
                offsets=[(0,0),(.4,0),(.4,.4),(0,.4),(-.4,.4),(-.4,0),(-.4,-.4),(0,-.4),(.4,-.4)]
                dx,dy=offsets[self.search_index%len(offsets)]
                scale=1+self.mode_recoveries.get((self.mode,self.traversals,self.deliveries),0)
                target=(min(self.survey['pool']['x_max']-.8,hint[0]+scale*dx),hint[1]+scale*dy,self.hover_depth)
            else:
                c=self.survey['target_area']
                # Bounded coverage around the coarse target survey; no scene truth.
                offsets=[(0,0),(1,0),(1,1),(0,1),(-1,1),(-1,0),(-1,-1),(0,-1),(1,-1),
                         (2,-1),(2,0),(2,1),(2,2),(1,2),(0,2),(-1,2),(-2,2),
                         (-2,1),(-2,0),(-2,-1),(-2,-2),(-1,-2),(0,-2),(1,-2),(2,-2)]
                dx,dy=offsets[self.search_index%len(offsets)]
                target=(min(self.survey['pool']['x_max']-.8,c['x']+dx),c['y']+dy,self.hover_depth)
            if math.hypot(target[0]-x,target[1]-y)<.12:
                return action('wait',{'duration_s':.3},'Observe: hold the blue-drum search point and inspect the down camera.')
        if not blue and math.dist((x,y,z),target)>.55:
            # Leave headroom for mm rounding, the fixed absolute depth, and
            # slight drift between host validation and server goal admission.
            distance=math.dist((x,y,z),target);scale=min(1.,max(.03,self._world_step(obs)-.03)/distance)
            destination=[(x,y,z)[i]+scale*(target[i]-(x,y,z)[i]) for i in range(3)]
            destination[2]=self.hover_depth
            travel=action('travel_world',dict(x=round(destination[0],3),y=round(destination[1],3),
                z=self.hover_depth,frame='map'),'Approach: travel to the current bounded map search point; acquire the drum in the down camera.')
            if not self._travel_violation(travel,obs,travel):return travel
        # The last completed gate leg remains in observe, retaining all common
        # physical motion/fence/obstacle checks for blue-drum approach steps.
        return self.leg._move(obs,target,'Approach: place the blue drum beneath the vehicle using current down-view feedback.')

    def enforce(self, proposed, obs):
        if self.mode=='gate':
            applied,reason=self.leg.enforce(self._map_decision(proposed),self._virtual(obs))
            return self._map_decision(applied),reason
        ref=self.recommend(obs)
        if self.failure:return ref,self.failure
        if self.recovery_hold:
            return ref, 'recovery requires a successful hold first'
        if self._clearance_pending(obs):
            virtual=self._virtual(obs)
            if proposed.skill=='turn_body' or proposed.skill in ('look_at_point','travel_world'):
                reason='vehicle must remain straight until clear of the gate'
            else:
                reason=self.leg.violation(proposed,virtual,ref)
            # Cross-depth and heading remain latched until the body has exited.
            if proposed.skill in ('move_body','nudge_body'):
                end=self.leg._motion_target(proposed,virtual)
                if (abs(end[2]-self.leg.cross_depth_m)>float(self.cfg.get('cross_command_depth_tolerance_m',.035))
                        or abs(end[1]-self.leg.cross_y_m)>float(self.cfg.get('cross_centerline_tolerance_m',.15))):reason='preserve crossing depth and centreline until clear'
            if not reason:return proposed,''
            if self.leg.violation(ref,virtual,ref):return action('hold',{},'Hold: post-gate straight exit is blocked.'),reason
            return ref,reason
        if self.mode.startswith('turn_to_'):
            safety=obs.get('safety',{});pose=obs.get('pose',{})
            safe=(pose.get('valid') and (pose.get('stamp_age_s') or 0)<=.5
                  and not safety.get('estop') and safety.get('actuation_enabled') is True)
            if not safe:return action('hold',{},'Hold: fresh safe pose is required.'),'safety observation invalid'
            if proposed.skill in ('hold','wait'):
                return ref,'turnaround requires heading progress after the accepted hover checkpoint'
            if proposed.skill=='turn_body':
                delta=float(proposed.params.get('dyaw',0))
                target=180 if self.mode=='turn_to_return' else 0
                remaining=wrap(target-map_pose(obs)[3])
                if (.5<=abs(delta)<=self._turn_limit(obs)+1e-6
                        and abs(wrap(remaining-delta))<abs(remaining)-.1):return proposed,''
            return ref,'turnaround must progress toward the target within the checked rotation limit'
        if self.mode=='complete':
            return ref,'' if proposed.to_dict()==ref.to_dict() else 'final checkpoint hold required'
        if proposed.skill=='align_to_class' or ref.skill=='align_to_class':
            if proposed.skill=='align_to_class' and self.alignment_allowed(obs) and proposed.params.get('class')=='blue_drump' and proposed.params.get('camera','down_left')=='down_left':
                return proposed,''
            if ref.skill=='align_to_class' and self.alignment_allowed(obs):return ref,'use confirmed bounded down-view alignment'
            return ref,'alignment requires a fresh confirmed blue drum in DOWN_LEFT'
        if proposed.skill=='travel_world' or ref.skill=='travel_world':
            if proposed.skill in ('hold','wait','remember'):
                if self.progress_watch.last_step is not None and self.mode_steps-self.progress_watch.last_progress_step>=2:
                    if ref.skill=='travel_world' and not self._travel_violation(ref,obs,ref):return ref,'empty down view requires approach, not indefinite waiting'
                return proposed,''
            reason=('model requested early failure; framework recovery is still available' if proposed.kind=='final' and proposed.status=='failure' else self._travel_violation(proposed,obs,ref) if proposed.skill=='travel_world' else 'use checked absolute world travel for the search route')
            if not reason:return proposed,''
            if ref.skill=='travel_world' and not self._travel_violation(ref,obs,ref):return ref,reason
            if ref.kind=='action' and not self.leg.violation(ref,obs,ref,min_depth_m=.18):return ref,reason
            return action('hold',{},'Hold: world travel route is unavailable.'),reason
        # Common swept-path checks, but with the blue-drum reference segment.
        near_limit=(self.mode=='blue_hover' and self._tracked_blue_view(obs)
                    and proposed.skill in ('move_body','nudge_body')
                    and math.dist(map_pose(obs)[:2],self.leg._motion_target(proposed,obs)[:2])>.5+.001)
        reason='down-view fine correction exceeds 0.5m' if near_limit else self.leg.violation(proposed,obs,ref,min_depth_m=.18)
        if not reason:return proposed,''
        if self.leg.violation(ref,obs,ref,min_depth_m=.18):return action('hold',{},'Hold: blue-drum approach route is blocked.'),reason
        return ref,reason

    def record_result(self, decision, result):
        if self.mode=='blue_hover' and decision.skill=='align_to_class' and result.get('success'):
            self._accept_blue_checkpoint('alignment_completed',result.get('data'))
            return
        if self.mode=='gate':self.leg.record_result(decision,result)
        else:
            if self.recovery_hold and decision.skill=='hold' and result.get('success'):
                self.recovery_hold=False
            if decision.skill=='align_to_class' and not result.get('success'):
                self.alignment_failures+=1
                self.recovery_hold=True
                self.recovery_strategy='refresh_after_alignment_target_loss'
                self.last_blue_target=None;self.last_blue_seen_step=None
                self.progress_watch.reset()
                self.recovery_events.append({'phase':self.mode,'trigger':'alignment_stopped',
                    'reason':str(result.get('message',''))[:160]})
            self.mode_steps += 1
            if self.mode=='blue_hover' and not self.blue_visible and decision.skill=='wait' and result.get('success') and not decision.thought.startswith('Recovery:'):
                self.search_index += 1
            if decision.skill=='travel_world' and result.get('success'):
                self.world_travel_failures=0
            if decision.skill=='travel_world' and not result.get('success'):
                self.world_travel_failures+=1
                if self.world_travel_failures>int(self.cfg.get('recovery',{}).get('max_motion_retries',2)):
                    self.failure='world travel failed repeatedly; target arrival remains unconfirmed'
                # Do not assume arrival or advance the search point after a timeout.
                self.recovery_hold=True
                self.recovery_strategy='hold_refresh_pose_after_failed_world_travel'
                self.last_blue_target=None
                self.last_blue_seen_step=None
                self.progress_watch.reset()
                self.recovery_events.append({'phase':self.mode,'trigger':'motion_failed',
                    'strategy':self.recovery_strategy,'at_step':self.mode_steps,
                    'reason':str(result.get('message') or 'world travel failed')[:160]})
            elif decision.skill in ('move_body','nudge_body','turn_body') and not result.get('success'):
                self.failure='cycle motion failed'

    def review_eligible(self,obs):
        return self.mode=='gate' and self.leg.review_eligible(self._virtual(obs))

    def apply_gate_review(self,review,inspected,current):
        accepted=self.leg.apply_gate_review(review,self._virtual(inspected),self._virtual(current))
        self.last_gate_review=self.leg.last_gate_review
        return accepted
