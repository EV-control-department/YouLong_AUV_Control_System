"""Three verified gate traversals with two visually confirmed blue-drum hovers.

The middle gate leg uses a virtual map rotated by 180 degrees; all actual skills
remain current-body increments. Scene truth is never read by this coordinator.
"""
from copy import deepcopy
import math

from .mission_guard import MissionGuard, action, front_pair, map_pose, wrap
from .policy import Decision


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

    def _remember_blue(self, obs):
        target = self.survey['target_area']
        for obj in obs.get('objects',[]):
            if obj.get('class') != 'blue_drump':continue
            q = obj.get('localization') or {}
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
                    self.blue_hint = {'world':list(world),'source':'historical_geometry_search_hint',
                                      'quality':q['localization_quality'],
                                      'uncertainty_m':max(.5,2*(q.get('ray_residual_m') or 0)),
                                      'tentative':not strong}
                self.blue_candidate=list(world)

    @staticmethod
    def _blue_view(obs):
        if obs.get('primary_vision'):
            v = obs.get('visual_assessment', {}).get('blue_drum')
            if not v or not v['visible'] or v['certainty'] not in ('high', 'medium') or 'center' not in v:
                return None
            return dict(camera=v['camera'], u=v['center'][0], v=v['center'][1],
                        stamp=v['stamp'], source='primary_vlm', overhead=v.get('overhead', False) and v['certainty']=='high')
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
            if self.mode_steps >= 65:self.failure='blue drum could not be centred in the down camera'
            blue=self._blue_view(obs)
            if (blue and abs(blue['u']-.5)<=.12 and abs(blue['v']-.5)<=.12
                    and abs(map_pose(obs)[2]-self.hover_depth)<=.08
                    and (not obs.get('primary_vision') or blue.get('overhead'))):
                if blue['stamp'] is not None and blue['stamp']!=self.last_blue_stamp:
                    self.blue_frames += 1;self.last_blue_stamp=blue['stamp']
            else:self.blue_frames=0
            if self.blue_frames>=2:
                self.deliveries += 1
                self.mode,self.mode_steps=('complete' if self.deliveries>=2 else 'turn_to_return'),0
        elif self.mode in ('turn_to_return','turn_to_forward'):
            target = 180 if self.mode=='turn_to_return' else 0
            if abs(wrap(target-map_pose(obs)[3]))<=4:
                if target==180:
                    self.direction=-1
                    self.mode,self.mode_steps='return_departure',0
                else:
                    self._new_leg(1,obs)
            elif self.mode_steps>=20:self.failure='turnaround heading could not be established'
        elif self.mode=='return_departure':
            x,y,_,_=map_pose(obs)
            if x <= self.gate['x']+4.65 and abs(y-self.gate['y'])<=.2:
                self._new_leg(-1,obs)
            elif self.mode_steps>=20:self.failure='could not clear the blue drum before returning to gate depth'
        return self._context(obs)

    def _context(self, obs):
        if self.mode=='gate':
            ctx=self.leg._context(self._virtual(obs))
        else:
            ctx={'phase':self.phase,'phase_steps':self.mode_steps,'failure':self.failure,
                 'allowed_skills':['hold','wait','move_body','turn_body'],
                 'max_translation_m':.5}
        ctx.update(phase=self.phase, round=self.deliveries+1,gate_traversals=self.traversals,
                   blue_hover_checkpoints=self.deliveries,travel_direction='forward' if self.direction==1 else 'return',
                   gate_passed=self.traversals>=1,observation_done=self.deliveries>=2,
                   poolside_survey=self.survey,blue_target_hint=self.blue_hint,
                   blue_alignment_frames=self.blue_frames,
                   gate_review=self.last_gate_review or self.leg.last_gate_review,
                   recommended_action=self.recommend(obs).to_dict())
        self.context=ctx
        return dict(ctx)

    def recommend(self, obs):
        if self.failure:return Decision(kind='final',status='failure',report=self.failure)
        if self.mode=='gate':return self.leg.recommend(self._virtual(obs))
        if self.mode=='complete':
            last=obs.get('last_skill',{})
            if last.get('name')=='hold' and last.get('ok'):
                return Decision(kind='final',status='success',report='Three gate traversals and two blue-drum hover checkpoints verified; no physical payload actuator was used.')
            return action('hold',{},'Hold: both blue-drum hover checkpoints and the return crossing are verified.')
        x,y,z,yaw=map_pose(obs)
        if self.mode.startswith('turn_to_'):
            target=180 if self.mode=='turn_to_return' else 0
            delta=max(-20.,min(20.,wrap(target-yaw)))
            return action('turn_body',{'dyaw':round(delta,2)},'Turn in place for the next verified gate traversal.')
        if self.mode=='return_departure':
            return self.leg._move(obs,(self.gate['x']+4.5,self.gate['y'],self.hover_depth),
                'Depart: leave the blue drum at observation depth before descending toward the return gate.')
        if abs(z-self.hover_depth) > .06:
            return self.leg._move(obs,(x,y,self.hover_depth),'Hover: establish the shallow observation depth for a complete down view of the drum.')
        blue=self._blue_view(obs)
        if blue:
            if abs(blue['u']-.5)<=.12 and abs(blue['v']-.5)<=.12:
                return action('wait',{'duration_s':.3},'Hover: confirm the blue drum is centred in a second down-camera frame.')
            dx,dy=-.7*(blue['v']-.5),.7*(blue['u']-.5)
            a=math.radians(yaw)
            target=(x+math.cos(a)*dx-math.sin(a)*dy,
                    y+math.sin(a)*dx+math.cos(a)*dy,self.hover_depth)
        else:
            hint=(self.blue_hint or {}).get('world')
            if hint:
                offsets=[(0,0),(.4,0),(.4,.4),(0,.4),(-.4,.4),(-.4,0),(-.4,-.4),(0,-.4),(.4,-.4)]
                dx,dy=offsets[self.search_index%len(offsets)]
                target=(min(self.survey['pool']['x_max']-.8,hint[0]+dx),hint[1]+dy,self.hover_depth)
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
        # The last completed gate leg remains in observe, retaining all common
        # physical motion/fence/obstacle checks for blue-drum approach steps.
        return self.leg._move(obs,target,'Approach: place the blue drum beneath the vehicle using current down-view feedback.')

    def enforce(self, proposed, obs):
        if self.mode=='gate':return self.leg.enforce(proposed,self._virtual(obs))
        ref=self.recommend(obs)
        if self.failure:return ref,self.failure
        if self.mode.startswith('turn_to_'):
            safety=obs.get('safety',{});pose=obs.get('pose',{})
            safe=(pose.get('valid') and (pose.get('stamp_age_s') or 0)<=.5
                  and not safety.get('estop') and safety.get('actuation_enabled') is True)
            if not safe:return action('hold',{},'Hold: fresh safe pose is required.'),'safety observation invalid'
            if proposed.skill in ('hold','wait'):return proposed,''
            if proposed.skill=='turn_body' and abs(float(proposed.params.get('dyaw',0))-ref.params['dyaw'])<=1:
                return proposed,''
            return ref,'turnaround requires the current bounded yaw recommendation'
        if self.mode=='complete':
            return ref,'' if proposed.to_dict()==ref.to_dict() else 'final checkpoint hold required'
        # Common swept-path checks, but with the blue-drum reference segment.
        reason=self.leg.violation(proposed,obs,ref,min_depth_m=.18)
        if not reason:return proposed,''
        if self.leg.violation(ref,obs,ref,min_depth_m=.18):return action('hold',{},'Hold: blue-drum approach route is blocked.'),reason
        return ref,reason

    def record_result(self, decision, result):
        if self.mode=='gate':self.leg.record_result(decision,result)
        else:
            self.mode_steps += 1
            if self.mode=='blue_hover' and decision.skill=='wait' and result.get('success'):
                self.search_index += 1
            if decision.skill in ('move_body','turn_body') and not result.get('success'):
                self.failure='cycle motion failed'

    def review_eligible(self,obs):
        return self.mode=='gate' and self.leg.review_eligible(self._virtual(obs))

    def apply_gate_review(self,review,inspected,current):
        accepted=self.leg.apply_gate_review(review,self._virtual(inspected),self._virtual(current))
        self.last_gate_review=self.leg.last_gate_review
        return accepted
