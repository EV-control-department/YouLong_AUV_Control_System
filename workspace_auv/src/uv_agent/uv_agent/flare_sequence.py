"""Ordered flare contacts using coarse survey, live geometry and simulator contact evidence.

No scene truth coordinates are consumed. This is contact acceptance, not ball-drop scoring.
"""
import heapq
import math
import time
import uuid

from .blue_drum_cycle import BlueDrumCycle
from .front_stereo import target_from_front, OdomPositionFilter
from .mission_guard import action, map_pose, segment_distance, wrap
from .policy import Decision

COLORS = ('blue', 'red', 'yellow')


def path_error(profile, start, end, exempt=None):
    pool = profile['survey']['pool']; vehicle = profile['vehicle']
    if not all(math.isfinite(float(v)) for v in (*start[:3], *end[:3])):
        return 'nonfinite path'
    if not (pool['x_min']+.8 <= end[0] <= pool['x_max']-.8
            and pool['y_min']+.8 <= end[1] <= pool['y_max']-.8):
        return 'pool boundary'
    if not .18 <= end[2] <= pool['bottom_z']-pool['depth_error_m']-vehicle['half_height_m']-.1:
        return 'depth clearance'
    # The flare area is on the start side. Gate crossing remains owned by the gate executive.
    if max(start[0], end[0])+vehicle['half_length_m'] >= profile['survey']['gate']['x']-profile['survey']['gate']['x_error_m']:
        return 'flare route approaches gate uncertainty envelope'
    for obstacle in profile['survey'].get('obstacles', []):
        if obstacle['name'] == exempt:
            continue
        clearance = obstacle['radius_m']+obstacle['error_m']+vehicle['radius_m']+.15
        if segment_distance(start, end, (obstacle['x'], obstacle['y'])) < clearance:
            return 'obstacle envelope: '+obstacle['name']
    return ''


def route_waypoint(profile, start, goal, exempt=None):
    """Small grid A*, collision-checked segments; goal stays outside coarse uncertainty."""
    if not path_error(profile, start, goal, exempt):
        return goal
    step = .5
    def key(point): return (round(point[0]/step), round(point[1]/step))
    def point(k): return (k[0]*step, k[1]*step, goal[2])
    initial=key(start); costs={initial: 0.}; previous={}; queue=[(0., initial)]
    end=None
    while queue and len(costs)<6000:
        _, cell=heapq.heappop(queue)
        p=start if cell==initial else point(cell)
        if math.dist(p[:2],goal[:2])<1. and not path_error(profile,p,goal,exempt):
            end=cell;break
        for dx,dy in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(1,-1),(-1,1),(-1,-1)):
            nxt=(cell[0]+dx,cell[1]+dy); q=point(nxt)
            if path_error(profile,p,q,exempt):continue
            cost=costs[cell]+math.hypot(dx,dy)*step
            if cost>=costs.get(nxt,float('inf')):continue
            costs[nxt]=cost;previous[nxt]=cell
            heapq.heappush(queue,(cost+math.dist(q[:2],goal[:2]),nxt))
    if end is None:return None
    chain=[goal]
    while end!=initial:
        chain.append(point(end));end=previous[end]
    for target in chain:
        if not path_error(profile,start,target,exempt):return target
    return None


def permit_valid(permit, params, profile, pose, origin, now=None):
    """One-shot admission rechecks pose, target, path and contact scope on the skill server."""
    if not permit or not pose or origin is None:return False
    now=time.time() if now is None else now
    try:
        if not 0<=now-float(permit['issued_at'])<=3:return False
        if params.get('permit_id')!=permit['id'] or params.get('class')!=permit['class']:return False
        if permit['class'] not in [c+'_stick' for c in COLORS]:return False
        target=tuple(float(params[k]) for k in ('x','y','z'))
        if math.dist(target,permit['target_map'])>.002:return False
        if not all(math.isfinite(float(v)) for v in (*pose[:4], *origin[:4])):return False
        a=math.radians(origin[3]); x=origin[0]+math.cos(a)*pose[0]-math.sin(a)*pose[1]
        y=origin[1]+math.sin(a)*pose[0]+math.cos(a)*pose[1]
        current=(x,y,origin[2]+pose[2])
        if math.dist(current,permit['pose_map'])>.15:return False
        if abs(wrap(pose[3]+origin[3]-permit['yaw_map']))>5:return False
        if math.dist(current,target)>1.2:return False
        return not path_error(profile,current,target,permit['class'].replace('_stick','_flare'))
    except (TypeError,ValueError,KeyError,IndexError):return False


class FlareSequence(BlueDrumCycle):
    def __init__(self,profile):
        super().__init__(profile)
        self.flare_cfg=self.cfg.get('flare_sequence',{})
        self.order=list(self.flare_cfg.get('order',COLORS))
        if sorted(self.order)!=sorted(COLORS):raise ValueError('flare order must contain blue, red and yellow exactly once')
        self.contact_index=0;self.contacts=[];self.seen_events=set();self.flare_started=None
        self.flare_attempts=0
        self.retreat_target=None;self.stand_off=None
        self.front_filter=OdomPositionFilter(self.flare_cfg.get('front_stereo_filter_alpha',.25))
        self.standalone=bool(self.flare_cfg.get('standalone_trial',False))
        if self.standalone:self.mode='flare_approach'

    @property
    def color(self):return self.order[min(self.contact_index,len(self.order)-1)]

    def _accept_blue_checkpoint(self,basis,result=None):
        super()._accept_blue_checkpoint(basis,result)
        if self.deliveries>=2:self.mode='turn_to_return'

    def _geometry(self,obs):
        class_name=self.color+'_stick'
        survey=next(o for o in self.survey['obstacles'] if o['name']==self.color+'_flare')
        visible=any(d.get('class')==class_name and (d.get('conf') or 0)>=.5
                    for camera,ds in obs.get('detections',{}).items() if camera.startswith('front') for d in ds)
        candidates=[]
        for obj in obs.get('objects',[]):
            world=obj.get('world') or [];q=obj.get('localization') or {}
            if (obj.get('class')!=class_name or len(world)!=3 or (obj.get('age_s') or 0)>1.5
                    or not all(isinstance(v,(int,float)) and math.isfinite(v) for v in world)
                    or math.hypot(world[0]-survey['x'],world[1]-survey['y'])>survey['error_m']+1.
                    or (q.get('localization_quality') or 0)<.1
                    or (q.get('effective_baseline_m') or 0)<.25
                    or (q.get('support_ratio') or 0)<.6
                    or q.get('ray_residual_m') is None or q['ray_residual_m']>.6):continue
            candidates.append(obj)
        # The perception node's multi-view result is primary. Its measurement age
        # expires when ray geometry stops updating, rather than on cached broadcasts.
        if candidates:
            best=max(candidates,key=lambda o:o['localization']['localization_quality'])
            primary={**best,'localization':{**best['localization'],'source':'vision_multi_view'}}
            result=self.front_filter.estimate(obs,class_name,primary)
            result['position_source_mode']='vision_primary'
            return result
        stereo=target_from_front(obs,class_name) if visible else None
        if stereo and math.hypot(stereo['world'][0]-survey['x'],stereo['world'][1]-survey['y'])<=survey['error_m']+1.:
            result=self.front_filter.estimate(obs,class_name,stereo)
            result['position_source_mode']='stereo_fallback'
            result['fallback_reason']='vision position unavailable, older than 1.5s, or geometry inadequate'
            return result
        result=self.front_filter.estimate(obs,class_name)
        if result:result['position_source_mode']='held_odom_estimate'
        return result

    def _contact_identity(self,obs,geometry):
        if not geometry:return False
        # Retain odom estimates indefinitely; contact still needs a current class sighting.
        for camera,ds in obs.get('detections',{}).items():
            if not camera.startswith('front'):continue
            if any(d.get('class')==self.color+'_stick' and (d.get('conf') or 0)>=.5 for d in ds):
                return True
        return False

    def update(self,obs):
        if self.mode.startswith('flare_') and self.flare_started is None:self.flare_started=obs.get('t',time.time())
        if not self.mode.startswith('flare_'):
            returning=(self.direction==-1 and self.deliveries>=2
                       and (self.mode=='gate' or self.mode=='turn_to_forward'))
            super().update(obs)
            if returning and self.mode=='turn_to_forward' and not self._clearance_pending(obs):
                self.mode='flare_approach';self.mode_steps=0;self.direction=1
                self.flare_started=obs.get('t',time.time())
            return self._context(obs)
        events=obs.get('flare_contacts',{})
        for event in events.get('events',[]):
            eid=(events.get('session'),event.get('id'))
            if eid in self.seen_events:continue
            self.seen_events.add(eid)
            if (event.get('t',0)<(self.flare_started or float('inf'))):continue
            color=event.get('color')
            if color=='orange':self.failure='orange flare contact';continue
            if color not in COLORS:continue
            if self.contacts and color==self.contacts[-1]['color'] and self.retreat_target:continue
            if color!=self.color:
                self.failure='out-of-order flare contact: '+str(color);continue
            x,y,z,yaw=map_pose(obs);a=math.radians(yaw)
            self.contacts.append(dict(event));self.contact_index+=1
            # Back out of the touched target before restoring its obstacle envelope.
            self.retreat_target=(x-1.8*math.cos(a),y-1.8*math.sin(a),z)
            self.stand_off=None;self.flare_attempts=0
            self.mode='flare_retreat';self.mode_steps=0
        if self.retreat_target and math.dist(map_pose(obs)[:3],self.retreat_target)<.15:
            self.retreat_target=None
            self.mode='complete' if self.contact_index>=len(self.order) else 'flare_approach'
            self.mode_steps=0
        if self.mode.startswith('flare_'):
            if self.mode_steps>90:self.failure='flare stage exhausted without verified contact'
            if self.flare_attempts>=5:self.failure='flare contact not observed after five bounded attempts'
        return self._context(obs)

    def recommend(self,obs):
        if self.failure:return Decision(kind='final',status='failure',report=self.failure)
        if not self.mode.startswith('flare_') and not (self.mode=='complete' and self.contact_index):
            return super().recommend(obs)
        if self.mode=='complete':
            if obs.get('last_skill',{}).get('name')=='hold' and obs['last_skill'].get('ok'):
                return Decision(kind='final',status='success',report=('Standalone blue-red-yellow flare contacts verified; gate/drum tasks were not run. Ball dislodgement was not scored.' if self.standalone else 'Gate/drum cycle and blue-red-yellow flare contacts verified. Ball dislodgement was not scored.'))
            return action('hold',{},'Hold after the ordered flare contacts; ball drops require separate evidence.')
        start=map_pose(obs);x,y,z,yaw=start
        if self.retreat_target:
            goal=self.retreat_target;exempt=self.contacts[-1]['color']+'_flare'
        else:
            geom=self._geometry(obs)
            obstacle=next(o for o in self.survey['obstacles'] if o['name']==self.color+'_flare')
            estimate=geom['world'][:2] if geom else (obstacle['x'],obstacle['y'])
            distance=math.dist(start[:2],estimate)
            if geom and distance<=3.5:
                target_yaw=math.degrees(math.atan2(estimate[1]-y,estimate[0]-x))
                delta=wrap(target_yaw-yaw)
                if abs(delta)>5:
                    return action('look_at_point',{'x':geom['position_odom'][0],'y':geom['position_odom'][1],'frame':'odom','allow_behind':True},'Look at the current '+self.color+' flare using its filtered odom position.')
                depth=float(self.flare_cfg.get('contact_depth_m',.72))
                if abs(z-depth)>.05:
                    return action('move_body',{'dx':0.,'dy':0.,'dz':round(depth-z,3)},'Set the contact depth while preserving flare bearing.')
                if distance<=1.05 and not self._contact_identity(obs,geom):
                    return action('wait',{'duration_s':.3},'Retain the filtered odom target; wait for current target identity before contact.')
                if distance<=1.05:
                    # A bounded SET target lies through the measured pole; contact ends the action early.
                    goal=(float(estimate[0]),float(estimate[1]),depth)
                    if not path_error(self.profile,start,goal,self.color+'_flare'):
                        return action('bump_flare',dict(x=round(goal[0],3),y=round(goal[1],3),z=depth,
                                      **{'class':self.color+'_stick'}),'Contact only the current '+self.color+' flare; stop on measured collision.')
                radius=.9
                goal=(estimate[0]+radius*(x-estimate[0])/(distance or 1),
                      estimate[1]+radius*(y-estimate[1])/(distance or 1),depth)
                exempt=self.color+'_flare'
            else:
                aim=(obstacle['x'],obstacle['y'])
                bearing=math.degrees(math.atan2(aim[1]-y,aim[0]-x))
                if abs(wrap(bearing-yaw))>8:
                    return action('look_at_point',{'x':aim[0],'y':aim[1],'frame':'map','allow_behind':True},
                                  'Look toward the current '+self.color+' survey region, then refine with front stereo.')
                # Select a reachable observation point outside every coarse obstacle envelope.
                if self.stand_off is None:
                    options=[]
                    for i in range(24):
                        a=i*math.pi/12
                        p=(obstacle['x']+2.2*math.cos(a),obstacle['y']+2.2*math.sin(a),.72)
                        if not path_error(self.profile,p,p):options.append(p)
                    self.stand_off=min(options,key=lambda p:math.dist(start[:2],p[:2])) if options else None
                goal=self.stand_off;exempt=None
                if goal and math.dist(start[:3],goal)<.18:
                    delta=wrap(math.degrees(math.atan2(obstacle['y']-y,obstacle['x']-x))-yaw)
                    if abs(delta)>5:return action('turn_body',{'dyaw':round(delta,2)},'Observe the surveyed '+self.color+' flare area.')
                    # A small lateral viewpoint change adds effective baseline when localization is weak.
                    a=math.radians(yaw)
                    for sign in (1,-1):
                        candidate=(x-sign*1.1*math.sin(a),y+sign*1.1*math.cos(a),z)
                        if not path_error(self.profile,start,candidate):
                            return self._body_move(obs,candidate,'Obtain a new translated viewpoint of the current flare.')
                    return action('wait',{'duration_s':.3},'Wait for fresh flare geometry at the observation point.')
        waypoint=route_waypoint(self.profile,start,goal,exempt) if goal else None
        if waypoint is None:return action('hold',{},'No checked route to the flare observation point.')
        return self._body_move(obs,waypoint,'Approach the current flare along a checked route; only its contact segment may touch it.')

    def _body_move(self,obs,goal,thought):
        x,y,z,yaw=map_pose(obs);d=[goal[i]-(x,y,z)[i] for i in range(3)]
        scale=min(1.,(self._world_step(obs)-.03)/(math.sqrt(sum(v*v for v in d)) or 1))
        a=math.radians(yaw)
        return action('move_body',dict(dx=round(scale*(math.cos(a)*d[0]+math.sin(a)*d[1]),3),
                      dy=round(scale*(-math.sin(a)*d[0]+math.cos(a)*d[1]),3),dz=round(scale*d[2],3)),thought)

    def _context(self,obs):
        if not hasattr(self,'order'):return super()._context(obs)
        ctx=super()._context(obs)
        ctx['standalone_flare_trial']=self.standalone
        ctx['flare_sequence']={'target_class':self.color+'_stick','order':self.order,'completed':[e['color'] for e in self.contacts],
            'current':self.color if self.contact_index<len(self.order) else None,
            'acceptance':'fresh simulator contact, not ball-drop scoring',
            'only_active_target_contact_allowed':True,'orange_contact_forbidden':True}
        if self.mode.startswith('flare_'):
            ctx.update(allowed_skills=['hold','wait','move_body','turn_body','look_at_point','bump_flare'],
                       max_translation_m=self._world_step(obs),max_turn_deg=self._turn_limit(obs),
                       flare_geometry=self._geometry(obs),recommended_action=self.recommend(obs).to_dict())
        self.context=ctx
        return dict(ctx)

    def enforce(self,proposed,obs):
        if not self.mode.startswith('flare_') and not (self.mode=='complete' and self.contact_index):
            return super().enforce(proposed,obs)
        ref=self.recommend(obs)
        if self.failure or self.mode=='complete':return ref,''
        safe=obs.get('safety',{});pose=obs.get('pose',{})
        if (not pose.get('valid') or (pose.get('stamp_age_s') or 0)>.5
            or safe.get('estop') or safe.get('actuation_enabled') is not True
            or not obs.get('camera_ok',{}).get('front')):
            return action('hold',{},'Fresh safe pose and front view required.'),'invalid observation'
        if proposed.skill=='look_at_point' and ref.skill=='look_at_point' and proposed.params==ref.params:return proposed,''
        if proposed.skill=='turn_body' and not self.retreat_target:
            x,y,z,yaw=map_pose(obs)
            hint=self._geometry(obs)
            xy=hint['world'][:2] if hint else next((o['x'],o['y']) for o in self.survey['obstacles'] if o['name']==self.color+'_flare')
            remaining=wrap(math.degrees(math.atan2(xy[1]-y,xy[0]-x))-yaw)
            delta=float(proposed.params.get('dyaw',0))
            if (abs(delta)<=self._turn_limit(obs)
                    and abs(wrap(remaining-delta))<abs(remaining)-.5):return proposed,''
        if proposed.skill=='bump_flare' and ref.skill=='bump_flare' and proposed.params==ref.params:return proposed,''
        if proposed.skill=='move_body' and ref.skill=='move_body':
            end=self.leg._motion_target(proposed,obs);start=map_pose(obs)
            refend=self.leg._motion_target(ref,obs)
            # Allow action length selection along the checked reference segment.
            vec=[refend[i]-start[i] for i in range(3)];norm=sum(v*v for v in vec)
            t=sum((end[i]-start[i])*vec[i] for i in range(3))/(norm or 1)
            exempt=(self.contacts[-1]['color']+'_flare' if self.retreat_target else
                    self.color+'_flare' if self._geometry(obs) else None)
            if (.02<=t<=1.01 and math.dist(end[:3],tuple(start[i]+t*vec[i] for i in range(3)))<.08
                and math.dist(start[:3],end[:3])<=self._world_step(obs)+.001
                and abs(wrap(end[3]-start[3]))<.1 and not path_error(self.profile,start,end,exempt)):
                return proposed,''
        return ref,'use the checked current-color approach or contact action'

    def record_result(self,decision,result):
        if not self.mode.startswith('flare_'):return super().record_result(decision,result)
        self.mode_steps+=1
        if decision.skill=='bump_flare':self.flare_attempts+=1
        if not result.get('success') and decision.skill!='bump_flare':
            self.failure='flare motion failed: '+str(result.get('message',''))

    def make_flare_permit(self,decision,obs):
        if decision.skill!='bump_flare' or self.recommend(obs).params!=decision.params:return None
        pose=map_pose(obs)
        return {'id':uuid.uuid4().hex,'issued_at':time.time(),'class':self.color+'_stick',
                'target_map':[decision.params[k] for k in ('x','y','z')],
                'pose_map':list(pose[:3]),'yaw_map':pose[3],'geometry':self._geometry(obs)}
