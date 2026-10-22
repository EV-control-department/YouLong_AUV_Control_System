"""Exercise longer physical routes, full turns and independent parallel review."""
from copy import deepcopy
import math
from pathlib import Path
from types import SimpleNamespace
import threading
import yaml
import pytest
from uv_agent import agent_node
from uv_agent.blue_drum_cycle import BlueDrumCycle
from uv_agent.mission_guard import MissionGuard,action,long_motion_ready
from test_mission_guard import obs


def profile():
    return yaml.safe_load((Path(__file__).parents[1]/'config/blue_drum_cycle_detailed_profile.yaml').read_text())


def ready(**kwargs):
    o=obs(**kwargs);o['pose'].update(roll=0.,pitch=0.)
    o['last_skill']={'name':'move_body','ok':True}
    o['safety']['limits']['max_step_m']=4.5
    return o


def test_clear_route_accepts_agent_selected_long_or_short_moves():
    g=MissionGuard(profile());g.phase='transit';o=ready(x=1,y=1.5,z=.75)
    assert long_motion_ready(o) and g.max_step(o)==4.5
    for length in (.4,2.,4.5):
        d=action('move_body',dict(dx=length,dy=0,dz=0,dyaw=0),'chosen length')
        assert g.enforce(d,o)==(d,'')
    o['pose']['pitch']=20
    assert not long_motion_ready(o) and g.max_step(o)==3
    d=action('move_body',dict(dx=4.5,dy=0,dz=0,dyaw=0),'too long while tilted')
    assert g.enforce(d,o)[1]


def test_long_motion_requires_known_attitude_and_successful_previous_action():
    for change in ('missing_attitude','failed_action','stale_pose'):
        o=ready(x=1,y=1.5,z=.75)
        if change=='missing_attitude':o['pose'].pop('pitch')
        elif change=='failed_action':o['last_skill']['ok']=False
        else:o['pose']['stamp_age_s']=1
        assert not long_motion_ready(o)


def test_long_crossing_targets_straight_clearance_without_new_exit_evidence():
    g=MissionGuard(profile());g.phase='cross';g.cross_started=True
    o=ready(x=13,y=0,z=.78);ref=g.recommend(o)
    assert ref.params['dx']==pytest.approx(4.5)
    assert not g.enforce(ref,o)[1]
    g.record_result(ref,{'success':True})
    o['pose']['x']=17.4;g.update(o)
    assert g.gate_passed and g.phase=='observe'
    g=MissionGuard(profile());g.phase='cross';g.cross_started=True
    o=ready(x=16,y=0,z=.78)
    assert g.recommend(o).params['dx']==pytest.approx(2.5)


def test_small_crossing_tolerance_change_does_not_remove_depth_or_stop_checks():
    g=MissionGuard(profile());g.phase='cross';g.cross_started=True
    o=ready(x=13,y=0,z=.78)
    d=action('move_body',dict(dx=4,dy=.17,dz=-.05,dyaw=0),'small correction')
    assert not g.enforce(d,o)[1]
    for params in (dict(d.params,dy=.4),dict(d.params,dz=.15)):
        assert g.enforce(action('move_body',params,'unsafe'),o)[1]
    g.phase='acquire'
    assert g.enforce(action('move_body',dict(dx=4,dy=0,dz=0,dyaw=0),'early crossing'),o)[1]


def test_turnaround_can_finish_in_one_action_or_choose_a_shorter_turn():
    g=BlueDrumCycle(profile());g.mode='turn_to_return'
    o=ready(x=22,y=-5,z=.2,yaw=60)
    assert g.recommend(o).params['dyaw']==120
    for angle in (20,60,120):
        d=action('turn_body',{'dyaw':angle},'turn toward target')
        assert g.enforce(d,o)==(d,'')
    assert g.enforce(action('turn_body',{'dyaw':-20},'turn away'),o)[1]
    o['pose']['pitch']=20
    assert g.recommend(o).params['dyaw']==20
    assert g.enforce(action('turn_body',{'dyaw':120},'unstable long turn'),o)[1]


def test_turnaround_does_not_require_artificial_rotation_space():
    g=BlueDrumCycle(profile());g.mode='turn_to_return'
    for x,y in ((17,0),(24.5,-5),(14,-2)):
        o=ready(x=x,y=y,z=.2)
        d,reason=g.enforce(action('turn_body',{'dyaw':180},'blocked rotation'),o)
        assert d.skill=='turn_body' and not reason


def test_world_search_uses_longer_checked_segment_and_keeps_near_corrections_small():
    g=BlueDrumCycle(profile());g.mode='blue_hover';g.leg.phase='observe'
    o=ready(x=20,y=-2,z=.2)
    ref=g.recommend(o)
    assert ref.skill=='travel_world'
    assert math.dist((20,-2,.2),tuple(ref.params[k] for k in ('x','y','z')))==pytest.approx(4.47,abs=.002)
    assert not g.enforce(ref,o)[1]
    shorter=deepcopy(ref)
    for k,start in zip(('x','y','z'),(20,-2,.2)):shorter.params[k]=start+.5*(ref.params[k]-start)
    assert not g.enforce(shorter,o)[1]
    beyond=deepcopy(ref);beyond.params['x']+=1
    assert g.enforce(beyond,o)[1]


def test_world_goal_has_headroom_for_rounding_and_small_handoff_drift():
    g=BlueDrumCycle(profile());g.mode='blue_hover';g.leg.phase='observe'
    o=ready(x=20,y=-2,z=.24)
    ref=g.recommend(o)
    assert ref.skill=='travel_world' and ref.params['z']==.2
    displaced=(19.99,-1.99,.24)
    assert math.dist(displaced,tuple(ref.params[k] for k in ('x','y','z')))<4.5


def test_independent_blue_review_runs_concurrently_and_rejects_false_identity(monkeypatch):
    g=BlueDrumCycle(profile());g.mode='blue_hover';g.blue_visible=True
    started=threading.Event();primary_started=threading.Event();seen=[]
    proposed=action('wait',{'duration_s':.2},'inspect')
    proposed.perception={'blue_drum':{'visible':True,'certainty':'high'}}
    def review(backend,image,**kwargs):
        seen.append(image);started.set();assert primary_started.wait(2)
        return {'ok':True,'perception':{'visible':False,'certainty':'high'}}
    def primary(*args,**kwargs):
        primary_started.set();assert started.wait(2);return proposed
    monkeypatch.setattr(agent_node,'classify_blue',review)
    monkeypatch.setattr(agent_node,'decide',primary)
    node=SimpleNamespace(_guard=g,_blue_review_backend=object(),_backend=object(),_catalog=[],_policy_cfg=None)
    chosen,result=agent_node.AgentNode._decide_with_blue_review(node,{},[],[b'front',b'current-down'])
    assert chosen is proposed and result['parallel'] and not result['perception']['visible']
    assert seen==[b'current-down']


def test_detailed_cycle_finishes_with_long_routes_and_two_full_turns():
    g=BlueDrumCycle(profile());x,y,z,yaw=.7,0,.04,0
    last={};turns=[];lengths=[]
    for frame in range(100):
        forward=abs((yaw+180)%360-180)<20
        returning=abs((yaw-180+180)%360-180)<20
        ahead=x<16 if forward else x>16 if returning else False
        names=('gate_red_stick','gate_green_stick') if forward else ('gate_green_stick','gate_red_stick')
        posts=[dict({'class':names[0]},conf=.9,bbox=[.28,.2,.32,.8]),dict({'class':names[1]},conf=.9,bbox=[.68,.2,.72,.8])] if ahead else []
        down=[{'class':'blue_drump','conf':.95,'bbox':[.45,.45,.55,.55]}] if math.hypot(x-24,y+5)<.15 else []
        o=ready(x=x,y=y,z=z,yaw=yaw);o.update(t=1000+frame,last_skill=last)
        o['camera_ok']['down']=True
        o['detections']={'front_left':posts,'down_left':down}
        o['detection_stamps']={'front_left':frame,'down_left':frame}
        o['objects']=[{'class':'blue_drump','world':[24,-5,1.15],'localization':{'localization_quality':.8,'support_ratio':1.,'effective_baseline_m':1.,'ray_residual_m':.1}}]
        g.update(o);d,reason=g.enforce(g.recommend(o),o)
        if d.kind=='final':
            assert d.status=='success';break
        p=d.params
        if d.skill=='move_body':
            a=math.radians(yaw);dx,dy=p.get('dx',0),p.get('dy',0)
            x+=math.cos(a)*dx-math.sin(a)*dy;y+=math.sin(a)*dx+math.cos(a)*dy;z+=p.get('dz',0)
            lengths.append(math.sqrt(dx*dx+dy*dy+p.get('dz',0)**2))
        elif d.skill=='travel_world':
            yaw=math.degrees(math.atan2(p['y']-y,p['x']-x));x,y,z=p['x'],p['y'],p['z']
        elif d.skill=='turn_body':
            turns.append(p['dyaw']);yaw=(yaw+p['dyaw']+180)%360-180
        g.record_result(d,{'success':True});last={'name':d.skill,'ok':True}
    else:raise AssertionError((g.mode,g.phase,x,y,z,yaw))
    assert g.traversals==3 and g.deliveries==2 and frame<65
    assert any(length>4 for length in lengths)
    assert sum(abs(angle)>120 for angle in turns)==2


def test_disabling_motion_policy_restores_small_turn_and_world_route_defaults():
    p=profile();p['mission']['motion_policy']['enabled']=False
    g=BlueDrumCycle(p);g.mode='turn_to_return'
    o=ready(x=22,y=-5,z=.2)
    assert g._turn_limit(o)==20 and g._world_step(o)==2.5
