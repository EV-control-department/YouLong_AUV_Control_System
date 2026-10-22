from copy import deepcopy
from types import SimpleNamespace
import base64
import threading
import time
from uv_agent.blue_drum_cycle import BlueDrumCycle
from uv_agent.mission_guard import action,map_pose
from uv_agent.visual_assessment import bind_assessment
from uv_agent.observation import ObservationConfig
from uv_agent import agent_node,prompts
from test_blue_drum_cycle import profile
from test_mission_guard import obs


def hover():
    g=BlueDrumCycle(profile());g.mode='blue_hover';g.leg.phase='observe';g.traversals=1
    return g


def test_clipped_drum_overrides_grid_and_corrects_toward_the_visible_edge():
    g=hover();o=obs(x=24,y=1.05,z=.2,yaw=90);o.update(t=100,primary_vision=True)
    v={'blue_drum':dict(visible=True,view='down_left',center=[.53,.16],
                       clipped=True,edge='top',overhead=True,certainty='high')}
    o['visual_assessment']=bind_assessment(v,[b'front',b'down'],o,o)
    assert o['visual_assessment']['blue_drum']['overhead'] is False
    g.update(o)
    d=g.recommend(o)
    assert d.skill=='move_body' and d.params['dx']>0 and g.deliveries==0
    applied,_=g.enforce(action('travel_world',dict(x=24,y=2,z=.2,frame='map'),'grid'),o)
    assert applied.skill=='move_body' and applied.params==d.params


def test_world_travel_failure_requires_hold_and_never_advances_search_or_checkpoint():
    g=hover();g.search_index=4
    d=action('travel_world',dict(x=24,y=1,z=.2,frame='map'),'approach')
    g.record_result(d,dict(success=False,message='motion timeout'))
    assert g.recovery_hold and g.search_index==4 and g.deliveries==0
    o=obs(x=23,y=1,z=.2)
    applied,reason=g.enforce(d,o)
    assert applied.skill=='hold' and reason
    assert g.recovery_events[-1]['trigger']=='motion_failed'
    for _ in range(2):g.record_result(d,dict(success=False,message='motion timeout'))
    assert g.failure and not g.deliveries


def test_blue_camera_is_prioritized_and_old_negative_visual_text_is_removed(tiny_jpeg):
    other=tiny_jpeg+b'other'
    o={'primary_vision':True,'mission_guard':{'phase':'blue_hover'},'model_image_layout':'single_left'}
    history=[dict(thought='Down camera empty; no barrel',skill='wait',params={'duration_s':.3})]
    parts=prompts.build_messages(o,images=[tiny_jpeg,other],history=history)[1]['content']
    assert parts[0]['type']=='text' and 'DOWN_LEFT' in parts[0]['text']
    payload=[base64.b64decode(p['image_url']['url'].split(',')[1]) for p in parts if p['type']=='image_url']
    assert payload==[other,tiny_jpeg]
    assert 'Down camera empty; no barrel' not in parts[-1]['text']


def test_settle_latches_pose_before_a_post_travel_measurement(monkeypatch):
    g=hover();o=obs(x=24,y=1,z=.2)
    calls=[]
    n=SimpleNamespace(_guard=g,_last_skill={'name':'travel_world'},_observation_cfg=ObservationConfig(),
                      _snapshot_state=lambda:deepcopy(o),_abort=threading.Event(),
                      _set_phase=lambda phase:calls.append(phase),
                      _call_skill=lambda skill,*a,**kw:calls.append(skill) or {'success':True})
    monkeypatch.setattr(agent_node.time,'sleep',lambda seconds:None)
    result=agent_node.AgentNode._settle_for_blue_camera(n,time.monotonic()+10)
    assert result['success'] and result['settled'] and calls==['acting','hold']
    g.recovery_hold=True
    assert agent_node.AgentNode._settle_for_blue_camera(n,time.monotonic()+10) is None


def test_settle_preserves_successful_depth_target(monkeypatch):
    g=hover();o=obs(x=24,y=1,z=.2)
    calls=[]
    n=SimpleNamespace(_guard=g,_last_skill={'name':'move_body','ok':True},_observation_cfg=ObservationConfig(),
                      _snapshot_state=lambda:deepcopy(o),_abort=threading.Event(),
                      _set_phase=lambda phase:calls.append(phase),
                      _call_skill=lambda skill,*a,**kw:calls.append(skill) or {'success':True})
    monkeypatch.setattr(agent_node.time,'sleep',lambda seconds:None)
    result=agent_node.AgentNode._settle_for_blue_camera(n,time.monotonic()+10)
    assert result['success'] and result['settled'] and result['target_preserved']
    assert calls==['acting']


def test_remote_pool_stripe_cannot_redirect_search_or_confirm_hover():
    from pathlib import Path
    import yaml
    p=Path(__file__).parents[1]/'config/blue_drum_cycle_detailed_profile.yaml'
    g=BlueDrumCycle(yaml.safe_load(p.read_text()))
    g.mode='blue_hover';g.leg.phase='observe';g.traversals=1;g.leg.gate_passed=True
    o=obs(x=19,y=0,z=.2);o.update(t=100,primary_vision=True)
    v={'blue_drum':dict(visible=True,view='down_left',center=[.5,.5],
                       clipped=False,overhead=True,certainty='high')}
    o['visual_assessment']=bind_assessment(v,[b'front',b'down'],o,o)
    g.update(o)
    assert not g.blue_visible and not g.blue_frames and not g.deliveries
    assert not g.context['blue_down_view_region']['current_down_sighting_plausible']
    d=g.recommend(o)
    assert d.skill=='travel_world' and d.params['x']>19 and d.params['y']<0
    o['pose'].update(x=24,y=-5)
    assert g._tracked_blue_view(o) is not None


def test_waiting_cannot_stall_turnaround_after_accepted_checkpoint():
    g=hover();g.mode='turn_to_return';g.deliveries=1
    o=obs(x=24,y=1,z=.2,yaw=0)
    applied,reason=g.enforce(action('wait',{'duration_s':.3},'more drum frames'),o)
    assert reason and applied.skill=='turn_body' and abs(applied.params['dyaw'])==20
