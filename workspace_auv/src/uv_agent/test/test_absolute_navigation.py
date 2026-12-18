import math
import base64
from copy import deepcopy
import pytest
from uv_msgs.action import BasicMotion
from uv_agent.skills import validate_skill_params, SkillError
from uv_agent.mission_guard import MissionGuard, action
from uv_agent.blue_drum_cycle import BlueDrumCycle
from uv_agent import prompts
from test_hardening_round2 import _executor_with_capture
from test_blue_drum_cycle import profile
from test_mission_guard import obs


def test_absolute_map_travel_converts_start_origin_rotation_and_depth():
    executor,captured=_executor_with_capture()
    p=validate_skill_params('travel_world',dict(x=8,y=23,z=.2,frame='map'))
    result=executor._dispatch('travel_world',p,90,None,lambda:(1,2,.16,0),None,None,0,
                              lambda:(10,20,.04,90))
    assert result.success
    assert captured['cmd']==BasicMotion.Goal.WTRAVEL
    assert captured['target']==pytest.approx([3,2,.16,0])


def test_world_travel_missing_origin_or_excessive_step_never_dispatches():
    executor,captured=_executor_with_capture()
    p=validate_skill_params('travel_world',dict(x=10,y=0,z=.2))
    r=executor._dispatch('travel_world',p,90,None,lambda:(0,0,.16,0),None,None,0,lambda:None)
    assert not r.success and not captured
    r=executor._dispatch('travel_world',p,90,None,lambda:(0,0,.16,0),None,None,0,lambda:(0,0,.04,0))
    assert not r.success and not captured and 'max_step_m' in r.message


def test_look_back_requires_explicit_permission_and_uses_one_absolute_set():
    executor,captured=_executor_with_capture()
    raw=dict(x=-2,y=0,frame='map')
    result=executor._dispatch('look_at_point',validate_skill_params('look_at_point',raw),80,None,
                              lambda:(0,0,1.01,0),None,None,0,lambda:(.7,0,.04,0))
    assert not result.success and not captured
    raw['allow_behind']=True
    result=executor._dispatch('look_at_point',validate_skill_params('look_at_point',raw),80,None,
                              lambda:(0,0,1.01,0),None,None,0,lambda:(.7,0,.04,0))
    assert result.success and captured['cmd']==BasicMotion.Goal.SET
    assert captured['target']==pytest.approx([0,0,1.01,180])
    with pytest.raises(SkillError):validate_skill_params('look_at_point',dict(raw,allow_behind='true'))


def test_gate_guard_only_accepts_the_checked_lookat_target_outside_gate():
    g=MissionGuard(profile());g.phase='verify';g.verify_mode='look_back'
    o=obs(x=19.3,y=2,z=1.05);ref=g.recommend(o)
    assert ref.skill=='look_at_point' and not g.violation(ref,o,ref)
    bad=deepcopy(ref);bad.params['x']=25
    assert g.violation(bad,o,ref)
    o['pose']['x']=16
    assert g.violation(ref,o,ref)
    g.phase='align';assert g.violation(ref,obs(x=13,y=2,z=1.05),ref)


def test_return_leg_transforms_absolute_restore_target_back_to_actual_map():
    g=BlueDrumCycle(profile());g.direction=-1;g.leg.phase='verify'
    g.leg.verify_mode='restore_heading'
    o=obs(x=12.7,y=2,z=1.05,yaw=0)
    ref=g.recommend(o)
    assert ref.skill=='look_at_point' and ref.params['x']<12.7
    applied,reason=g.enforce(ref,o)
    assert not reason and applied.params==ref.params


def test_blue_search_uses_map_travel_but_feedback_remains_small_body_motion():
    g=BlueDrumCycle(profile());g.mode='blue_hover';g.leg.phase='observe';g.traversals=1
    g.blue_hint={'world':[24,1.2,1.45],'quality':.5,'tentative':False}
    o=obs(x=19.3,y=2,z=.2)
    ref=g.recommend(o)
    assert ref.skill=='travel_world' and ref.params['frame']=='map'
    assert ref.params['z']==.2 and ref.params['x']>21
    assert math.dist((19.3,2,.2),tuple(ref.params[k] for k in ('x','y','z')))<=2.505
    assert not g._travel_violation(ref,o,ref)
    o.update(primary_vision=True,visual_assessment={'blue_drum':dict(visible=True,
        certainty='high',camera='down_left',center=[.7,.3],stamp='current',overhead=False)})
    ref=g.recommend(o);assert ref.skill=='move_body'


def test_travel_cannot_override_depth_path_or_rotation_checks():
    g=BlueDrumCycle(profile());g.mode='blue_hover';g.leg.phase='observe'
    o=obs(x=19.3,y=2,z=.2)
    ref=action('travel_world',dict(x=21,y=2,z=.2,frame='map'),'search')
    assert not g._travel_violation(ref,o,ref)
    bad=action('travel_world',dict(x=21,y=2,z=1.4,frame='map'),'bad')
    assert g._travel_violation(bad,o,ref)
    g.survey['obstacles'].append(dict(name='blocked',x=20,y=2,radius_m=.5,error_m=.5))
    assert g._travel_violation(ref,o,ref)


def test_multimodal_request_labels_each_camera_and_preserves_payload(tiny_jpeg):
    images=[tiny_jpeg,tiny_jpeg]
    messages=prompts.build_messages({'primary_vision':True,'model_image_layout':'single_left'},images=images)
    parts=messages[1]['content']
    assert parts[0]['type']=='text' and 'FRONT_LEFT' in parts[0]['text']
    assert parts[2]['type']=='text' and 'DOWN_LEFT' in parts[2]['text']
    assert [base64.b64decode(p['image_url']['url'].split(',')[1]) for p in parts if p['type']=='image_url']==images
