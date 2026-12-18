from copy import deepcopy
from uv_agent.visual_assessment import bind_assessment
from uv_agent.mission_guard import front_pair
from uv_agent.blue_drum_cycle import BlueDrumCycle
from uv_agent.protocol import parse_llm_output, Action
from test_blue_drum_cycle import profile


def obs():
    return {'t':100., 'primary_vision':True, 'objects':[],
            'pose':dict(x=22,y=2,z=.2,yaw=0,origin=[0,0,0,0],valid=True,stamp_age_s=.01),
            'detections':{}}


def verdict(**kwargs):
    return dict(gate=dict(visible=True,opening_clear=True,view='front_left',
                         post_centers=[.3,.7],certainty='high'),
                blue_drum=dict(visible=True,view='down_left',center=[.5,.5],
                               overhead=True,certainty='high'),**kwargs)


def test_primary_visual_protocol_preserves_assessment():
    import json
    result=parse_llm_output(json.dumps(dict(thought='Inspect images',skill='wait',
        params={'duration_s':.3},perception=verdict())))
    assert isinstance(result,Action) and result.perception==verdict()


def test_gate_without_yolo_and_negative_vlm_vetoes_yolo():
    o=obs();o['visual_assessment']=bind_assessment(verdict(),[b'front',b'down'],o,o)
    assert front_pair(o)['source']=='primary_vlm'
    o['detections']={'front_left':[dict(class_='dummy')]}
    o['visual_assessment']['gate']['opening_clear']=False
    assert front_pair(o) is None


def test_two_distinct_down_images_complete_hover_without_yolo():
    guard=BlueDrumCycle(profile());guard.mode='blue_hover';o=obs()
    for frame in [b'down1',b'down1']:
        o['visual_assessment']=bind_assessment(verdict(),[b'front',frame],o,o)
        guard.update(o)
    assert guard.deliveries==0 and guard.blue_frames==1
    o['visual_assessment']=bind_assessment(verdict(),[b'front',b'down2'],o,o)
    guard.update(o)
    assert guard.deliveries==1


def test_missing_down_and_moving_or_expired_frame_are_rejected():
    o=obs()
    assert bind_assessment(verdict(),[b'front'],o,o)['blue_drum'] is None
    for delta in [{'x':22.3},{'yaw':5}]:
        f=deepcopy(o);f['pose'].update(delta)
        assert bind_assessment(verdict(),[b'front',b'down'],o,f)['gate'] is None
    f=deepcopy(o);f['t']+=31
    assert bind_assessment(verdict(),[b'front',b'down'],o,f)['gate'] is None


def test_wrong_camera_nonfinite_and_no_overhead_do_not_complete():
    o=obs();v=verdict();v['blue_drum']['view']='front_left'
    assert bind_assessment(v,[b'front',b'down'],o,o)['blue_drum'] is None
    v=verdict();v['blue_drum']['center']=[float('nan'),.5]
    o['visual_assessment']=bind_assessment(v,[b'front',b'down'],o,o)
    assert BlueDrumCycle._blue_view(o) is None
    guard=BlueDrumCycle(profile());guard.mode='blue_hover'
    v=verdict();v['blue_drum']['overhead']=False
    for frame in [b'1',b'2']:
        o['visual_assessment']=bind_assessment(v,[b'front',frame],o,o);guard.update(o)
    assert guard.deliveries==0


def test_policy_retries_action_without_required_visual_assessment():
    import json
    from test_policy import StubBackend, ok
    from uv_agent.policy import decide
    first=json.dumps(dict(thought='Inspect',skill='wait',params={'duration_s':.3}))
    second=json.dumps(dict(thought='Inspect',skill='wait',params={'duration_s':.3},perception=verdict()))
    backend=StubBackend([ok(first),ok(second)])
    o=obs();o['mission_guard']={'phase':'blue_hover'}
    d=decide(backend,o,None,images=[b'front',b'down'])
    assert d.kind=='action' and d.perception['blue_drum']['visible']
    assert len(backend.calls)==2


def test_high_yolo_scores_do_not_override_explicit_negative_model_verdict():
    o=obs();o['detections']={'front_left':[
        {'class':'gate_red_stick','conf':.99,'bbox':[.28,.2,.32,.8]},
        {'class':'gate_green_stick','conf':.99,'bbox':[.68,.2,.72,.8]}],
        'down_left':[{'class':'blue_drump','conf':.99,'bbox':[.4,.4,.6,.6]}]}
    v=verdict();v['gate']['visible']=False;v['blue_drum']['visible']=False
    o['visual_assessment']=bind_assessment(v,[b'front',b'down'],o,o)
    assert front_pair(o) is None and BlueDrumCycle._blue_view(o) is None


def test_post_crossing_images_are_distinct_and_need_an_explicit_visual_verdict():
    from uv_agent.mission_guard import MissionGuard
    guard=MissionGuard(profile());guard.phase='verify'
    guard.cross_started=True;guard.cross_valid=True
    o=obs();o['pose'].update(x=guard.exit_x+.2,z=1.05)
    assert guard._new_frame(dict(o,visual_assessment=bind_assessment({},[b'frame_only'],o,o)))
    clear={'gate':dict(visible=False,view='front_left',certainty='high')}
    for frame in [b'fresh1', b'fresh1']:
        o['visual_assessment']=bind_assessment(clear,[frame],o,o)
        guard.update(o)
    assert guard.exit_frames==1 and not guard.gate_passed
    o['visual_assessment']=bind_assessment(clear,[b'fresh2'],o,o)
    guard.update(o)
    assert guard.gate_passed and guard.phase=='observe'


def test_exit_coordinate_alone_still_cannot_prove_a_crossing():
    from uv_agent.mission_guard import MissionGuard
    guard=MissionGuard(profile());guard.phase='verify'
    o=obs();o['pose'].update(x=guard.exit_x+.2,z=1.05)
    for frame in [b'fresh1',b'fresh2']:
        o['visual_assessment']=bind_assessment({},[frame],o,o);guard.update(o)
    assert not guard.gate_passed


def test_front_sighting_cannot_satisfy_down_only_perception_contract():
    import json
    from test_policy import StubBackend,ok
    from uv_agent.policy import decide
    o=obs();o['mission_guard']={'phase':'blue_hover'}
    wrong=verdict();wrong['blue_drum']['view']='front_left'
    right=verdict();right['blue_drum']['visible']=False;right['blue_drum']['overhead']=False
    def output(v):return json.dumps(dict(thought='Inspect both labelled cameras',skill='wait',params={'duration_s':.3},perception=v))
    backend=StubBackend([ok(output(wrong)),ok(output(right))])
    decision=decide(backend,o,None,images=[b'front',b'down'])
    assert len(backend.calls)==2 and decision.perception['blue_drum']['visible'] is False
