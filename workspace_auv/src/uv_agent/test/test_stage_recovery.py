from copy import deepcopy
from uv_agent.mission_guard import MissionGuard, action
from uv_agent.blue_drum_cycle import BlueDrumCycle
from test_blue_drum_cycle import profile
from test_mission_guard import obs


def test_satisfied_gate_at_budget_boundary_advances_before_timeout():
    guard=MissionGuard(profile());guard.phase='dive';guard.phase_steps=4
    guard.update(obs(z=.8))
    assert guard.phase=='transit' and not guard.failure and not guard.recovery_events


def test_missing_gate_evidence_recovers_twice_but_never_skips_crossing():
    guard=MissionGuard(profile());guard.phase='align'
    for step,attempt in [(10,1),(20,2)]:
        guard.phase_steps=step
        context=guard.update(obs(x=13,y=2,z=1.05))
        assert guard.phase=='align' and not guard.failure
        assert context['recovery_attempt']==attempt
        assert context['stage_budget']==10*(attempt+1)
        assert not guard.cross_started and not guard.gate_passed
    guard.phase_steps=30;guard.update(obs(x=13,y=2,z=1.05))
    assert guard.phase=='failed' and '2 recovery attempts' in guard.failure


def test_verification_at_budget_boundary_can_complete_with_evidence():
    guard=MissionGuard(profile());guard.phase='verify';guard.phase_steps=4
    guard.cross_started=True;guard.cross_valid=True;guard.exit_frames=1
    guard.update(obs(x=guard.exit_x+.1,y=2,z=1.05,frame=77))
    assert guard.phase=='observe' and guard.gate_passed and not guard.failure


def test_verification_timeout_does_not_invent_passage():
    guard=MissionGuard(profile());guard.phase='verify';guard.phase_steps=4
    guard.update(obs(x=guard.exit_x+.1,y=2,z=1.05))
    assert guard.phase=='verify' and not guard.gate_passed and not guard.failure


def test_actual_crossing_failure_remains_fatal():
    guard=MissionGuard(profile());guard.phase='cross';guard.cross_started=True
    guard.update(obs(x=16,y=3,z=1.05))
    assert guard.phase=='failed' and not guard.gate_passed


def test_blue_search_recovers_with_fresh_budget_and_no_fake_checkpoint():
    guard=BlueDrumCycle(profile());guard.mode='blue_hover';guard.traversals=1
    o=obs(x=22,y=2,z=.2)
    for step,attempt in [(65,1),(130,2)]:
        guard.mode_steps=step;ctx=guard.update(o)
        assert guard.mode=='blue_hover' and not guard.failure and guard.deliveries==0
        assert ctx['recovery_attempt']==attempt and ctx['stage_budget']==65*(attempt+1)
        assert guard.search_index==attempt
    guard.mode_steps=195;guard.update(o)
    assert guard.failure and guard.deliveries==0


def test_turn_success_on_budget_boundary_advances_without_failure():
    guard=BlueDrumCycle(profile());guard.mode='turn_to_return';guard.mode_steps=20
    guard.update(obs(x=22,y=2,z=.2,yaw=180))
    assert guard.mode=='return_departure' and not guard.failure


def test_legacy_profile_can_disable_recovery():
    cfg=deepcopy(profile());cfg['mission']['recovery']['enabled']=False
    guard=MissionGuard(cfg);guard.phase='align';guard.phase_steps=10
    guard.update(obs(x=13,y=2,z=1.05))
    assert guard.phase=='failed' and not guard.recovery_events


def test_stall_recovery_triggers_before_step_budget_and_needs_successful_hold():
    guard=MissionGuard(profile());guard.phase='align'
    o=obs(x=13,y=2,z=1.05)
    for step in range(7):
        guard.phase_steps=step;guard.update(o)
    assert guard.phase_steps<10 and guard.recovery_attempts['align']==1
    assert guard.recovery_events[-1]['trigger']=='no_progress'
    command,reason=guard.enforce(action('turn_body',{'dyaw':-12},'scan'),o)
    assert command.skill=='hold' and reason
    guard.record_result(command,{'success':False})
    assert guard.recovery_hold
    guard.record_result(command,{'success':True})
    assert not guard.recovery_hold


def test_regular_progress_does_not_trigger_early_recovery():
    guard=MissionGuard(profile());guard.phase='transit'
    for step in range(9):
        guard.phase_steps=step;guard.update(obs(x=1+step*.5,y=-2))
    assert not guard.recovery_events


def test_repeated_telemetry_context_reads_do_not_exhaust_recovery():
    guard=MissionGuard(profile());guard.phase='align'
    o=obs(x=13,y=2,z=1.05)
    for _ in range(100):guard.update(o);guard._context(o)
    assert not guard.recovery_events and not guard.failure


def test_verify_recovery_closed_loop_looks_back_then_restores_heading():
    import math
    from uv_agent.visual_assessment import bind_assessment
    from uv_agent.mission_guard import wrap
    guard=MissionGuard(profile());guard.phase='verify';guard.phase_steps=4
    guard.cross_started=True;guard.cross_valid=True
    x,y,z,yaw=guard.exit_goal_x,2.,1.05,0.
    turns=[];trace=[]
    for frame in range(50):
        o=obs(x=x,y=y,z=z,yaw=yaw,frame=frame);o.update(t=100+frame,primary_vision=True)
        v={'gate':dict(visible=True,view='front_left',post_centers=[.25,.75],certainty='high')}
        o['visual_assessment']=bind_assessment(v,[str(frame).encode()],o,o)
        guard.update(o);trace.append((guard.phase,guard.verify_mode,x,yaw))
        if guard.phase=='observe':break
        d,reason=guard.enforce(action('move_body',{'dx':.5,'dy':0,'dz':0},'bad'),o)
        if d.skill=='move_body':
            a=math.radians(yaw)
            x+=math.cos(a)*d.params['dx']-math.sin(a)*d.params['dy']
            y+=math.sin(a)*d.params['dx']+math.cos(a)*d.params['dy']
            z+=d.params['dz']
        if d.skill=='look_at_point':
            assert guard._rotation_clear(o)
            turns.append(d.params)
            yaw=math.degrees(math.atan2(d.params['y']-y,d.params['x']-x))
        if d.skill=='turn_body':
            assert guard._rotation_clear(o)
            turns.append(d.params['dyaw']);yaw=wrap(yaw+d.params['dyaw'])
        guard.record_result(d,{'success':True})
    else:raise AssertionError(trace)
    assert guard.gate_passed and abs(yaw)<=4 and turns
    assert any(mode=='inspect_back' for _,mode,_,_ in trace)
    assert guard.lookback_frames==2
    assert not guard.failure


def test_verify_cannot_rotate_inside_gate_or_fake_lookback_from_duplicate_images():
    from uv_agent.visual_assessment import bind_assessment
    guard=MissionGuard(profile());guard.phase='verify';guard.verify_mode='look_back'
    guard.cross_started=True;guard.cross_valid=True
    o=obs(x=16,y=2,z=1.05)
    reference=guard.recommend(o)
    assert guard.violation(action('turn_body',{'dyaw':20},''),o,reference)
    guard.verify_mode='inspect_back'
    o=obs(x=19.3,y=2,z=1.05,yaw=180);o.update(t=100,primary_vision=True)
    v={'gate':dict(visible=True,view='front_left',post_centers=[.25,.75],certainty='high')}
    for _ in range(3):
        o['visual_assessment']=bind_assessment(v,[b'same'],o,o);guard.update(o)
    assert guard.lookback_frames==1 and not guard.gate_passed


def test_weak_blue_hint_is_discarded_on_second_recovery():
    guard=BlueDrumCycle(profile());guard.mode='blue_hover';guard.traversals=1
    guard.blue_hint={'world':[23,1,1.4],'tentative':True}
    o=obs(x=22,y=2,z=.2)
    for step in (65,130):guard.mode_steps=step;guard.update(o)
    assert guard.use_coarse_search and guard.blue_hint is None
    assert guard.deliveries==0


def test_blue_short_dropout_preserves_position_before_resuming_search():
    from uv_agent.visual_assessment import bind_assessment
    guard=BlueDrumCycle(profile());guard.mode='blue_hover';guard.traversals=1
    o=obs(x=22,y=2,z=.2);o.update(t=100,primary_vision=True)
    v={'blue_drum':dict(visible=True,view='down_left',center=[.65,.3],overhead=False,certainty='high')}
    o['visual_assessment']=bind_assessment(v,[b'front',b'down'],o,o);guard.update(o)
    assert guard.last_blue_target
    guard.mode_steps=1;o['visual_assessment']=bind_assessment({},[b'front',b'down2'],o,o)
    guard.update(o)
    assert guard.recommend(o).skill=='wait' and guard.search_index==0
    guard.mode_steps=3;guard.update(o)
    assert guard.recommend(o).skill=='move_body'
    guard.mode_steps=5;guard.update(o)
    assert guard.deliveries==0


def test_local_detour_is_checked_and_mandatory_hold_precedes_it():
    guard=MissionGuard(profile());guard.phase='transit';guard.phase_steps=16
    o=obs(x=5,y=-2,z=.8);guard.update(o)
    assert guard.recovery_waypoint
    hold=guard.recommend(o);assert hold.skill=='hold'
    guard.record_result(hold,{'success':True})
    detour=guard.recommend(o)
    assert detour.skill=='move_body' and not guard.violation(detour,o,detour)


def test_no_local_detour_can_bypass_obstacle_envelopes():
    cfg=deepcopy(profile());cfg['survey']['obstacles']=[dict(name='blocked',x=5,y=-2,radius_m=20,error_m=1)]
    guard=MissionGuard(cfg);guard.phase='transit';guard.phase_steps=16
    o=obs(x=5,y=-2,z=.8);guard.update(o)
    assert guard.recovery_waypoint is None
    hold=guard.recommend(o);guard.record_result(hold,{'success':True})
    d,_=guard.enforce(action('move_body',{'dx':1,'dy':0,'dz':0},''),o)
    assert d.skill=='hold'


def test_unconfirmed_centred_drum_triggers_a_small_safe_viewpoint_change():
    from uv_agent.visual_assessment import bind_assessment
    guard=BlueDrumCycle(profile());guard.mode='blue_hover';guard.traversals=1
    guard.leg.phase='observe'
    o=obs(x=22,y=2,z=.2);o.update(t=100,primary_vision=True)
    v={'blue_drum':dict(visible=True,view='down_left',center=[.5,.5],overhead=False,certainty='high')}
    for step in range(7):
        guard.mode_steps=step
        o['visual_assessment']=bind_assessment(v,[b'front',str(step).encode()],o,o);guard.update(o)
    assert guard.recovery_hold and guard.reobserve_target and guard.deliveries==0
    hold=guard.recommend(o);guard.record_result(hold,{'success':True})
    d=guard.recommend(o)
    assert d.skill=='move_body' and abs(d.params['dy'])==.12
    assert not guard.leg.violation(d,o,d,min_depth_m=.18)


def test_weak_hint_cannot_repopulate_discarded_search_target():
    guard=BlueDrumCycle(profile());guard.use_coarse_search=True
    obj={'class':'blue_drump','world':[23,1,1.4],
         'localization':{'localization_quality':.12,'support_ratio':1.,'effective_baseline_m':1.,'ray_residual_m':.1}}
    for _ in range(3):guard._remember_blue({'objects':[obj]})
    assert guard.blue_hint is None
    obj['localization']['localization_quality']=.8
    guard._remember_blue({'objects':[obj]})
    assert guard.blue_hint and not guard.use_coarse_search


def test_entire_cycle_with_three_lookback_fallbacks_fits_total_budget():
    import math
    from uv_agent.mission_guard import wrap
    from uv_agent.visual_assessment import bind_assessment
    config=profile();config['mission']['crossing_completion']='visual_verification'
    guard=BlueDrumCycle(config);x,y,z,yaw=.7,0.,.04,0.
    last={};lookbacks=0
    for frame in range(400):
        o=obs(x=x,y=y,z=z,yaw=yaw,frame=frame)
        o.update(t=1000+frame,primary_vision=True,last_skill=last,
                 objects=[{'class':'blue_drump','world':[22,2,1.4],
                    'localization':{'localization_quality':.8,'support_ratio':1.,
                                    'effective_baseline_m':1.,'ray_residual_m':.1}}])
        # Deliberately inconclusive forward exit views force every leg to use
        # the physical look-back route, rather than a coordinate-only skip.
        v={'gate':dict(visible=True,opening_clear=True,view='front_left',
                      post_centers=[.3,.7],certainty='high')}
        if math.hypot(x-22,y-2)<.15:
            v['blue_drum']=dict(visible=True,view='down_left',center=[.5,.5],
                               overhead=True,certainty='high')
        o['visual_assessment']=bind_assessment(v,[f'f{frame}'.encode(),f'd{frame}'.encode()],o,o)
        guard.update(o)
        d,_=guard.enforce(action('move_body',{'dx':3,'dy':0,'dz':0},'ignored'),o)
        if d.kind=='final':
            assert d.status=='success', (frame,d.report,guard.phase)
            break
        if d.skill=='move_body':
            a=math.radians(yaw)
            x+=math.cos(a)*d.params['dx']-math.sin(a)*d.params['dy']
            y+=math.sin(a)*d.params['dx']+math.cos(a)*d.params['dy'];z+=d.params['dz']
        elif d.skill=='travel_world':
            yaw=math.degrees(math.atan2(d.params['y']-y,d.params['x']-x))
            x,y,z=d.params['x'],d.params['y'],d.params['z']
        elif d.skill=='look_at_point':
            if guard.mode=='gate' and guard.leg.verify_mode=='look_back':lookbacks+=1
            yaw=math.degrees(math.atan2(d.params['y']-y,d.params['x']-x))
        elif d.skill=='turn_body':
            if guard.mode=='gate' and guard.leg.verify_mode=='look_back':lookbacks+=1
            yaw=wrap(yaw+d.params['dyaw'])
        guard.record_result(d,{'success':True});last={'name':d.skill,'ok':True}
    else:raise AssertionError((guard.phase,guard.failure,guard.traversals,guard.deliveries))
    assert lookbacks==3 and guard.traversals==3 and guard.deliveries==2


def test_model_cannot_terminate_recoverable_gate_or_blue_stage_early():
    from uv_agent.policy import Decision
    failure=Decision(kind='final',status='failure',report='YOLO missed the target')
    gate=MissionGuard(profile());gate.phase='align'
    d,reason=gate.enforce(failure,obs(x=13,y=2,z=1.05))
    assert d.kind=='action' and 'early failure' in reason
    cycle=BlueDrumCycle(profile());cycle.mode='blue_hover';cycle.leg.phase='observe'
    d,reason=cycle.enforce(failure,obs(x=22,y=2,z=.2))
    assert d.kind=='action' and 'early failure' in reason
