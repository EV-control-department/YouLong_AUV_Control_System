from copy import deepcopy
import pytest
from uv_agent.mission_guard import MissionGuard,action
from uv_agent.blue_drum_cycle import BlueDrumCycle
from test_blue_drum_cycle import profile
from test_mission_guard import obs


@pytest.mark.parametrize('distance',[.1,.4,1.5,3.0])
def test_agent_can_choose_short_or_long_steps_on_clear_transit(distance):
    g=MissionGuard(profile());g.phase='transit'
    o=obs(x=2,y=-2,z=.8)
    proposed=action('move_body',dict(dx=distance,dy=0,dz=0,dyaw=0),'chosen by agent')
    applied,reason=g.enforce(proposed,o)
    assert not reason and applied is proposed


def test_phase_corridor_accepts_a_safe_route_without_copying_recommendation():
    g=MissionGuard(profile());g.phase='acquire'
    o=obs(x=11,y=-2,z=.8)
    assert g.recommend(o).params['dy']==0
    proposed=action('move_body',dict(dx=2,dy=2,dz=0,dyaw=0),'diagonal approach chosen by agent')
    applied,reason=g.enforce(proposed,o)
    assert not reason and applied is proposed


@pytest.mark.parametrize('distance',[.2,1.4,3.0])
def test_permitted_crossing_accepts_agent_selected_distance(distance):
    g=MissionGuard(profile());g.phase='cross';g.cross_started=True;g.cross_y_m=2
    o=obs(x=13,y=2,z=1.05)
    d=action('move_body',dict(dx=distance,dy=0,dz=0,dyaw=0),'selected distance')
    assert not g.violation(d,o,g.recommend(o))


def test_milestone_uses_map_coordinate_with_permission_not_post_crossing_images():
    g=MissionGuard(profile());g.phase='cross';g.cross_started=True;g.exit_commanded=True
    g.entry_authority='paired_visual_frames'
    o=obs(x=16.36,y=2,z=1.01);o['pose']['origin']=[.69,0,.04,0]
    assert g.exit_x==17 and g.clearance_x==18.3
    g.update(o)
    assert g.phase=='observe' and g.gate_passed and g.exit_frames==0


def test_coordinate_without_entry_permission_or_successful_command_cannot_advance():
    for permit,command in [(False,True),(True,False)]:
        g=MissionGuard(profile());g.phase='cross';g.cross_started=permit;g.exit_commanded=command
        g.update(obs(x=17.2,y=2,z=1.05))
        assert g.phase=='cross' and not g.gate_passed


def test_fresh_pose_and_valid_corridor_are_still_required_at_milestone():
    for change in [dict(stamp_age_s=1),dict(y=2.8),dict(z=.2)]:
        g=MissionGuard(profile());g.phase='cross';g.cross_started=True;g.exit_commanded=True
        o=obs(x=17.2,y=2,z=1.05);o['pose'].update(change);g.update(o)
        assert not g.gate_passed


def test_next_stage_begins_at_milestone_but_cannot_turn_or_ascend_inside_exit_margin():
    g=BlueDrumCycle(profile());g.leg.phase='cross'
    g.leg.cross_started=True;g.leg.exit_commanded=True;g.leg.cross_y_m=2
    o=obs(x=17.1,y=2,z=1.05);ctx=g.update(o)
    assert g.mode=='blue_hover' and g.traversals==1 and ctx['post_gate_clearance_pending']
    for d in [action('turn_body',{'dyaw':90},''),action('move_body',{'dx':0,'dy':0,'dz':-.5},'')]:
        applied,reason=g.enforce(d,o)
        assert reason and applied.skill=='move_body'
        assert applied.params['dx']>0 and applied.params['dz']==0
    o['pose']['x']=18.6
    assert not g._clearance_pending(o)
    assert g.recommend(o).params['dz']<0


def test_return_milestone_is_mirrored_and_exit_margin_precedes_turnaround():
    g=BlueDrumCycle(profile());g.direction=-1;g.leg.phase='cross'
    # Build the real return leg so pool and obstacle constraints are rotated.
    g._new_leg(-1,obs(x=20,y=2,z=1.05,yaw=180));g.leg.phase='cross'
    g.traversals=1;g.leg.cross_started=True;g.leg.exit_commanded=True;g.leg.cross_y_m=2
    o=obs(x=14.9,y=2,z=1.05,yaw=180);ctx=g.update(o)
    assert g.traversals==2 and g.mode=='turn_to_forward'
    assert ctx['post_gate_clearance_pending']
    d,reason=g.enforce(action('turn_body',{'dyaw':20},''),o)
    assert reason and d.skill=='move_body' and d.params['dx']>0 and d.params['dz']==0


def test_relaxed_distances_do_not_bypass_obstacles_or_stop_line():
    g=MissionGuard(profile());g.phase='acquire'
    o=obs(x=12,y=-2,z=.8)
    d=action('move_body',dict(dx=3,dy=0,dz=0,dyaw=0),'cross too early')
    assert g.violation(d,o,g.recommend(o))
    g.phase='transit';o=obs(x=5,y=-2,z=.8)
    d=action('move_body',dict(dx=1,dy=2,dz=0,dyaw=0),'toward flare')
    assert g.violation(d,o,g.recommend(o))


def test_agent_may_choose_a_longer_crossing_than_recommended_milestone_step():
    g=MissionGuard(profile());g.phase='cross';g.cross_started=True;g.cross_y_m=2
    o=obs(x=16,y=2,z=1.05)
    ref=g.recommend(o)
    assert ref.params['dx']==pytest.approx(1.2)
    longer=action('move_body',dict(dx=2.4,dy=0,dz=0,dyaw=0),'clear straight exit')
    applied,reason=g.enforce(longer,o)
    assert not reason and applied is longer
