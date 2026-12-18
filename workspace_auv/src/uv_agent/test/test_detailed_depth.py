"""Regression for the first detailed-arena crossing (2026-10-22 13:24)."""
from pathlib import Path
import pytest
import yaml
from uv_agent.mission_guard import MissionGuard, action
from test_mission_guard import obs


def detailed_guard():
    path=Path(__file__).parents[1]/'config/blue_drum_cycle_detailed_profile.yaml'
    g=MissionGuard(yaml.safe_load(path.read_text()))
    g.phase='cross';g.cross_started=True;g.cross_y_m=.021
    g.entry_authority='paired_visual_frames'
    return g


@pytest.mark.parametrize('relative_depth',[.630,.661,.638,.613])
def test_recorded_crossing_poses_have_executable_depth_correction(relative_depth):
    g=detailed_guard()
    o=obs(x=15.281,y=.021,z=relative_depth,yaw=.44)
    o['pose']['origin']=[.691,0,.042,0]
    reference=g.recommend(o)
    assert reference.skill=='move_body'
    assert not g.violation(reference,o,reference)
    assert abs(g._motion_target(reference,o)[2]-g.cross_depth_m)<=.0005
    proposed=action('move_body',dict(dx=1.2,dy=0,dz=0,dyaw=0),'advance without correcting')
    applied,reason=g.enforce(proposed,o)
    assert reason=='crossing depth must track the fixed entry reference'
    assert applied.skill=='move_body' and applied.params['dz']>0


@pytest.mark.parametrize('excess,allowed',[(0.,True),(.0004,True),(.003,False)])
def test_depth_boundary_handles_rounding_but_rejects_real_clearance_violation(excess,allowed):
    g=detailed_guard();g.cross_depth_m=.8
    o=obs(x=15.972,y=.021,z=.672)
    d=action('move_body',dict(dx=1,dy=0,dz=.128+excess,dyaw=0),'depth boundary')
    error=g.violation(d,o,d)
    assert (error=='') is allowed
    if not allowed:assert error=='depth clearance'


def test_detailed_crossing_depth_has_margin_below_surveyed_clearance_limit():
    g=detailed_guard();p=g.survey['pool']
    maximum=p['bottom_z']-p['depth_error_m']-g.vehicle['half_height_m']-.15
    assert maximum-g.cross_depth_m>=.019


@pytest.mark.parametrize('yaw',[0,.1,45,90,179])
def test_rounded_three_dimensional_step_never_exceeds_executor_limit(yaw):
    import math
    g=detailed_guard()
    o=obs(x=13.545,y=-.001,z=.724,yaw=yaw)
    d=g._move(o,(16.545,0,.771),'recorded rejected 3D crossing')
    assert math.sqrt(sum(d.params[k]**2 for k in ('dx','dy','dz')))<=g.max_step(o)+1e-6


def test_model_three_metres_plus_vertical_correction_is_replaced_before_execution():
    g=detailed_guard()
    o=obs(x=13.545,y=.021,z=.733)
    d=action('move_body',dict(dx=3,dy=-.002,dz=.047,dyaw=0),'rounded overshoot')
    applied,reason=g.enforce(d,o)
    assert reason=='phase translation limit'
    assert applied.skill=='move_body' and applied.params['dx']<3
