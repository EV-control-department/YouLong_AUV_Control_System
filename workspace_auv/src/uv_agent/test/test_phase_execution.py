from copy import deepcopy
from types import SimpleNamespace

import pytest

from uv_agent.phase_execution import PhaseExecution, eligible
from uv_agent.policy import Decision
from uv_agent.prompts import build_messages


def observation(phase='transit'):
    return dict(mission='old redundant mission ' * 1000, primary_vision=True,
                pose=dict(valid=True, stamp_age_s=.01, origin=[0, 0, 0, 0]),
                safety=dict(estop=False, actuation_enabled=True),
                camera_ok=dict(front=True), last_skill=dict(ok=True),
                mission_guard=dict(phase=phase, round=1, gate_traversals=0,
                                   travel_direction='forward', recommended_action={}))


class Guard:
    def recommend(self, obs):
        return Decision(kind='action', skill='move_body', params=dict(dx=1, dy=0, dz=0))


@pytest.mark.parametrize('phase', ['align', 'verify', 'blue_hover', 'flare_approach', 'complete'])
def test_visual_or_completion_phases_cannot_be_delegated(phase):
    o = observation(phase)
    assert not eligible(o) and not PhaseExecution().arm(phase, o)


@pytest.mark.parametrize('change', ['phase', 'round', 'gate_traversals', 'travel_direction',
                                   'origin', 'recovery_attempt', 'estop', 'stale', 'failure'])
def test_fresh_state_revokes_old_authorization(change):
    o = observation(); runner = PhaseExecution()
    assert runner.arm('transit', o)
    current = deepcopy(o)
    if change == 'origin': current['pose']['origin'][0] = 1
    elif change == 'estop': current['safety']['estop'] = True
    elif change == 'stale': current['pose']['stamp_age_s'] = 1
    elif change == 'failure': current['last_skill']['ok'] = False
    else: current['mission_guard'][change] = 'changed'
    assert runner.next(current, Guard()) is None


def test_local_execution_has_bounded_count_time_and_contact_permissions():
    clock = [0.]; runner = PhaseExecution(clock=lambda: clock[0]); o = observation()
    assert runner.arm('transit', o)
    for _ in range(4):
        assert runner.next(o, Guard()).skill == 'move_body'
        runner.record_result(dict(success=True))
    assert runner.next(o, Guard()) is None
    assert runner.arm('transit', o)
    clock[0] = 56
    assert runner.next(o, Guard()) is None
    o = observation('cross'); guard = Guard()
    guard.leg = SimpleNamespace(cross_started=True, cross_valid=True, entry_authority=None)
    assert runner.arm('cross', o)
    assert runner.next(o, guard) is None
    guard.leg.entry_authority = 'paired_visual_frames'
    assert runner.arm('cross', o) and runner.next(o, guard) is not None
    guard.leg.cross_valid = False
    assert runner.next(o, guard) is None


def test_compact_route_removes_redundant_mission_but_keeps_visual_contracts():
    o = observation(); original = build_messages(o)
    o['compact_context'] = True
    compact = build_messages(o)
    assert len(str(compact)) < len(str(original)) * .5
    assert 'NED' in compact[0]['content'] and 'FOUR verified gate' in compact[1]['content']
    assert 'old redundant mission' not in str(compact)
    for phase, field in [('align', 'perception.gate'), ('blue_hover', 'perception.blue_drum')]:
        o['mission_guard']['phase'] = phase
        messages = build_messages(o)
        assert 'PRIMARY VISUAL AUTHORITY' in messages[1]['content']
        assert field in messages[1]['content']


def test_authorization_is_rechecked_after_model_observation_before_dispatch():
    o=observation();runner=PhaseExecution();guard=Guard()
    assert runner.arm('transit',o)
    proposed=runner.next(o,guard)
    assert proposed is not None
    # Mirrors guard.update(fresh_obs) changing phase after the initial next().
    fresh=deepcopy(o);fresh['mission_guard']['phase']='align'
    assert not runner.valid(fresh,guard)
    runner.clear()
    assert runner.next(fresh,guard) is None


@pytest.mark.parametrize('name, params',[
    ('move_body',dict(dx=2.,dy=0.,dz=0.)),
    ('travel_world',dict(x=2.,y=0.,z=.5,frame='odom')),
    ('turn_body',dict(dyaw=90.)),
    ('look_at_point',dict(x=2.,y=2.,frame='odom'))])
def test_macro_remaining_budget_reaches_basic_motion(name,params):
    from uv_agent.skills import SkillExecutor,SkillResult,SafetyLimits,validate_skill_params
    # Exercise the real dispatcher, not just a timeout helper.
    e=object.__new__(SkillExecutor);e.limits=SafetyLimits()
    e._estimate=lambda *a:100.
    captured=[]
    e._execute_basic=lambda cmd,target,budget,cancel,**kw:captured.append(budget) or SkillResult(True)
    e._dispatch(name,validate_skill_params(name,params),3.,None,
                lambda:(0.,0.,.5,0.),None,None,0,lambda:(0.,0.,0.,0.))
    assert captured and captured[0]<=3.
