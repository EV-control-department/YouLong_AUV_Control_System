"""Round-2 review hardening: pure-function tests (no ROS spin needed).

Covers the controls added after the second review (2026-10-20):

* safety envelope: finite values, single-step distance, fence, relative and
  absolute depth, live pose monitor;
* ``run_task`` allowlist + per-task parameter ranges + predicted target;
* ``approach_object`` nearest-to-AUV selection and stand-off;
* capability catalog hiding unimplemented skills;
* skill timeout budget derived from the mission deadline;
* supervisor deadline/stall policy;
* observation freshness recomputation (no frozen ages).
"""

from __future__ import annotations

import json
import math

import pytest

from uv_agent.agent_node import compute_skill_budget
from uv_agent.observation import ObservationConfig, build_observation
from uv_agent.skills import (ALLOWED_TASK_NAMES, SKILL_SPECS, SafetyLimits,
                             SkillError, SkillExecutor, SkillResult,
                             body_to_world, build_catalog, capability_report,
                             check_motion_limits, make_pose_monitor,
                             predict_task_target, validate_skill_params,
                             validate_task_request)
from uv_agent.supervisor import SupervisorConfig, evaluate_agent_status


LIMITS = SafetyLimits()


# --------------------------------------------------------------------------- #
# 1) finite-number validation (review finding 1)
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize('bad', [float('nan'), float('inf'), float('-inf')])
def test_skill_numeric_params_must_be_finite(bad) -> None:
    with pytest.raises(SkillError):
        validate_skill_params('move_to_point', {'x': bad, 'y': 0.0})
    with pytest.raises(SkillError):
        validate_skill_params('move_to_point', {'x': 1.0, 'y': 0.0, 'yaw': bad})


def test_nested_task_params_must_be_finite() -> None:
    with pytest.raises(SkillError):
        validate_skill_params('run_task', {
            'name': 'setx', 'params': {'x': float('nan')}})


# --------------------------------------------------------------------------- #
# 2) static safety envelope (review finding 1)
# --------------------------------------------------------------------------- #
def test_check_motion_rejects_too_long_single_step() -> None:
    with pytest.raises(SkillError, match='max_step_m'):
        check_motion_limits(LIMITS, (0, 0, 0, 0), (6.0, 0, 0, 0))


def test_check_motion_respects_axes_for_distance() -> None:
    # x changes by 10 m but only y is active -> the actual displacement is 0.
    check_motion_limits(LIMITS, (0, 0, 0, 0), (10.0, 0, 0, 0), axes='y')


def test_check_motion_rejects_fence_and_depth() -> None:
    # step check fires first for a fence-sized target unless max_step is raised
    loose_step = SafetyLimits(max_step_m=50.0, max_depth_m=5.0)
    with pytest.raises(SkillError, match='fence_radius_m'):
        check_motion_limits(loose_step, (0, 0, 0, 0), (20.0, 0, 0, 0))
    with pytest.raises(SkillError, match='max_depth_m'):
        check_motion_limits(loose_step, (0, 0, 0, 0), (1.0, 0, 6.0, 0))
    with pytest.raises(SkillError, match='min_relative_z'):
        check_motion_limits(loose_step, (0, 0, 0, 0), (0.0, 0, -2.0, 0))


def test_check_motion_absolute_depth_only_when_enabled() -> None:
    strict = SafetyLimits(max_abs_depth_m=3.5)
    # origin at map z=3.0 + odom z=1.0 -> 4.0 m absolute > 3.5 m
    with pytest.raises(SkillError, match='max_abs_depth_m'):
        check_motion_limits(strict, (0, 0, 0, 0), (0.0, 0, 1.0, 0),
                            origin_z=3.0)
    # shipped default is 0.0 = disabled (SIL canyon origin is already 6.2 m)
    check_motion_limits(SafetyLimits(max_abs_depth_m=0.0), (0, 0, 0, 0),
                        (0.0, 0, 1.0, 0), origin_z=6.2)


def test_body_to_world_uses_the_auv_heading() -> None:
    assert body_to_world((0, 0, 0, 90.0), 1.0, 0.0) == pytest.approx(
        (0.0, 1.0, 0.0, 90.0))


# --------------------------------------------------------------------------- #
# 3) run_task allowlist + parameter bounds (review finding 2)
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize('name', ['bforce', 'wforce', 'bvelocity',
                                  'wvelocity', 'start', 'drop_beacon'])
def test_run_task_allowlist_rejects_dangerous_tasks(name) -> None:
    with pytest.raises(SkillError, match='allowlist'):
        validate_task_request(name, {}, LIMITS)


def test_run_task_allowlist_accepts_position_tasks() -> None:
    assert validate_task_request('setx', {'x': 1.5}, LIMITS) == {'x': 1.5}
    assert validate_task_request('bmovexyz', {'dx': 0.1, 'dy': 0.2, 'dz': 0.0},
                                 LIMITS) == {'dx': 0.1, 'dy': 0.2, 'dz': 0.0}
    assert 'setx' in ALLOWED_TASK_NAMES
    assert 'bforce' not in ALLOWED_TASK_NAMES


def test_run_task_param_ranges_come_from_safety_limits() -> None:
    with pytest.raises(SkillError, match='outside'):
        validate_task_request('setx', {'x': 20.0}, LIMITS)      # fence 15
    with pytest.raises(SkillError, match='outside'):
        validate_task_request('setz', {'z': 6.0}, LIMITS)       # max depth 5
    with pytest.raises(SkillError, match='outside'):
        validate_task_request('bmovex', {'dx': 6.0}, LIMITS)    # max step 5
    with pytest.raises(SkillError, match='outside'):
        validate_task_request('wait', {'duration': 31.0}, LIMITS)
    with pytest.raises(SkillError):
        validate_task_request('setx', {'x': 1.0, 'bogus': 2.0}, LIMITS)


def test_predict_task_target_variants() -> None:
    assert predict_task_target('setx', {'x': 2.0}, (1.0, 3.0, 0.0, 10.0)) == (
        [2.0, 3.0, 0.0, 10.0], [0])
    target, axes = predict_task_target('bmovex', {'dx': 1.0},
                                       (0.0, 0.0, 0.0, 90.0))
    assert target == pytest.approx([0.0, 1.0, 0.0, 90.0])
    assert axes == [0]
    assert predict_task_target('wait', {'duration': 1.0},
                               (0, 0, 0, 0)) is None


# --------------------------------------------------------------------------- #
# 4) live pose monitor (review finding 1)
# --------------------------------------------------------------------------- #
class _Clock:
    def __init__(self) -> None:
        self.now = 0.0

    def __call__(self) -> float:
        return self.now


def test_live_monitor_trips_on_depth_and_pose_loss() -> None:
    clock = _Clock()
    pose = [(0.0, 0.0, 0.0, 0.0)]
    monitor = make_pose_monitor(LIMITS, lambda: pose[0], None, monotonic=clock)
    assert monitor() is None

    pose[0] = (0.0, 0.0, 6.0, 0.0)     # > max_depth_m 5.0 + 0.25
    assert 'depth' in monitor()

    pose[0] = None
    clock.now += 2.0                   # > max(1.0, 2*pose_max_age_s)
    assert monitor() == 'pose lost during motion'


def test_live_monitor_trips_on_fence_and_absolute_depth() -> None:
    clock = _Clock()
    pose = [(20.0, 0.0, 0.0, 0.0)]
    monitor = make_pose_monitor(LIMITS, lambda: pose[0], None, monotonic=clock)
    assert 'fence_radius_m' in monitor()

    strict = SafetyLimits(max_abs_depth_m=3.5)
    pose = [(0.0, 0.0, 1.0, 0.0)]
    monitor = make_pose_monitor(strict, lambda: pose[0],
                                lambda: (0.0, 0.0, 3.0, 0.0),
                                monotonic=clock)
    assert 'max_abs_depth_m' in monitor()


# --------------------------------------------------------------------------- #
# 5) approach_object (review finding 9)
# --------------------------------------------------------------------------- #
def _executor_with_capture() -> tuple[SkillExecutor, dict]:
    executor = object.__new__(SkillExecutor)
    executor.limits = SafetyLimits()
    executor._estimate = lambda *args, **kwargs: 30.0
    captured: dict = {}

    def fake_execute(cmd, target, timeout_s, cancel, *, axes='', label='',
                     monitor=None):
        captured.update(cmd=cmd, target=target, label=label, monitor=monitor)
        return SkillResult(True, '', {})

    executor._execute_basic = fake_execute
    return executor, captured


def test_approach_object_picks_nearest_to_auv_not_to_origin() -> None:
    executor, captured = _executor_with_capture()
    objects = [
        {'class': 'gate', 'world': [1.0, 0.0, 0.0], 'age_s': 0.1},
        {'class': 'gate', 'world': [9.0, 0.0, 0.0], 'age_s': 0.1},
    ]
    result = executor._approach_object(
        {'class': 'gate', 'target_distance_m': 0.5}, 40.0, None,
        lambda: (10.0, 0.0, 0.0, 0.0), lambda: objects, None)

    assert result.success is True
    # object at x=1 is closer to the odom origin but 9 m away; x=9 is 1 m away.
    assert captured['target'][0] == pytest.approx(9.5)
    assert result.data['distance_m'] == pytest.approx(1.0)
    assert result.data['standoff_m'] == pytest.approx(0.5)


def test_approach_object_uses_standoff_distance() -> None:
    executor, captured = _executor_with_capture()
    objects = [{'class': 'gate', 'world': [0.0, 0.0, 0.0], 'age_s': 0.1}]
    for standoff in (0.5, 1.5):
        executor._approach_object(
            {'class': 'gate', 'target_distance_m': standoff}, 40.0, None,
            lambda: (5.0, 0.0, 0.0, 0.0), lambda: objects, None)
        # object at x=0, AUV at x=5: stopping `standoff` short of the object
        # means target x = 0 + standoff.
        assert captured['target'][0] == pytest.approx(standoff)


def test_approach_object_noop_when_already_within_standoff() -> None:
    executor, captured = _executor_with_capture()
    objects = [{'class': 'gate', 'world': [0.0, 0.0, 0.0], 'age_s': 0.1}]
    result = executor._approach_object(
        {'class': 'gate', 'target_distance_m': 0.5}, 40.0, None,
        lambda: (0.3, 0.0, 0.0, 0.0), lambda: objects, None)
    assert result.success is True
    assert result.data['moved'] is False
    assert captured == {}


def test_approach_object_rejects_stale_objects() -> None:
    executor, _captured = _executor_with_capture()
    objects = [{'class': 'gate', 'world': [0.0, 0.0, 0.0], 'age_s': 9.0}]
    result = executor._approach_object(
        {'class': 'gate'}, 40.0, None,
        lambda: (5.0, 0.0, 0.0, 0.0), lambda: objects, None)
    assert result.success is False
    assert 'no fresh object' in result.message


# --------------------------------------------------------------------------- #
# 6) capability catalog (review: advertise only executable skills)
# --------------------------------------------------------------------------- #
def test_catalog_hides_unavailable_skills() -> None:
    names = {entry['name'] for entry in build_catalog()}
    assert 'align_to_class' not in names
    assert 'get_snapshot' not in names
    assert 'approach_object' in names
    full = {entry['name']: entry for entry in build_catalog(available_only=False)}
    assert full['align_to_class']['available'] is False
    assert 'align_class' in full['align_to_class']['unavailable_reason']
    assert full['get_snapshot']['available'] is False


def test_run_task_catalog_exposes_only_allowlisted_names() -> None:
    catalog = {entry['name']: entry for entry in build_catalog()}
    enum = catalog['run_task']['params']['name']['enum']
    assert 'setx' in enum and 'bforce' not in enum and 'start' not in enum


def test_capability_report_documents_the_exclusions() -> None:
    report = capability_report()
    assert report['skills']['align_to_class']['available'] is False
    assert 'bforce' in report['unsafe_tasks']
    assert 'bforce' not in report['allowed_tasks']


# --------------------------------------------------------------------------- #
# 7) mission/skill deadline budget (review finding 5)
# --------------------------------------------------------------------------- #
def test_compute_skill_budget_uses_limits_not_a_hardcoded_10s() -> None:
    assert compute_skill_budget(LIMITS) == pytest.approx(180.0)
    assert compute_skill_budget(LIMITS, timeout_s=60.0) == pytest.approx(60.0)
    assert compute_skill_budget(LIMITS, timeout_s=60.0,
                                remaining_s=30.0) == pytest.approx(30.0)
    assert compute_skill_budget(LIMITS, timeout_override=999.0) == pytest.approx(
        180.0)
    assert compute_skill_budget(LIMITS, remaining_s=0.2) == pytest.approx(1.0)
    assert compute_skill_budget(LIMITS, timeout_s=float('nan')) == pytest.approx(
        180.0)


# --------------------------------------------------------------------------- #
# 8) supervisor status policy (review finding 4)
# --------------------------------------------------------------------------- #
def _status(**mission) -> dict:
    base = {'running': True, 'phase': 'acting', 'phase_age_s': 1.0,
            'deadline_in_s': 100.0, 'active_skill': None}
    base.update(mission)
    return {'mission': base}


def test_supervisor_ignores_idle_agent() -> None:
    assert evaluate_agent_status({'mission': {'running': False}}) is None
    assert evaluate_agent_status({}) is None


def test_supervisor_trips_on_mission_deadline_overrun() -> None:
    reason = evaluate_agent_status(_status(deadline_in_s=-8.0))
    assert reason and 'deadline exceeded' in reason


def test_supervisor_trips_on_skill_overrun_and_stalled_phase() -> None:
    reason = evaluate_agent_status(_status(
        active_skill={'name': 'move_to_point', 'deadline_in_s': -7.0}))
    assert reason and 'move_to_point' in reason
    reason = evaluate_agent_status(
        _status(phase='thinking', phase_age_s=60.0),
        SupervisorConfig(thinking_stall_s=40.0))
    assert reason and 'inference' in reason


def test_supervisor_accepts_healthy_status() -> None:
    assert evaluate_agent_status(_status()) is None


# --------------------------------------------------------------------------- #
# 9) observation freshness is recomputed, not frozen (review finding 10)
# --------------------------------------------------------------------------- #
NOW = 1_700_000_000.0


def test_stored_pose_age_does_not_override_the_reception_time() -> None:
    frozen = {'x': 1.0, 'y': 2.0, 'z': 0.0, 'yaw': 0.0,
              'stamp_age_s': 0.01,            # frozen "fresh" value
              'recv_epoch': NOW - 10.0}       # actually 10 s old
    pose = build_observation({'pose': frozen}, now=NOW)['pose']
    assert pose['stamp_age_s'] == pytest.approx(10.0)
    assert pose['valid'] is False


def test_mcu_age_uses_reception_epoch() -> None:
    mcu = {'armed': True, 'stamp_age_s': 0.0, 'recv_epoch': NOW - 5.0}
    built = build_observation({'mcu': mcu}, now=NOW)['mcu']
    assert built['stamp_age_s'] == pytest.approx(5.0)
    assert built['stale'] is True


def test_object_last_seen_epoch_drives_freshness() -> None:
    objects = [
        {'class': 'gate', 'world': [0, 0, 0], 'age_s': 0.01,
         'last_seen_epoch': NOW - 9.0},       # frozen age, actually stale
        {'class': 'gate', 'world': [1, 0, 0], 'age_s': 9.0,
         'last_seen_epoch': NOW - 0.2},       # fresh last-seen
    ]
    built = build_observation({'objects': objects}, now=NOW,
                              config=ObservationConfig(objects_max_age_s=2.0))
    assert len(built['objects']) == 1
    assert built['objects'][0]['world'] == pytest.approx([1.0, 0.0, 0.0])
    assert built['objects'][0]['age_s'] == pytest.approx(0.2)


def test_skill_specs_are_marked_for_availability() -> None:
    assert SKILL_SPECS['align_to_class'].available is False
    assert SKILL_SPECS['get_snapshot'].available is False
    assert SKILL_SPECS['move_to_point'].available is True
    # catalog must stay JSON serializable (prompt payload)
    json.dumps(build_catalog(available_only=False))


def test_travel_body_uses_body_frame_btravel_and_safety_envelope() -> None:
    """BTRAVEL skill: body-frame straight travel, still bounded by max_step_m."""
    assert validate_skill_params('travel_body', {'dx': 2.5}) == {
        'dx': 2.5, 'dy': 0.0, 'dz': 0.0}
    # static envelope: a 4 m body step is rejected at dispatch, not by the schema
    tight = SafetyLimits(max_step_m=3.0)
    with pytest.raises(SkillError, match='max_step_m'):
        check_motion_limits(tight, (0.0, 0.0, 0.0, 0.0),
                            body_to_world((0.0, 0.0, 0.0, 0.0), 4.0, 0.0), 'xyz')

    # predicted world target of a forward+right body step at yaw=90°
    executor, captured = _executor_with_capture()
    # _dispatch needs a node/action client; exercise the pure prediction instead
    assert body_to_world((0.0, 0.0, 0.0, 90.0), 1.0, 0.0) == pytest.approx(
        (0.0, 1.0, 0.0, 90.0))


def test_transient_health_probe_does_not_discard_configured_backend(monkeypatch):
    from types import SimpleNamespace
    from uv_agent import agent_node

    backend = SimpleNamespace(health=lambda **kw: False, last_error='probe timeout')
    monkeypatch.setattr(agent_node, 'make_backend', lambda *args: backend)
    node = SimpleNamespace(
        _backend_cfg={}, _mock_script=lambda: [],
        get_parameter=lambda name: SimpleNamespace(value={
            'backend': 'online', 'online_base_url': '', 'online_model': '',
            'local_base_url': '', 'local_model': '', 'online_api_key_env': 'AGENT_LLM_API_KEY',
            'online_timeout_s': 60.0}[name]),
        get_logger=lambda: SimpleNamespace(warning=lambda *a: None, error=lambda *a: None),
    )
    assert agent_node.AgentNode._make_backend(node) is backend


def test_guarded_production_instructions_are_english():
    import re
    from uv_agent.mission_guard import GUARDED_SKILLS
    from uv_agent.prompts import render_system_prompt
    catalog = [s for s in build_catalog() if s['name'] in GUARDED_SKILLS]
    assert len(catalog) == 6
    assert not re.search('[\u4e00-\u9fff]', render_system_prompt(catalog))
