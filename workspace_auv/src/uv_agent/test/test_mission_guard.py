"""Regression/adversarial tests: model prose cannot bypass SAUVC evidence."""
from copy import deepcopy
from pathlib import Path

import pytest
import yaml

from uv_agent.mission_guard import MissionGuard, action, front_pair, map_pose
from uv_agent.policy import Decision
from uv_agent.observation import build_observation, detections_from_detection_array
from types import SimpleNamespace


@pytest.fixture
def guard():
    path = Path(__file__).parents[1] / 'config/sauvc_finals_profile.yaml'
    return MissionGuard(yaml.safe_load(path.read_text()))


def obs(x=.7, y=0, z=.8, yaw=0, frame=1, pair=False):
    detections = []
    if pair:
        detections = [
            {'class': 'gate_red_stick', 'conf': .9, 'bbox': [.28, .2, .32, .8]},
            {'class': 'gate_green_stick', 'conf': .9, 'bbox': [.68, .2, .72, .8]},
        ]
    return {'pose': {'x': x, 'y': y, 'z': z, 'yaw': yaw, 'origin': [0, 0, 0, 0],
                     'valid': True, 'stamp_age_s': .01},
            'safety': {'estop': False, 'actuation_enabled': True, 'limits': {'max_step_m': 3}},
            'camera_ok': {'front': True}, 'detections': {'front_left': detections},
            'detection_stamps': {'front_left': frame}, 'last_skill': {}}


def test_past_gate_coordinate_and_model_success_do_not_prove_passage(guard):
    o = obs(x=17)
    guard.update(o)
    d, reason = guard.enforce(Decision(kind='final', status='success'), o)
    assert d.kind != 'final' or d.status != 'success'
    assert reason and not guard.gate_passed


def test_replay_original_run_stops_long_forward_moves_near_gate(guard):
    guard.phase = 'acquire'
    o = obs(x=13.4)
    guard.update(o)
    d, reason = guard.enforce(action('move_body', {'dx': 1.5, 'dy': 0, 'dz': 0}, '继续直行'), o)
    assert reason == 'phase translation limit'
    assert d.skill == 'move_body' and abs(d.params['dx']) <= .5
    assert guard.phase == 'acquire'


@pytest.mark.parametrize('skill,params', [('run_task', {'name': 'travel'}),
                                        ('run_macro', {'name': 'cross'}),
                                        ('approach_object', {'class': 'gate_red_stick'}),
                                        ('move_to_point', {'x': 18, 'y': 0}),
                                        ('travel_body', {'dx': 3})])
def test_no_skill_can_bypass_phase_corridor(guard, skill, params):
    guard.phase = 'align'
    o = obs(x=14, y=2, z=1.05)
    d, reason = guard.enforce(action(skill, params, ''), o)
    assert reason and d.skill != skill


def test_dive_increment_is_depth_error_and_no_horizontal_motion(guard):
    o = obs(z=.039)
    d, reason = guard.enforce(action('move_body', {'dx': 3, 'dy': 0, 'dz': .8}, ''), o)
    assert reason
    assert d.params['dx'] == d.params['dy'] == 0
    assert d.params['dz'] <= .5


def test_alignment_requires_two_distinct_frames(guard):
    guard.phase = 'align'
    o = obs(x=14, y=2, z=1.05, pair=True)
    guard.update(o)
    assert guard.aligned_frames == 1
    guard.update(o)
    assert guard.phase == 'align' and guard.aligned_frames == 1
    o['detection_stamps']['front_left'] = 2
    guard.update(o)
    assert guard.phase == 'cross' and guard.cross_started


def test_single_post_or_stereo_mismatched_posts_cannot_unlock_crossing(guard):
    guard.phase = 'align'
    o = obs(x=14, y=2, z=1.05, pair=True)
    o['detections']['front_right'] = [o['detections']['front_left'].pop()]
    for frame in range(3):
        o['detection_stamps']['front_left'] = frame
        guard.update(o)
    assert front_pair(o) is None and guard.phase == 'align'


def test_no_forward_motion_while_aligning_without_evidence(guard):
    guard.phase = 'align'
    o = obs(x=14, y=2, z=1.05)
    d, reason = guard.enforce(action('move_body', {'dx': .5, 'dy': 0, 'dz': 0}, ''), o)
    assert reason and d.skill == 'turn_body'


def test_uncertainty_inflated_obstacle_blocks_swept_path(guard):
    guard.phase = 'transit'
    o = obs(x=5.2, y=.5)
    d, reason = guard.enforce(action('move_body', {'dx': 1.5, 'dy': 0, 'dz': 0}, ''), o)
    assert reason  # reference route also cannot enter the obstacle envelope
    assert d.skill in ('move_body', 'hold')
    if d.skill == 'move_body':
        assert d.params['dx'] == 0


def test_cross_failure_invalidates_future_claim(guard):
    guard.phase, guard.cross_started = 'cross', True
    guard.record_result(action('move_body', {'dx': .5}, ''), {'success': False})
    guard.update(obs(x=18, y=2, z=1.05))
    assert guard.phase == 'failed' and not guard.gate_passed


def test_full_evidence_chain_then_success_only_after_hold(guard):
    guard.phase = 'align'
    for frame in (1, 2):
        guard.update(obs(x=14, y=2, z=1.05, pair=True, frame=frame))
    assert guard.phase == 'cross'
    guard.exit_commanded = True
    guard.update(obs(x=guard.exit_x, y=2, z=1.05, frame=3))
    assert guard.phase == 'verify' and not guard.gate_passed
    for frame in (4, 5):
        guard.update(obs(x=guard.exit_x, y=2, z=1.05, frame=frame))
    assert guard.phase == 'observe' and guard.gate_passed
    o = obs(x=20.2, y=2, z=1.05)
    o['detections']['front_left'] = [{'class': 'blue_drump', 'conf': .8, 'bbox': [.4, .5, .6, .7]}]
    for frame in (6, 7):
        o['detection_stamps']['front_left'] = frame
        guard.update(o)
    assert guard.phase == 'complete'
    d, _ = guard.enforce(Decision(kind='final', status='success'), o)
    assert d.skill == 'hold'
    o['last_skill'] = {'name': 'hold', 'ok': True}
    d, reason = guard.enforce(Decision(kind='final', status='success'), o)
    assert d.kind == 'final' and d.status == 'success' and not reason


def test_idle_budget_cannot_enable_endless_wait_or_memory(guard):
    guard.phase = 'transit'
    o = obs(x=4, y=-1)
    for _ in range(2):
        guard.record_result(action('remember', {}, ''), {'success': True})
    d, reason = guard.enforce(action('remember', {}, ''), o)
    assert reason and d.skill == 'move_body'


def test_prelaunch_map_pose_is_not_confused_with_odom(guard):
    o = obs(x=1, y=0, yaw=0)
    o['pose']['origin'] = [10, 20, .2, 90]
    assert map_pose(o) == pytest.approx((10, 21, 1, 90))


def test_detection_adapter_retains_names_normalized_bbox_and_frame_time():
    det = SimpleNamespace(class_id=3, confidence=.9, bbox_x1=64, bbox_y1=48,
                          bbox_x2=128, bbox_y2=432)
    msg = SimpleNamespace(camera_name='front_left',
                          header=SimpleNamespace(stamp=SimpleNamespace(sec=100, nanosec=0)),
                          detections=[det])
    raw = detections_from_detection_array(msg, {3: 'gate_red_stick'})
    o = build_observation({'detections': raw, 'image_size': {'front_left': (640, 480)}}, now=100.1)
    d = o['detections']['front_left'][0]
    assert d['class'] == 'gate_red_stick'
    assert d['bbox'] == [.1, .1, .2, .9]
    assert o['detection_stamps']['front_left'] == 100


def test_other_camera_refresh_cannot_reuse_same_alignment_frame(guard):
    guard.phase = 'align'
    o = obs(x=14, y=2, z=1.05, pair=True)
    guard.update(o)
    o['detection_stamps']['front_right'] = 2
    guard.update(o)
    assert guard.phase == 'align' and guard.aligned_frames == 1


@pytest.mark.parametrize('profile', ['sauvc_finals_profile.yaml', 'sauvc_finals_relocated_profile.yaml',
                                   'sauvc_random_3615778749_profile.yaml',
                                   'sauvc_clear_gate_3615778749_profile.yaml'])
def test_adversarial_straight_line_model_completes_only_via_guarded_route(profile):
    guard = MissionGuard(yaml.safe_load((Path(__file__).parents[1] / 'config' / profile).read_text()))
    # Closed-loop regression for the original failure: an uncooperative model
    # keeps requesting a long forward move, even in dive/align/verify.
    o = obs(z=.039)
    visited = []
    for step in range(80):
        o['detection_stamps']['front_left'] = step + 1
        o['detections'] = obs(pair=guard.phase in ('align', 'cross'))['detections']
        if guard.phase == 'observe':
            o['detections']['front_left'] = [
                {'class': 'blue_drump', 'conf': .9, 'bbox': [.4, .5, .6, .7]}]
        guard.update(o)
        visited.append(guard.phase)
        proposed = (Decision(kind='final', status='success') if guard.phase == 'complete'
                    else action('move_body', {'dx': 3, 'dy': 0, 'dz': 0}, '一直前进'))
        chosen, reason = guard.enforce(proposed, o)
        assert guard.phase != 'failed', guard.failure
        if chosen.kind == 'final':
            assert chosen.status == 'success'
            assert guard.gate_passed and guard.observation_done
            break
        if chosen.skill == 'move_body':
            target = guard._motion_target(chosen, o)
            o['pose'].update(zip(('x', 'y', 'z', 'yaw'), target))
        elif chosen.skill == 'turn_body':
            o['pose']['yaw'] += chosen.params['dyaw']
        o['last_skill'] = {'name': chosen.skill, 'ok': True}
        guard.record_result(chosen, {'success': True})
    else:
        pytest.fail(f'phase sequence stalled: {visited}')
    assert set(visited) == {'dive', 'transit', 'acquire', 'align', 'cross', 'verify', 'observe', 'complete'}


def test_schema_error_uses_independently_validated_phase_action(guard):
    guard.phase = 'acquire'
    o = obs(x=10, y=-1)
    proposed = Decision(kind='safe_hold', skill='hold', reason="invalid_output: missing 'skill' or 'final'",
                        raw_text='{"thought":"Continue forward."}', backend='openai', latency_ms=2000)
    d, reason = guard.enforce(proposed, o)
    assert d.kind == 'action' and d.skill == 'move_body'
    assert d.params['dx'] <= .5
    assert reason.startswith('invalid_output:')
    assert d.raw_text == proposed.raw_text and d.latency_ms == 2000
    o['safety']['estop'] = True
    d, reason = guard.enforce(proposed, o)
    assert d.skill == 'hold'  # recovery is subject to the same live safety check


def test_near_gate_posts_may_span_most_of_the_camera(guard):
    # 57.19-degree HFOV and a front camera 0.23m ahead of the vehicle:
    # at the staging line both true posts can be near the image edges.
    o = obs(x=14.3, y=2, z=1.05, pair=True)
    o['detections']['front_left'][0]['bbox'] = [.02, .1, .06, .95]
    o['detections']['front_left'][1]['bbox'] = [.94, .1, .98, .95]
    assert front_pair(o) is not None


def test_depth_residual_is_not_accumulated_across_motion_steps(guard):
    guard.phase = 'transit'
    o = obs(x=3, y=guard.cfg['bypass_y'], z=.72)
    for _ in range(8):
        d = guard.recommend(o)
        target = guard._motion_target(d, o)
        assert target[2] == pytest.approx(.8, abs=.002)
        # Emulate a repeatable 8cm buoyancy/control arrival residual.
        o['pose'].update(zip(('x', 'y', 'z', 'yaw'), target))
        o['pose']['z'] -= .08
    assert o['pose']['z'] == pytest.approx(.72, abs=.002)


def test_crossing_uses_fixed_command_depth_despite_arrival_residual(guard):
    guard.phase, guard.cross_started = 'cross', True
    o = obs(x=14.3, y=2, z=.97)
    for frame in range(8):
        if guard.phase != 'cross':
            break
        o['detection_stamps']['front_left'] = frame
        d, _ = guard.enforce(guard.recommend(o), o)
        target = guard._motion_target(d, o)
        assert target[2] == pytest.approx(1.05, abs=.002)
        o['pose'].update(zip(('x', 'y', 'z', 'yaw'), target))
        o['pose']['z'] -= .08
        guard.record_result(d, {"success": True})
        guard.update(o)
        assert not guard.failure


def test_crossing_completed_during_inference_never_commands_backwards(guard):
    guard.phase, guard.cross_started = 'cross', True
    o = obs(x=guard.exit_goal_x+.1, y=2, z=1.05)
    # The phase observation preceded a slow model call; fresh telemetry has
    # already reached the exit. Do not reverse to the nominal endpoint.
    d, reason = guard.enforce(action('move_body', {'dx': .5, 'dy': 0, 'dz': 0}, ''), o)
    assert d.skill == 'wait' and reason


def test_exit_arrival_residual_stays_beyond_verification_line(guard):
    guard.phase, guard.cross_started = 'cross', True
    o = obs(x=guard.exit_x-.3, y=2, z=1.05)
    for frame in range(10):
        o['detection_stamps']['front_left'] = frame
        guard.update(o)
        if guard.phase != 'cross':
            break
        d, _ = guard.enforce(guard.recommend(o), o)
        target = guard._motion_target(d, o)
        o['pose']['x'] = target[0]-.10
        guard.record_result(d, {'success': True})
    assert guard.phase == 'verify'
    assert o['pose']['x'] > guard.exit_x
    for frame in (20, 21):
        o['detection_stamps']['front_left'] = frame
        guard.update(o)
    assert guard.gate_passed


def image_pair_observation(frame, timestamp, evidence=True):
    o=obs(x=14,y=2,z=1.05,frame=frame)
    o['t']=timestamp
    if evidence:
        o['gate_evidence']={'front_left':{
            'source':'red_anchor_green_pixels_black_bands','stamp':timestamp,
            'red_bbox':[.28,.2,.32,.8],'green_bbox':[.68,.2,.72,.8],
            'dark_bands':3,'green_row_fraction':.7}}
    return o


def test_image_evidence_unlocks_despite_green_yolo_class_failure(guard):
    guard.phase='align'
    guard.update(image_pair_observation(1,100.))
    guard.update(image_pair_observation(2,103.))
    assert guard.phase=='cross'
    assert guard.context['gate_pair']['source']=='red_anchor_green_pixels_black_bands'


def test_brief_dropout_preserves_good_frame_but_cached_or_expired_frame_does_not_count(guard):
    guard.phase='align'
    first=image_pair_observation(1,100.)
    guard.update(first)
    guard.update(image_pair_observation(2,101.,evidence=False))
    assert guard.aligned_frames==1
    guard.update(first)
    assert guard.aligned_frames==1
    guard.update(image_pair_observation(3,104.))
    assert guard.phase=='cross'
    guard.phase='align';guard.aligned_frames=0;guard.last_alignment_time=None
    guard.update(image_pair_observation(4,110.))
    guard.update(image_pair_observation(5,117.,evidence=False))
    assert guard.aligned_frames==0


def test_stale_or_unstriped_image_evidence_cannot_unlock(guard):
    guard.phase='align'
    o=image_pair_observation(1,100.);o['t']=102.
    assert front_pair(o) is None
    o=image_pair_observation(2,103.);o['gate_evidence']['front_left']['dark_bands']=0
    assert front_pair(o) is None


def test_scan_reaches_both_sides_without_normal_heading_recovery_canceling_it(guard):
    guard.phase='align'
    d=guard.recommend(obs(x=14,y=2,z=1.05,yaw=0))
    assert d.params['dyaw']==-12
    d=guard.recommend(obs(x=14,y=2,z=1.05,yaw=-12))
    assert d.skill=='wait'
    guard.record_result(d,{'success':True})
    d=guard.recommend(obs(x=14,y=2,z=1.05,yaw=-12))
    assert d.params['dyaw']==24
    d=guard.recommend(obs(x=14,y=2,z=1.05,yaw=12))
    assert d.skill=='wait'


def test_translation_clears_accumulated_alignment_evidence(guard):
    guard.phase='align';guard.update(image_pair_observation(1,100.))
    guard.record_result(action('move_body',{'dy':.15},''),{'success':True})
    assert guard.aligned_frames==0


def test_recovered_latest_pair_blocks_old_scan_command(guard):
    guard.phase='align'
    current=image_pair_observation(1,100.)
    guard.update(current)
    chosen,reason=guard.enforce(action('turn_body',{'dyaw':-12},''),current)
    assert reason=='turn conflicts with current opening evidence'
    assert chosen.skill=='wait'


def test_short_dropout_waits_instead_of_destroying_first_good_frame(guard):
    guard.phase='align'
    guard.update(image_pair_observation(1,100.))
    missing=image_pair_observation(2,102.,evidence=False)
    guard.update(missing)
    assert guard.recommend(missing).skill=='wait'
    chosen,reason=guard.enforce(action('turn_body',{'dyaw':-12},''),missing)
    assert reason and chosen.skill=='wait'


def test_align_accepts_same_depth_tolerance_as_cross(guard):
    guard.phase='align'
    for frame in (1,2):
        o=image_pair_observation(frame,100.+frame)
        o['pose']['z']=.925
        guard.update(o)
    assert guard.phase=='cross'


def test_successful_exit_line_command_and_measured_clearance_allow_verification(guard):
    guard.phase='cross';guard.cross_started=True
    o=obs(x=guard.exit_x-.5,y=2,z=1.05)
    d=action('move_body',{'dx':.5,'dy':0,'dz':0},'')
    chosen,reason=guard.enforce(d,o)
    guard.record_result(chosen,{'success':True})
    assert guard.exit_commanded
    guard.update(obs(x=guard.exit_goal_x+.03,y=2,z=1.05,frame=2))
    assert guard.phase=='verify'


def test_depth_restore_can_use_multiple_vertical_steps_before_horizontal_motion(guard):
    guard.phase='acquire'
    o=obs(x=14.3,y=2,z=.2)
    ref=guard.recommend(o)
    assert ref.params['dx']==ref.params['dy']==0
    chosen,reason=guard.enforce(ref,o)
    assert chosen.skill=='move_body' and chosen.params['dz']==.5
    assert not reason
