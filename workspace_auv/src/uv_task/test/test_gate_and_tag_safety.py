from __future__ import annotations

import math
from types import SimpleNamespace
import numpy as np

from uv_task import apriltag_order_reader as aor_mod
from uv_task.apriltag_order_reader import AprilTagOrderReader
from uv_task.gate_passer import GatePasser


class _DummyLogger:
    def info(self, *_a, **_kw):
        pass

    def warn(self, *_a, **_kw):
        pass

    def error(self, *_a, **_kw):
        pass


class _FakeAprilTagNode:
    def __init__(self, pose=(12.8, -4.8, 0.85, 0.0)):
        self._robot_pose = list(pose)
        self._cmd_x, self._cmd_y, self._cmd_z, self._cmd_yaw = pose
        self.stopped = False
        self.calls = []
        self.mission_updates = []

    def get_logger(self):
        return _DummyLogger()

    def create_subscription(self, *_a, **_kw):
        return None

    def destroy_subscription(self, *_a, **_kw):
        return None

    def get_latest_apriltag(self):
        # Simulate tag confirmed as soon as approach phase starts
        return (1 if len(self.calls) < 2 else 2), ([] if len(self.calls) < 2 else [2])

    def update_mission_state(self, **kw):
        self.mission_updates.append(kw)

    def _send_action_goal(self, goal_type, target, axes, timeout=0.0, quiet=False, update_only=False, tolerance=None):
        self.calls.append((goal_type, list(target), str(axes), bool(update_only), tuple(tolerance) if tolerance is not None else None))
        if axes and 'x' in axes:
            self._robot_pose[0] = float(target[0])
        if axes and 'y' in axes:
            self._robot_pose[1] = float(target[1])
        if axes and 'z' in axes.replace('rz', ''):
            self._robot_pose[2] = float(target[2])
        if axes and 'rz' in axes:
            self._robot_pose[3] = float(target[3])
        return True, 'ok'


def test_apriltag_smart_bypass_side_and_obs_x_clearance():
    node = _FakeAprilTagNode(pose=(12.8, -4.8, 0.85, 0.0))
    # Case 1: orange far away (+1.59), gate_exit_y=-4.8 -> pick -2.6 (closer to tag_y=0.0)
    r1 = AprilTagOrderReader(node, {
        'orange_flag_x': 4.9,
        'orange_flag_y': 1.59,
        'bypass_side_offset_m': 2.2,
        'stop_x': 1.2,
    })
    assert abs(r1._choose_bypass_y(-4.8) - (-2.6)) < 1e-6
    obs_x_seed10 = r1._compute_obs_x(12.8)
    assert math.hypot(obs_x_seed10 - 4.9, 0.0 - 1.59) >= r1._orange_prior_radius + 0.80 - 1e-6

    # Case 2: orange at -3.0 (too close to -2.6) -> pick -7.0 (away from orange)
    r2 = AprilTagOrderReader(node, {
        'orange_flag_x': 5.2,
        'orange_flag_y': -3.0,
        'bypass_side_offset_m': 2.2,
    })
    assert abs(r2._choose_bypass_y(-4.8) - (-7.0)) < 1e-6

    # Case 3: collinear orange (5.2, 0.0) -> obs_x pulled back strictly outside safety circle
    r3 = AprilTagOrderReader(node, {
        'orange_flag_x': 5.2,
        'orange_flag_y': 0.0,
        'stop_x': 1.2,
        'cruise_stop_x': 3.8,
    })
    obs_x_col = r3._compute_obs_x(12.8)
    assert math.hypot(obs_x_col - 5.2, 0.0) >= r3._orange_prior_radius + 0.80 - 1e-6


def test_apriltag_bypass_side_uses_tangent_field_navigator_and_early_stops(monkeypatch):
    node = _FakeAprilTagNode(pose=(12.8, -4.8, 0.85, 0.0))
    # Tag confirmed as soon as early_stop_fn polls during FieldNavigator cruise
    votes = {'n': 0}

    def fake_get_tag():
        votes['n'] += 1
        return (votes['n'], [2] if votes['n'] >= 2 else [])

    node.get_latest_apriltag = fake_get_tag

    captured = {}

    class _FakeFieldNav:
        def __init__(self, n, params, *, clock=None, sleep=None, early_stop_fn=None):
            captured['params'] = dict(params)
            captured['early_stop_fn'] = early_stop_fn
            self._n = n

        def execute(self):
            # Trigger early_stop_fn until tag votes reach min_hits=3
            for _ in range(5):
                if captured['early_stop_fn']():
                    captured['early_stopped'] = True
                    return True
            return True

        def destroy(self):
            captured['destroyed'] = True

    monkeypatch.setattr(aor_mod, 'FieldNavigator', _FakeFieldNav)

    reader = AprilTagOrderReader(node, {
        'pre_wait_s': 0.0,
        'in_place_wait_s': 0.0,
        'orange_flag_x': 4.9,
        'orange_flag_y': 1.59,
        'bypass_side_offset_m': 2.2,
        'min_hits': 3,
    })
    assert reader._return_mode == 'bypass_side'
    ok = reader.execute()
    assert ok is True

    # First call: sidestep toward -2.6 using 'xyzrz' with relaxed bypass_tolerance
    _, t0, ax0, _, tol0 = node.calls[0]
    assert ax0 == 'xyzrz'
    assert abs(t0[0] - 12.8) < 1e-6
    assert abs(t0[1] - (-2.6)) < 1e-6
    assert tol0 == (0.45, 0.45, 0.15, 15.0)

    # FieldNavigator configured with tangent_graph, default yaw_mode='look_at', look_at_xy, keep_prior_with_visual=True
    p = captured['params']
    assert p['planner_mode'] == 'tangent_graph'
    assert p['yaw_mode'] == 'look_at'
    assert p['look_at_xy'] == [0.4, 0.0]
    assert p['keep_prior_with_visual'] is True
    assert abs(p['target_y'] - 0.0) < 1e-6
    priors = p['prior_obstacles']
    cids = {ob['class_id'] for ob in priors}
    assert cids == {97, 98, 99, 6}
    orange_p = next(ob for ob in priors if ob['class_id'] == 6)
    assert abs(orange_p['radius'] - 2.25) < 1e-6
    assert orange_p.get('keep_with_visual') is True
    assert captured.get('early_stopped') is True
    assert captured.get('destroyed') is True
    assert node.mission_updates[-1]['apriltag_id'] == 2
    assert node.mission_updates[-1]['flare_order'] == ['yellow', 'red', 'blue']

    # prefer_fast_return=True switches FieldNavigator yaw_mode to 'tangent'
    captured.clear()
    votes['n'] = 0
    node2 = _FakeAprilTagNode(pose=(12.8, -4.8, 0.85, 0.0))
    node2.get_latest_apriltag = fake_get_tag
    r_fast = AprilTagOrderReader(node2, {
        'pre_wait_s': 0.0,
        'in_place_wait_s': 0.0,
        'prefer_fast_return': True,
        'min_hits': 3,
    })
    assert r_fast.execute() is True
    assert captured['params']['yaw_mode'] == 'tangent'


def test_flare_bumper_binocular_norm_x_cancels_parallax():
    import threading
    from uv_task.flare_bumper import FlareBumper

    node = SimpleNamespace(
        _robot_pose=(10.0, 0.0, 1.15, 0.0, 0.0, 0.0),
        _cmd_x=10.0, _cmd_y=0.0, _cmd_z=1.15, _cmd_yaw=0.0,
        stopped=False,
        get_logger=lambda: _DummyLogger(),
        create_subscription=lambda *_a, **_kw: None,
        destroy_subscription=lambda *_a, **_kw: None,
    )
    fb = FlareBumper(
        node,
        {'flare_color': 'yellow', 'flare_class_id': 7, 'front_image_width': 1280},
        clock=lambda: 100.0,
    )
    msg_l = SimpleNamespace(detections=[SimpleNamespace(class_id=7, confidence=0.8, pixel_x=960.0)])
    msg_r = SimpleNamespace(detections=[SimpleNamespace(class_id=7, confidence=0.8, pixel_x=320.0)])
    with fb._lock:
        fb._front_detections['front_left'] = (100.0, msg_l)
        fb._front_detections['front_right'] = (100.0, msg_r)
    nx = fb._best_visible_norm_x()
    assert nx is not None
    assert nx < 1e-6


class _FakeGateNode:
    def __init__(self, start_x=9.5, start_y=-4.0):
        self._robot_pose = [start_x, start_y, 0.85, 0.0]
        self._cmd_x = start_x
        self._cmd_y = start_y
        self._cmd_z = 0.85
        self._cmd_yaw = 0.0
        self.stopped = False
        self.set_calls = []
        self._t = 0.0

    def get_logger(self):
        return _DummyLogger()

    def create_subscription(self, *_a, **_kw):
        return None

    def destroy_subscription(self, *_a, **_kw):
        return None

    def _send_action_goal(self, goal_type, target, axes, timeout=0.0, quiet=False, update_only=False):
        self.set_calls.append((list(target), str(axes), bool(update_only)))
        if len(self.set_calls) == 1:
            # First tick held x; simulate Y centering to gate center (-4.8)
            self._robot_pose[1] = -4.8
        else:
            # Once released, advance X past pass_goal_x
            self._robot_pose[0] = float(target[0])
        return True, 'ok'


def test_gate_passer_holds_x_before_gate_when_lateral_error_is_large():
    node = _FakeGateNode(start_x=9.5, start_y=-4.0)
    t_clock = [0.0]

    def fake_clock():
        t_clock[0] += 0.1
        return t_clock[0]

    gp = GatePasser(
        node,
        params={
            'pass_align_while_moving': True,
            'pass_distance': 4.0,
            'pass_stream_step_m': 2.0,
            'pass_pre_align_enter_err_m': 0.35,
            'pass_pre_align_exit_err_m': 0.22,
            'pass_pre_align_max_hold_s': 10.0,
        },
        clock=fake_clock,
        sleep=lambda _dt: None,
    )
    # Seed Kalman estimate at gate=(12.0, -4.8) -> lat_err = | -4.0 - (-4.8) | = 0.80m > 0.35m
    gp._target_filter.update((12.0, -4.8, 0.85), 2.5)
    gp._triangulate_gate_center = lambda: None
    gp._update_gate_pose_cache = lambda: None

    ok = gp._pass_through_gate(fixed_x=9.5, fixed_z=0.85, fixed_yaw=0.0, advance_offset=0.0)
    assert ok is True
    assert len(node.set_calls) >= 2

    # First SET command must hold tx == 9.5 while commanding filtered_y == -4.8
    t0, ax0, _ = node.set_calls[0]
    assert ax0 == 'xyzrz'
    assert abs(t0[0] - 9.5) < 1e-6
    assert abs(t0[1] - (-4.8)) < 1e-6

    # After Y converges to -4.8 (lat_err == 0 <= 0.22), second SET advances forward
    t1, _, _ = node.set_calls[1]
    assert t1[0] > 9.5
