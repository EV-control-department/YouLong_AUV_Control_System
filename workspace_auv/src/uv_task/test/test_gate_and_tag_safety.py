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
    assert reader._skip_bypass_sidestep is True
    ok = reader.execute()
    assert ok is True

    # Default skip_bypass_sidestep=True skips the standalone sideways SET call (only STAY on early finish)
    assert all(c[0] == 11 for c in node.calls)

    # FieldNavigator configured with tangent_graph, default yaw_mode='look_at', look_at_xy, keep_prior_with_visual=True
    p = captured['params']
    assert p['planner_mode'] == 'tangent_graph'
    assert p['yaw_mode'] == 'look_at'
    assert p['look_at_xy'] == [0.4, 0.0]
    assert p['keep_prior_with_visual'] is True
    assert abs(p['target_y'] - 0.0) < 1e-6
    priors = p['prior_obstacles']
    cids = {ob['class_id'] for ob in priors}
    assert cids == {96, 97, 98, 99, 6}
    # Gate barriers raised >= 1.15m; bias barrier placed on unchosen side (-y since bypass_y=-2.6 > -4.8)
    for cid in (96, 97, 98, 99):
        ob = next(o for o in priors if o['class_id'] == cid)
        assert ob['radius'] >= 1.15
    bias_ob = next(o for o in priors if o['class_id'] == 96)
    assert bias_ob['y'] < -4.8
    orange_p = next(ob for ob in priors if ob['class_id'] == 6)
    assert abs(orange_p['radius'] - 2.25) < 1e-6
    assert orange_p.get('keep_with_visual') is True
    assert captured.get('early_stopped') is True
    assert captured.get('destroyed') is True
    assert node.mission_updates[-1]['apriltag_id'] == 2
    assert node.mission_updates[-1]['flare_order'] == ['yellow', 'red', 'blue']

    # Legacy skip_bypass_sidestep=False preserves standalone sideways SET with bypass_tolerance
    captured.clear()
    votes['n'] = 0
    node_legacy = _FakeAprilTagNode(pose=(12.8, -4.8, 0.85, 0.0))
    node_legacy.get_latest_apriltag = fake_get_tag
    r_legacy = AprilTagOrderReader(node_legacy, {
        'pre_wait_s': 0.0,
        'in_place_wait_s': 0.0,
        'orange_flag_x': 4.9,
        'orange_flag_y': 1.59,
        'bypass_side_offset_m': 2.2,
        'skip_bypass_sidestep': False,
        'min_hits': 3,
    })
    assert r_legacy.execute() is True
    _, t0, ax0, _, tol0 = node_legacy.calls[0]
    assert ax0 == 'xyzrz'
    assert abs(t0[0] - 12.8) < 1e-6
    assert abs(t0[1] - (-2.6)) < 1e-6
    assert tol0 == (0.45, 0.45, 0.15, 15.0)
    assert {ob['class_id'] for ob in captured['params']['prior_obstacles']} == {97, 98, 99, 6}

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


def test_flare_bumper_advance_and_turn_for_retry_moves_past_flare_and_turns_back():
    from uv_task.flare_bumper import FlareBumper

    actions = []
    pose = [15.0, 0.0, 1.15, 0.0, 0.0, 0.0]

    class _FakeTracker:
        def _effective_bounds_xy(self):
            return (0.0, 30.0, -12.0, 12.0)

    def send(gt, tgt, ax, timeout=0.0, quiet=False, update_only=False, tolerance=None):
        actions.append((gt, list(tgt), str(ax), bool(update_only), tuple(tolerance) if tolerance is not None else None))
        if ax and 'x' in ax:
            pose[0] = float(tgt[0])
        if ax and 'y' in ax:
            pose[1] = float(tgt[1])
        if ax and 'rz' in ax:
            pose[5] = float(tgt[3])
        return True, 'ok'

    node = SimpleNamespace(
        _robot_pose=pose,
        _cmd_x=15.0, _cmd_y=0.0, _cmd_z=1.15, _cmd_yaw=0.0,
        stopped=False,
        get_logger=lambda: _DummyLogger(),
        create_subscription=lambda *_a, **_kw: None,
        destroy_subscription=lambda *_a, **_kw: None,
        _send_action_goal=send,
    )
    fb = FlareBumper(
        node,
        {'flare_color': 'red', 'flare_class_id': 5, 'advance_step': 1.2},
        clock=(lambda t=[0.0]: (t.__setitem__(0, t[0] + 0.1) or t[0])),
        sleep=lambda _dt: None,
    )
    fb._field_tracker = _FakeTracker()
    new_yaw = fb._advance_and_turn_for_retry(flare_xy=(16.0, 0.0), yaw_deg=0.0, depth_m=1.15, standoff_m=2.2)
    # extra_fwd is capped at min(2.5, standoff_m - past_proj) -> 15.0 + 2.5 = 17.5, loop breaks at rem <= 0.25 -> 17.4
    assert pose[0] >= 17.25
    assert abs(abs(new_yaw) - 180.0) < 2.0
    # Must STAY before turning ~180° with relaxed tolerance
    assert actions[-1][2] == 'xyzrz'
    assert actions[-1][4] == (0.45, 0.45, 0.15, 12.0)
    assert any(a[0] == 11 for a in actions)  # BasicMotion.Goal.STAY == 11


def test_flare_bumper_signed_fwd_and_near_flare_gate_blocks_false_stall():
    import math
    # Verify source-level contract for the signed forward progress & near-flare gate
    # by running a quick execute scenario where robot drifts backward 0.92m then stops 3m away.
    from uv_task.flare_bumper import FlareBumper

    t_clock = [0.0]
    pose = [17.0, 0.0, 1.15, 0.0, 0.0, 0.0]
    step_i = [0]

    def clock():
        t_clock[0] += 0.2
        return t_clock[0]

    def send(gt, tgt, ax, timeout=0.0, quiet=False, update_only=False, tolerance=None):
        step_i[0] += 1
        # Simulate backward coasting for first 6 ticks (17.0 -> 16.08m), then stalled 2.92m from flare (19.0, 0.0)
        if step_i[0] <= 6:
            pose[0] -= 0.15
        return True, 'ok'

    node = SimpleNamespace(
        _robot_pose=pose,
        _cmd_x=17.0, _cmd_y=0.0, _cmd_z=1.15, _cmd_yaw=0.0,
        stopped=False,
        get_logger=lambda: _DummyLogger(),
        create_subscription=lambda *_a, **_kw: None,
        destroy_subscription=lambda *_a, **_kw: None,
        _send_action_goal=send,
    )
    fb = FlareBumper(
        node,
        {
            'flare_color': 'red',
            'flare_class_id': 5,
            'target_x': 19.0,
            'target_y': 0.0,
            'max_bump_attempts': 1,
            'bump_timeout': 4.0,
            'spiral_fallback_enabled': False,
            'align_trigger_dist': 3.0,
            'unseen_confirm_enabled': False,
            'jerk_confirm_enabled': False,
            'stall_confirm_enabled': True,
            'contact_stall_s': 0.8,
            'retreat_distance': 0.0,
            'look_hold_s': 0.1,
            'yaw_scan_enabled': False,
        },
        clock=clock,
        sleep=lambda _dt: None,
    )
    logs = []
    fb._logger.info = lambda m: logs.append(str(m))
    fb._logger.warn = lambda m: logs.append(str(m))
    fb.execute()
    assert not any('physical contact confirmed' in m for m in logs)


def test_surfacing_zone_skips_idle_depth_set_with_field_nav(monkeypatch):
    from uv_task import surfacing_zone as sz_mod
    from uv_task.surfacing_zone import SurfacingZone

    calls = []

    class _FakeNav:
        def __init__(self, *_a, **_kw):
            pass

        def execute(self):
            return True

        def destroy(self):
            pass

    monkeypatch.setattr(sz_mod, 'FieldNavigator', _FakeNav)

    node = SimpleNamespace(
        _robot_pose=(20.0, -8.0, 0.95, 0.0, 0.0, 0.0),
        _cmd_x=20.0, _cmd_y=-8.0, _cmd_z=0.95, _cmd_yaw=0.0,
        stopped=False,
        get_logger=lambda: _DummyLogger(),
        _send_action_goal=lambda gt, tgt, ax, **_kw: (calls.append((gt, list(tgt), str(ax))) or True, 'ok'),
    )
    sz = SurfacingZone(
        node,
        {'target_x': 6.0, 'target_y': -20.0, 'transit_depth': 0.85, 'surface_depth': 0.1, 'use_field_nav': True},
        clock=(lambda t=[0.0]: (t.__setitem__(0, t[0] + 1.0) or t[0])),
        sleep=lambda _dt: None,
    )
    assert sz.execute() is True
    # No pre-transit 'z' SET toward 0.85m; first 'z' SET is the surfacing command toward 0.1m
    z_calls = [c for c in calls if c[2] == 'z']
    assert z_calls and abs(z_calls[0][1][2] - 0.1) < 1e-6


def test_surfacing_zone_escapes_overhead_snag_and_retries(monkeypatch):
    """211059 regression: if surface SET times out under overhead bar, back off/sidestep and retry."""
    from uv_task import surfacing_zone as sz_mod
    from uv_task.surfacing_zone import SurfacingZone

    class _FakeNav:
        def __init__(self, *_a, **_kw):
            pass
        def execute(self):
            return True
        def destroy(self):
            pass

    monkeypatch.setattr(sz_mod, 'FieldNavigator', _FakeNav)

    calls = []
    state = {'z_attempt': 0, 'pose': (6.98, -21.42, 0.85, 0.0, 0.0, 0.0)}

    def spy_send(gt, tgt, ax, **_kw):
        calls.append((gt, list(tgt), str(ax)))
        if str(ax) == 'z':
            state['z_attempt'] += 1
            if state['z_attempt'] == 1:
                state['pose'] = (6.98, -21.42, 0.85, 0.0, 0.0, 0.0)
                return False, 'motion timeout'
            state['pose'] = (tgt[0], tgt[1], tgt[2], 0.0, 0.0, 0.0)
            return True, 'ok'
        if str(ax) == 'xy':
            state['pose'] = (tgt[0], tgt[1], state['pose'][2], 0.0, 0.0, 0.0)
        return True, 'ok'

    class _Node:
        def __init__(self):
            self._cmd_x, self._cmd_y, self._cmd_z, self._cmd_yaw = 6.98, -21.42, 0.85, 0.0
            self.stopped = False
        @property
        def _robot_pose(self):
            return state['pose']
        def get_logger(self):
            return _DummyLogger()
        def _send_action_goal(self, gt, tgt, ax, **kw):
            return spy_send(gt, tgt, ax, **kw)

    sz = SurfacingZone(
        _Node(),
        {'target_x': 6.5, 'target_y': -21.3, 'transit_depth': 0.85, 'surface_depth': 0.1, 'use_field_nav': True, 'surface_hold_s': 0.0},
        clock=(lambda t=[0.0]: (t.__setitem__(0, t[0] + 0.5) or t[0])),
        sleep=lambda _dt: None,
    )
    assert sz.execute() is True
    assert any(ax == 'xy' for _, _, ax in calls), calls
    assert len([ax for _, _, ax in calls if ax == 'z']) == 2

    # Persistent blockage must return False instead of claiming mission complete
    calls.clear()
    state['pose'] = (6.98, -21.42, 0.85, 0.0, 0.0, 0.0)
    def always_blocked(gt, tgt, ax, **_kw):
        calls.append((gt, list(tgt), str(ax)))
        if str(ax) == 'z':
            return False, 'motion timeout'
        return True, 'ok'
    sz2 = SurfacingZone(
        _Node(),
        {'target_x': 6.5, 'target_y': -21.3, 'transit_depth': 0.85, 'surface_depth': 0.1, 'use_field_nav': True, 'surface_hold_s': 0.0},
        clock=(lambda t=[0.0]: (t.__setitem__(0, t[0] + 0.5) or t[0])),
        sleep=lambda _dt: None,
    )
    sz2._node._send_action_goal = always_blocked
    assert sz2.execute() is False
    assert len([ax for _, _, ax in calls if ax == 'xy']) == 2


def test_ball_reacquirer_passes_relaxed_tolerance_on_hover_depth_set(monkeypatch):
    from uv_task import ball_reacquirer as br_mod
    from uv_task.ball_reacquirer import BallReacquirer

    calls = []

    class _FakeNav:
        def __init__(self, *_a, **_kw):
            pass

        def execute(self):
            return True

        def destroy(self):
            pass

    monkeypatch.setattr(br_mod, 'FieldNavigator', _FakeNav)

    def send(gt, tgt, ax, timeout=0.0, quiet=False, tolerance=None):
        calls.append((gt, list(tgt), str(ax), tuple(tolerance) if tolerance is not None else None))
        return True, 'ok'

    node = SimpleNamespace(
        _robot_pose=(21.0, -8.0, 0.85, 0.0, 0.0, 0.0),
        _cmd_x=21.0, _cmd_y=-8.0, _cmd_z=0.85, _cmd_yaw=0.0,
        _last_align_target_xy=(21.0, -8.0),
        mission_state={'dropped_ball_odom': [21.0, -8.0], 'dropped_drum_odom': [21.0, -8.0], 'dropped_drum_color': 'blue'},
        stopped=False,
        get_logger=lambda: _DummyLogger(),
        _send_action_goal=send,
        _align_to_class=lambda *_a, **_kw: True,
        set_servo=lambda *_a, **_kw: None,
        update_mission_state=lambda **_kw: None,
    )
    br = BallReacquirer(
        node,
        {'transit_depth': 0.85, 'align_depth': 0.55, 'hover_depth': 0.95, 'use_field_nav': True, 'actuate_servo': False, 'pre_align_settle_s': 0.0, 'hold_after_align_s': 0.0},
    )
    assert br.execute() is True
    z_calls = [c for c in calls if c[2] == 'z']
    assert len(z_calls) >= 2
    assert z_calls[0][3] == (0.45, 0.45, 0.12, 15.0)
    assert z_calls[-1][3] == (0.30, 0.30, 0.10, 15.0)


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


def test_drop_beacon_clamps_spiral_and_red_fallback_and_uses_measured_pose():
    """001657 regression: spiral/red fallback clamp inside pool; dropped_drum_odom ignores stale _cmd_xy."""
    from uv_msgs.action import BasicMotion
    from uv_task.task_runner import TaskRunnerNode

    sent = []
    states = []

    def fake_send(gt, tgt, ax, timeout=0.0, quiet=False, update_only=False, tolerance=None):
        sent.append((gt, list(tgt), str(ax), bool(update_only)))
        if gt == BasicMotion.Goal.WMOVE:  # fallback to red drum -> simulate timeout
            return False, 'motion timeout'
        return True, 'ok'

    # Bind TaskRunnerNode methods onto a lightweight stub (no rclpy node/wait_for_server overhead)
    stub = SimpleNamespace(
        stopped=False,
        _robot_pose=[23.96, -7.86, 0.50, 0.0, 0.0, 0.0],
        _cmd_x=24.60,
        _cmd_y=-12.69,
        _cmd_z=0.50,
        _cmd_yaw=0.0,
        _last_align_target_xy=(99.0, -99.0),  # stale from an earlier task
        ANGLE_DROP_BEACON=1.57,
        ANGLE_INIT=0.0,
        get_logger=lambda: _DummyLogger(),
        _send_action_goal=fake_send,
        _align_to_class=lambda *_a, **_kw: False,
        _best_tracked_object_odom=lambda cid, **_kw: (23.59, -14.0, 1.5, 0.5) if cid == 4 else None,
        _best_down_detection=lambda *_a, **_kw: None,
        _clamp_xy_inside_pool=lambda x, y, margin=0.85: (
            max(0.0 + margin, min(25.0 - margin, float(x))),
            max(-12.5 + margin, min(12.5 - margin, float(y))),
        ),
        set_servo=lambda *_a, **_kw: None,
        update_mission_state=lambda **kw: states.append(kw),
    )
    stub._downward_fallback_search = lambda *a, **kw: TaskRunnerNode._downward_fallback_search(stub, *a, **kw)
    stub._drum_line_y_scan = lambda *a, **kw: False

    # 1) Spiral waypoints near wall (y=-12.01, r=2.5) must all be clamped <= -12.5 + 0.85 = -11.65
    stub._robot_pose = [23.58, -12.01, 0.50, 0.0, 0.0, 0.0]
    stub._downward_fallback_search(0, 'drop target', radius=2.5, step=0.75, search_depth=0.5, timeout_s=0.05)
    spiral_ys = [t[1] for (gt, t, ax, upd) in sent if upd and ax == 'xyzrz']
    assert spiral_ys and all(y >= -11.65 - 1e-6 for y in spiral_ys), spiral_ys

    # 2) drop_beacon resets stale _last_align_target_xy, clamps red fallback inside pool, saves measured pose
    sent.clear()
    stub._robot_pose = [23.96, -7.86, 0.50, 0.0, 0.0, 0.0]
    stub._cmd_x, stub._cmd_y = 24.60, -12.69
    ok = TaskRunnerNode._task_drop_beacon(
        stub,
        {
            'align_class_id': 0,
            'align_depth': 0.50,
            'drop_depth': 0.50,
            'down_search_enabled': False,
            'drum_line_scan_enabled': False,
            'fallback_align_class_id': 4,
            'drop_post_open_wait_s': 0.0,
            'servo_reset_delay': 0.0,
        },
    )
    assert ok is True
    wmoves = [t for (gt, t, ax, upd) in sent if gt == BasicMotion.Goal.WMOVE]
    assert wmoves and wmoves[0][1] >= -11.85 - 1e-6, wmoves  # clamped with margin=0.65
    assert states[-1]['dropped_drum_odom'] == [23.96, -7.86]
    assert states[-1]['dropped_ball_odom'] == [23.96, -7.86]


def test_apriltag_reader_widens_scan_to_45deg_when_votes_empty(monkeypatch):
    """001657 regression: with votes={} and time left, scan adds -45/+45 deg after 0/+-22."""
    node = _FakeAprilTagNode(pose=(1.86, 0.20, 0.85, -180.0))
    scanned_yaws = []

    def fake_get_tag():
        yaw = node._robot_pose[3]
        # Tag sits ~34 deg off-axis (drifted 1.24m like 001657), only visible near -180 - 45 = +135 deg
        if abs((yaw - 135.0 + 180.0) % 360.0 - 180.0) <= 12.0:
            return (len(scanned_yaws) + 1, [2])
        return (len(scanned_yaws) + 1, [])

    node.get_latest_apriltag = fake_get_tag
    orig_send = node._send_action_goal

    def spy_send(gt, tgt, ax, timeout=0.0, quiet=False, update_only=False, tolerance=None):
        res = orig_send(gt, tgt, ax, timeout=timeout, quiet=quiet, update_only=update_only, tolerance=tolerance)
        if not update_only and ax == 'xyzrz':
            scanned_yaws.append(round(float(tgt[3]), 1))
        return res

    node._send_action_goal = spy_send
    monkeypatch.setattr(aor_mod.time, 'sleep', lambda _dt: None)

    reader = AprilTagOrderReader(node, {
        'pre_wait_s': 0.0,
        'in_place_wait_s': 0.0,
        'scan_angle_deg': 22.0,
        'min_hits': 1,
        'return_mode': 'direct',
        'timeout_s': 30.0,
    })
    assert reader.execute() is True
    assert node.mission_updates[-1]['apriltag_id'] == 2
    assert any(abs((y - 135.0 + 180.0) % 360.0 - 180.0) < 1.0 for y in scanned_yaws), scanned_yaws


def test_task_runner_subscription_mux_reuses_and_skips_midflight_destroy(monkeypatch):
    """021128 regression: sub-task create/destroy_subscription must fan out on one DDS subscription."""
    import threading
    from rclpy.node import Node
    from rclpy.qos import ReliabilityPolicy, QoSProfile
    from uv_task.task_runner import TaskRunnerNode

    created = []
    destroyed = []

    def fake_create(self_n, msg_type, topic, cb, qos, **_kw):
        created.append((msg_type, topic, cb))
        return ('raw_sub', len(created))

    def fake_destroy(self_n, sub):
        destroyed.append(sub)
        return True

    monkeypatch.setattr(Node, 'create_subscription', fake_create)
    monkeypatch.setattr(Node, 'destroy_subscription', fake_destroy)

    stub = object.__new__(TaskRunnerNode)
    stub._sub_mux_lock = threading.Lock()
    stub._sub_mux_seq = 0
    stub._sub_mux = {}
    stub._sub_mux_active = True

    seen_a, seen_b = [], []
    h_a = stub.create_subscription(object, '/perception/objects', seen_a.append, 10)
    h_b = stub.create_subscription(object, '/perception/objects', seen_b.append, 10)
    assert len(created) == 1
    assert destroyed == []

    # Dispatch reaches both listeners
    created[0][2]('msg1')
    assert seen_a == ['msg1'] and seen_b == ['msg1']

    # Destroying h_a does NOT call Node.destroy_subscription, only removes h_a's listener
    assert stub.destroy_subscription(h_a) is True
    assert destroyed == []
    created[0][2]('msg2')
    assert seen_a == ['msg1'] and seen_b == ['msg1', 'msg2']

    # Different reliability policy gets its own underlying subscription
    be_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    h_c = stub.create_subscription(object, '/perception/objects', lambda _m: None, be_qos)
    assert len(created) == 2
    assert stub.destroy_subscription(h_b) is True
    assert stub.destroy_subscription(h_c) is True
    assert destroyed == []



