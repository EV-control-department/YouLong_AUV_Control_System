from __future__ import annotations

from types import SimpleNamespace
import numpy as np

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

    def get_latest_apriltag(self):
        # Simulate tag confirmed as soon as approach phase starts
        return (1 if len(self.calls) < 2 else 2), ([] if len(self.calls) < 2 else [2])

    def update_mission_state(self, **kw):
        self.mission_updates.append(kw)

    def _send_action_goal(self, goal_type, target, axes, timeout=0.0, quiet=False, update_only=False):
        self.calls.append((goal_type, list(target), str(axes), bool(update_only)))
        if axes and 'x' in axes:
            self._robot_pose[0] = float(target[0])
        if axes and 'y' in axes:
            self._robot_pose[1] = float(target[1])
        if axes and 'z' in axes.replace('rz', ''):
            self._robot_pose[2] = float(target[2])
        if axes and 'rz' in axes:
            self._robot_pose[3] = float(target[3])
        return True, 'ok'


def test_apriltag_defaults_to_bypass_side_and_pins_xy_on_turn():
    node = _FakeAprilTagNode(pose=(12.8, -4.8, 0.85, 0.0))
    reader = AprilTagOrderReader(node, {
        'pre_wait_s': 0.0,
        'in_place_wait_s': 0.0,
        'orange_flag_x': 5.2,
        'orange_flag_y': -4.0,  # >= gate_exit_y (-4.8) -> sidestep -2.2m to -7.0m
        'bypass_side_offset_m': 2.2,
    })
    assert reader._return_mode == 'bypass_side'
    ok = reader.execute()
    assert ok is True

    # First call: sidestep 2.2m away from gate & orange using 'xyzrz' (never 'yzrz')
    _, t0, ax0, _ = node.calls[0]
    assert ax0 == 'xyzrz'
    assert abs(t0[0] - 12.8) < 1e-6
    assert abs(t0[1] - (-7.0)) < 1e-6

    # Second call: _turn_to_tag(180.0) must use 'xyzrz' so stale lookahead X is overwritten
    _, t1, ax1, _ = node.calls[1]
    assert ax1 == 'xyzrz'
    assert abs(t1[3] - 180.0) < 1e-6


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
