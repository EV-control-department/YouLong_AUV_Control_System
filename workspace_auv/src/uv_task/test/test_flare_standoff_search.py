"""Unit tests for FlareBumper 3.0m standoff + prior -> predicted -> yaw_scan sequence."""

from __future__ import annotations

import math

import pytest

from uv_msgs.action import BasicMotion
from uv_msgs.msg import Detection, DetectionArray
from uv_task.flare_bumper import FlareBumper


class _Clock:
    def __init__(self) -> None:
        self.t = 100.0

    def now(self) -> float:
        return self.t

    def sleep(self, dt: float) -> None:
        self.t += dt


class _Logger:
    def __init__(self) -> None:
        self.lines: list[str] = []

    def info(self, msg: str) -> None:
        self.lines.append(msg)

    def warn(self, msg: str) -> None:
        self.lines.append(msg)

    def error(self, msg: str) -> None:
        self.lines.append(msg)


class _FakeRunner:
    def __init__(self, *, x=10.0, y=0.0, z=0.85, yaw=0.0, tracked=None):
        self.stopped = False
        self._cmd_x, self._cmd_y, self._cmd_z, self._cmd_yaw = x, y, z, yaw
        self._robot_pose = [x, y, z, 0.0, 0.0, yaw]
        self._tracked = tracked
        self.goals = []
        self._logger = _Logger()

    def get_logger(self):
        return self._logger

    def create_subscription(self, *args, **kwargs):
        return object()

    def destroy_subscription(self, sub):
        pass

    def _best_tracked_object_odom(self, cid, *, min_quality=0.15, max_age_s=120.0):
        if self._tracked is None:
            return None
        return self._tracked.get(int(cid))

    def _send_action_goal(self, cmd_type, target, axes='', timeout=10.0, quiet=False, update_only=False):
        self.goals.append({
            'cmd_type': cmd_type,
            'target': list(target),
            'axes': axes,
            'update_only': update_only,
        })
        if cmd_type == BasicMotion.Goal.SET:
            if 'x' in axes:
                self._robot_pose[0] = target[0]
            if 'y' in axes:
                self._robot_pose[1] = target[1]
            if 'z' in axes:
                self._robot_pose[2] = target[2]
            if 'rz' in axes:
                self._robot_pose[5] = target[3]
        return True, 'ok'


def _det_arr(cid: int, px: float = 640.0, py: float = 480.0) -> DetectionArray:
    d = Detection()
    d.class_id = cid
    d.confidence = 0.9
    d.pixel_x = float(px)
    d.pixel_y = float(py)
    arr = DetectionArray()
    arr.detections = [d]
    return arr


def test_standoff_stops_at_3m_stays_before_dive_and_looks_prior_then_predicted():
    """Robot stops at 3.0m, sends STAY before diving, then looks at prior first and predicted second."""
    # Prior is at (16.0, 0.0); true/predicted flare is at (16.0, +2.0) (~33.7 deg from standoff (13.0, 0.0)).
    clk = _Clock()
    node = _FakeRunner(
        x=10.0,
        y=0.0,
        z=0.85,
        yaw=0.0,
        tracked={7: (16.0, 2.0, 1.5, 0.8)},
    )
    bumper = FlareBumper(
        node,
        {
            'flare_color': 'yellow',
            'flare_class_id': 7,
            'target_x': 16.0,
            'target_y': 0.0,
            'transit_depth': 0.85,
            'bump_depth': 1.15,
            'align_trigger_dist': 3.0,
            'look_hold_s': 0.3,
            'look_min_hits': 2,
            'align_observations': 5,
            'align_interval': 0.05,
            'align_pre_settle_s': 0.0,
            'use_field_nav': False,
            'spiral_fallback_enabled': False,
            'retreat_distance': 0.0,
            'max_bump_attempts': 1,
        },
        clock=clk.now,
        sleep=clk.sleep,
    )

    orig_sleep = clk.sleep

    def step_sleep(dt: float):
        orig_sleep(dt)
        yaw = node._robot_pose[5]
        # Flare only becomes visible when camera looks near predicted bearing (~33.7 deg)
        if abs(yaw - 33.7) <= 10.0 and node._robot_pose[0] <= 15.8:
            bumper._det_cb('front_left', _det_arr(7, 640.0, 480.0))
            bumper._det_cb('front_right', _det_arr(7, 640.0, 480.0))
        else:
            empty = DetectionArray()
            bumper._det_cb('front_left', empty)
            bumper._det_cb('front_right', empty)

    bumper._sleep = step_sleep
    try:
        assert bumper.execute() is True
    finally:
        bumper.destroy()

    # 1. Verify STAY was issued immediately before diving to bump_depth (1.15m)
    dive_idx = next(
        i for i, g in enumerate(node.goals)
        if g['cmd_type'] == BasicMotion.Goal.SET and g['axes'] == 'z' and abs(g['target'][2] - 1.15) < 1e-3
    )
    assert node.goals[dive_idx - 1]['cmd_type'] == BasicMotion.Goal.STAY
    # Dive happened at standoff ~3.0m from prior (16.0, 0.0), i.e., x around 13.0m
    assert node.goals[dive_idx]['target'][0] == pytest.approx(13.0, abs=0.4)

    # 2. Verify look order in logs: prior first, then predicted, and spotted on predicted (no yaw scan needed!)
    look_logs = [ln for ln in node._logger.lines if 'looking at ' in ln or 'spotted flare while looking at' in ln]
    assert len(look_logs) >= 3
    assert 'looking at prior' in look_logs[0]
    assert 'looking at predicted' in look_logs[1]
    assert 'spotted flare while looking at predicted' in look_logs[2]
    assert not any('yaw scan' in ln for ln in look_logs)


def test_lift_clear_on_hit_backs_off_and_lifts():
    """lift_clear_on_hit=True must back off ~0.85m along -yaw while lifting to safe_z."""
    clk = _Clock()
    node = _FakeRunner(x=13.0, y=0.0, z=0.85, yaw=0.0)
    bumper = FlareBumper(
        node,
        {
            'flare_color': 'red',
            'flare_class_id': 5,
            'target_x': 15.0,
            'target_y': 0.0,
            'transit_depth': 0.85,
            'bump_depth': 1.15,
            'align_trigger_dist': 3.0,
            'look_hold_s': 0.1,
            'look_min_hits': 1,
            'align_observations': 2,
            'align_interval': 0.05,
            'align_pre_settle_s': 0.0,
            'unseen_confirm_enabled': False,
            'stall_confirm_enabled': True,
            'stall_min_advance_m': 0.2,
            'contact_detect_dist': 1.5,
            'contact_stall_s': 0.3,
            'bump_overshoot': 0.5,
            'lift_clear_on_hit': True,
            'lift_clear_backoff_m': 0.85,
            'use_field_nav': False,
            'spiral_fallback_enabled': False,
            'retreat_distance': 1.2,
            'max_bump_attempts': 1,
        },
        clock=clk.now,
        sleep=clk.sleep,
    )
    orig_send = node._send_action_goal

    def stall_send(cmd_type, target, axes='', **kw):
        # Advance forward to 14.3m then freeze against flare pole to trigger stall contact
        if kw.get('update_only') and cmd_type == BasicMotion.Goal.SET:
            node.goals.append({'cmd_type': cmd_type, 'target': list(target), 'axes': axes, 'update_only': True})
            if node._robot_pose[0] < 14.3:
                node._robot_pose[0] = min(14.3, target[0])
            return True, 'ok'
        return orig_send(cmd_type, target, axes, **kw)

    node._send_action_goal = stall_send
    bumper._det_cb('front_left', _det_arr(5, 640.0, 480.0))
    bumper._det_cb('front_right', _det_arr(5, 640.0, 480.0))
    try:
        assert bumper.execute() is True
    finally:
        bumper.destroy()

    # Verify final non-update SET is 'xyz' lifting to 0.85m while backing off along -X (~0.85m)
    lift_goals = [
        g for g in node.goals
        if g['cmd_type'] == BasicMotion.Goal.SET and g['axes'] == 'xyz' and abs(g['target'][2] - 0.85) < 1e-3
    ]
    assert len(lift_goals) >= 1
    gx, gy, gz, _ = lift_goals[-1]['target']
    assert gz == pytest.approx(0.85, abs=1e-3)
    assert gx < 14.3 - 0.65, f'expected back-off from 14.3m, got {gx:.2f}m'
    assert abs(gy) < 0.1


def test_transit_snag_escape_triggers_after_10s_stall():
    """Physical stall >=10s during transit (before standoff) triggers unhook back-off + sidestep."""
    clk = _Clock()
    node = _FakeRunner(x=5.0, y=0.0, z=0.85, yaw=0.0)
    bumper = FlareBumper(
        node,
        {
            'flare_color': 'blue',
            'flare_class_id': 1,
            'target_x': 15.0,
            'target_y': 0.0,
            'transit_depth': 0.85,
            'bump_depth': 1.15,
            'align_trigger_dist': 2.6,
            'approach_timeout': 14.0,
            'step_period': 1.0,
            'use_field_nav': False,
            'spiral_fallback_enabled': False,
            'retreat_distance': 0.0,
            'max_bump_attempts': 1,
        },
        clock=clk.now,
        sleep=clk.sleep,
    )
    orig_send = node._send_action_goal

    def frozen_send(cmd_type, target, axes='', **kw):
        node.goals.append({'cmd_type': cmd_type, 'target': list(target), 'axes': axes, 'update_only': kw.get('update_only', False)})
        # Keep robot frozen at (5.0, 0.0) during update_only transit commands
        if not kw.get('update_only'):
            return orig_send(cmd_type, target, axes, **kw)
        return True, 'ok'

    node._send_action_goal = frozen_send
    try:
        bumper.execute()
    finally:
        bumper.destroy()

    unhook_logs = [ln for ln in node._logger.lines if 'executing unhook back-off + sidestep' in ln]
    assert len(unhook_logs) >= 1, f'expected unhook escape log, got: {node._logger.lines}'
    esc_goals = [
        g for g in node.goals
        if g['cmd_type'] == BasicMotion.Goal.SET and g['axes'] == 'xyz' and not g['update_only']
    ]
    assert len(esc_goals) >= 1
    ex, ey, ez, _ = esc_goals[0]['target']
    assert ex < 5.0 - 0.5
    assert abs(ey) > 0.8
    assert ez <= 0.66


def test_out_of_pool_preset_is_clamped_before_transit():
    """Out-of-bounds preset target_y=13.5 must be clamped inside field_bounds_xy with 0.85m margin."""
    clk = _Clock()
    node = _FakeRunner(x=10.0, y=5.0, z=0.85, yaw=0.0)
    bumper = FlareBumper(
        node,
        {
            'flare_color': 'blue',
            'flare_class_id': 1,
            'target_x': 15.0,
            'target_y': 13.5,
            'transit_depth': 0.85,
            'bump_depth': 1.15,
            'align_trigger_dist': 2.6,
            'approach_timeout': 1.0,
            'use_field_nav': True,
            'field_bounds_xy': [0.0, 25.0, -12.5, 12.5],
            'spiral_fallback_enabled': False,
            'retreat_distance': 0.0,
            'max_bump_attempts': 1,
        },
        clock=clk.now,
        sleep=clk.sleep,
    )
    try:
        bumper.execute()
    finally:
        bumper.destroy()
    assert bumper._target_y <= 11.65 + 1e-6
    assert any('clamped preset target' in ln for ln in node._logger.lines)
