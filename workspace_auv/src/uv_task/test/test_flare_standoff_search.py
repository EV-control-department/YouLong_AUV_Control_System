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
    recorded_kw = []

    def stall_send(cmd_type, target, axes='', **kw):
        recorded_kw.append((cmd_type, axes, dict(kw)))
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
    lift_kws = [kw for (ct, ax, kw) in recorded_kw if ct == BasicMotion.Goal.SET and ax == 'xyz']
    assert lift_kws[0]['timeout'] >= 16.0
    assert lift_kws[0]['tolerance'][:2] == (0.45, 0.45)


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


def _run_jerk_scenario(
    *,
    est_xy_present: bool,
    flare_x: float,
    start_x: float,
    speed_fn,
    max_t: float = 4.0,
    dt: float = 0.1,
):
    clk = _Clock()
    node = _FakeRunner(x=start_x, y=0.0, z=0.85, yaw=0.0)
    bumper = FlareBumper(
        node,
        {
            'flare_color': 'blue',
            'flare_class_id': 1,
            'target_x': flare_x,
            'target_y': 0.0,
            'transit_depth': 0.85,
            'bump_depth': 1.15,
            'align_trigger_dist': 5.0,
            'look_hold_s': 0.05,
            'look_min_hits': 1,
            'align_observations': 2,
            'align_interval': 0.05,
            'align_pre_settle_s': 0.0,
            'unseen_confirm_enabled': False,
            'stall_confirm_enabled': False,
            'jerk_confirm_enabled': True,
            'jerk_confirm_hold_s': 0.65,
            'jerk_max_reverse_mps': 0.25,
            'jerk_ratio_thresh': 5.0,
            'jerk_window_s': 1.0,
            'jerk_min_decel': 0.18,
            'jerk_min_prev_speed': 0.08,
            'jerk_min_speed_drop': 0.09,
            'stall_min_advance_m': 0.30,
            'contact_detect_dist': 0.90,
            'bump_overshoot': 1.5,
            'bump_timeout': max_t + 1.0,
            'step_period': dt,
            'use_field_nav': False,
            'spiral_fallback_enabled': False,
            'retreat_distance': 0.0,
            'max_bump_attempts': 1,
        },
        clock=clk.now,
        sleep=clk.sleep,
    )
    orig_send = node._send_action_goal
    t0 = [None]

    def vel_send(cmd_type, target, axes='', **kw):
        if kw.get('update_only') and cmd_type == BasicMotion.Goal.SET:
            if t0[0] is None:
                t0[0] = clk.now()
            rel = clk.now() - t0[0]
            if rel > max_t:
                node._robot_pose[0] = target[0]
                return True, 'ok'
            v = speed_fn(rel)
            node._robot_pose[0] += v * dt
            return True, 'ok'
        return orig_send(cmd_type, target, axes, **kw)

    node._send_action_goal = vel_send
    if est_xy_present:
        bumper._det_cb('front_left', _det_arr(1, 640.0, 480.0))
        bumper._det_cb('front_right', _det_arr(1, 640.0, 480.0))
    try:
        bumper.execute()
    finally:
        bumper.destroy()
    return node._logger.lines


def test_dyn_impact_rejects_dvl_false_lock_spike_and_unphysical_jump():
    """091856 regression: 0.45s DVL reverse spike (then recovery) MUST NOT confirm DYN IMPACT."""
    def spike_speed(rel: float) -> float:
        if 2.2 <= rel < 2.65:
            return -0.22  # mild reverse spike (passes phys_ok=-0.30) that recovers at 2.65s
        return 0.20

    logs = _run_jerk_scenario(
        est_xy_present=True,
        flare_x=15.0,
        start_x=14.0,
        speed_fn=spike_speed,
        max_t=4.5,
    )
    assert not any('DYN IMPACT detected' in ln for ln in logs), logs
    assert any('DYN IMPACT candidate cancelled' in ln for ln in logs), logs

    # Unphysical huge reverse jump (like 091856 raw -0.62 m/s) even if held -> rejected by phys_ok
    def huge_jump(rel: float) -> float:
        if 2.2 <= rel < 3.7:
            return -0.60
        return 0.20

    logs2 = _run_jerk_scenario(
        est_xy_present=True,
        flare_x=15.0,
        start_x=14.0,
        speed_fn=huge_jump,
        max_t=4.5,
    )
    assert not any('DYN IMPACT detected' in ln for ln in logs2), logs2


def test_dyn_impact_rejects_far_deceleration_even_if_sustained():
    """Sustained deceleration far from flare (dist_flare > 1.2m) MUST NOT confirm DYN IMPACT."""
    def stop_far(rel: float) -> float:
        return 0.20 if rel < 2.2 else 0.0

    logs = _run_jerk_scenario(
        est_xy_present=True,
        flare_x=18.0,
        start_x=15.0,
        speed_fn=stop_far,
        max_t=4.5,
    )
    assert not any('DYN IMPACT detected' in ln for ln in logs), logs


def test_dyn_impact_confirms_sustained_near_flare_decel():
    """Genuine sustained slowdown near visually estimated flare confirms DYN IMPACT after hold_s."""
    def real_hit(rel: float) -> float:
        return 0.20 if rel < 2.2 else 0.0

    logs = _run_jerk_scenario(
        est_xy_present=True,
        flare_x=15.0,
        start_x=14.0,
        speed_fn=real_hit,
        max_t=4.5,
    )
    assert any('DYN IMPACT detected on attempt 1!' in ln for ln in logs), logs


def test_transient_result_timeout_retries_instead_of_aborting():
    """Single transient DDS Result timeout during approach/bump streaming SET must retry."""
    clk = _Clock()
    node = _FakeRunner(x=10.0, y=0.0, z=0.85, yaw=0.0)
    bumper = FlareBumper(
        node,
        {
            'flare_color': 'yellow',
            'flare_class_id': 7,
            'target_x': 15.0,
            'target_y': 0.0,
            'transit_depth': 0.85,
            'bump_depth': 1.15,
            'align_trigger_dist': 2.6,
            'look_hold_s': 0.05,
            'look_min_hits': 1,
            'align_observations': 2,
            'align_interval': 0.05,
            'align_pre_settle_s': 0.0,
            'unseen_confirm_enabled': False,
            'stall_confirm_enabled': True,
            'stall_min_advance_m': 0.2,
            'contact_detect_dist': 1.5,
            'contact_stall_s': 0.3,
            'lift_clear_on_hit': False,
            'use_field_nav': False,
            'spiral_fallback_enabled': False,
            'retreat_distance': 0.0,
            'max_bump_attempts': 1,
        },
        clock=clk.now,
        sleep=clk.sleep,
    )
    orig_send = node._send_action_goal
    update_calls = [0]

    def flaky_send(cmd_type, target, axes='', **kw):
        if kw.get('update_only') and cmd_type == BasicMotion.Goal.SET:
            update_calls[0] += 1
            if update_calls[0] == 2:
                return False, 'Result timeout'
            if node._robot_pose[0] < 14.3:
                node._robot_pose[0] = min(14.3, target[0])
            return True, 'ok'
        return orig_send(cmd_type, target, axes, **kw)

    node._send_action_goal = flaky_send
    bumper._det_cb('front_left', _det_arr(7, 640.0, 480.0))
    bumper._det_cb('front_right', _det_arr(7, 640.0, 480.0))
    try:
        assert bumper.execute() is True
    finally:
        bumper.destroy()
    assert any('transient approach SET failure (Result timeout) retry 1/3' in ln for ln in node._logger.lines)


def _run_unseen_confirm_case(*, aligned: bool, vanish_norm_x: float, start_x: float, flare_x: float, vanish_after_x: float):
    clk = _Clock()
    node = _FakeRunner(x=start_x, y=0.0, z=0.85, yaw=0.0)
    bumper = FlareBumper(
        node,
        {
            'flare_color': 'yellow',
            'flare_class_id': 7,
            'target_x': flare_x,
            'target_y': 0.0,
            'transit_depth': 0.85,
            'bump_depth': 1.15,
            'align_trigger_dist': 5.0,
            'look_hold_s': 0.05,
            'look_min_hits': 1,
            'yaw_scan_enabled': False,
            'align_observations': 2,
            'align_interval': 0.05,
            'align_pre_settle_s': 0.0,
            'unseen_confirm_enabled': True,
            'unseen_confirm_dist_m': 1.0,
            'stall_confirm_enabled': False,
            'jerk_confirm_enabled': False,
            'contact_detect_dist': 0.90,
            'bump_overshoot': 1.5,
            'bump_servo_enabled': False,
            'step_period': 0.1,
            'use_field_nav': False,
            'spiral_fallback_enabled': False,
            'retreat_distance': 0.0,
            'max_bump_attempts': 1,
        },
        clock=clk.now,
        sleep=clk.sleep,
    )
    # Scale px relative to bumper's configured front image width so norm_x == vanish_norm_x
    w = float(bumper._front_size[0])
    cx_img = w / 2.0
    px = cx_img + vanish_norm_x * cx_img
    orig_send = node._send_action_goal

    def move_send(cmd_type, target, axes='', **kw):
        if kw.get('update_only') and cmd_type == BasicMotion.Goal.SET:
            in_bump = any('bumping flare' in ln for ln in node._logger.lines)
            if in_bump:
                node._robot_pose[0] = min(target[0], node._robot_pose[0] + 0.25)
                if node._robot_pose[0] < vanish_after_x:
                    bumper._det_cb('front_left', _det_arr(7, px, 480.0))
                    bumper._det_cb('front_right', _det_arr(7, px, 480.0))
                else:
                    bumper._front_detections.clear()
            return True, 'ok'
        return orig_send(cmd_type, target, axes, **kw)

    node._send_action_goal = move_send
    if aligned:
        bumper._det_cb('front_left', _det_arr(7, cx_img, 480.0))
        bumper._det_cb('front_right', _det_arr(7, cx_img, 480.0))
    try:
        bumper.execute()
    finally:
        bumper.destroy()
    return node._logger.lines


def test_unseen_confirm_rejects_blind_and_edge_and_far_vanish():
    """103012 regression: blind bump (norm_x=0.02), edge drift (norm_x=0.54), and far fog vanish MUST NOT confirm."""
    blind_logs = _run_unseen_confirm_case(
        aligned=False, vanish_norm_x=0.02, start_x=13.0, flare_x=15.0, vanish_after_x=14.6
    )
    assert not any('confirmed hit/knockdown' in ln for ln in blind_logs), blind_logs
    assert any('BLIND bump' in ln for ln in blind_logs), blind_logs

    edge_logs = _run_unseen_confirm_case(
        aligned=True, vanish_norm_x=0.54, start_x=13.5, flare_x=15.0, vanish_after_x=14.6
    )
    assert not any('confirmed hit/knockdown' in ln for ln in edge_logs), edge_logs
    assert any('OFF-CENTER' in ln for ln in edge_logs), edge_logs

    far_logs = _run_unseen_confirm_case(
        aligned=True, vanish_norm_x=0.05, start_x=11.5, flare_x=15.0, vanish_after_x=12.5
    )
    assert not any('confirmed hit/knockdown' in ln for ln in far_logs), far_logs
    assert any('TOO FAR from estimate' in ln for ln in far_logs), far_logs


def test_unseen_confirm_accepts_aligned_near_center_vanish():
    """Genuine aligned knockdown near flare with norm_x=0.12 confirms hit after 1.0m."""
    logs = _run_unseen_confirm_case(
        aligned=True, vanish_norm_x=0.12, start_x=13.5, flare_x=15.0, vanish_after_x=14.6
    )
    assert any('confirmed hit/knockdown' in ln for ln in logs), logs


def test_stall_confirm_rejects_wall_slam_past_flare():
    """120351 regression: stalling past flare against pool wall (dist_flare=1.86m) MUST NOT confirm hit."""
    clk = _Clock()
    node = _FakeRunner(x=13.0, y=0.0, z=0.85, yaw=0.0)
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
            'look_hold_s': 0.05,
            'look_min_hits': 1,
            'yaw_scan_enabled': False,
            'unseen_confirm_enabled': False,
            'jerk_confirm_enabled': False,
            'stall_confirm_enabled': True,
            'stall_min_advance_m': 0.4,
            'contact_detect_dist': 0.90,
            'contact_stall_s': 0.3,
            'bump_overshoot': 2.5,
            'bump_timeout': 3.0,
            'step_period': 0.1,
            'use_field_nav': False,
            'spiral_fallback_enabled': False,
            'retreat_distance': 0.0,
            'max_bump_attempts': 1,
        },
        clock=clk.now,
        sleep=clk.sleep,
    )
    orig_send = node._send_action_goal

    def wall_send(cmd_type, target, axes='', **kw):
        if kw.get('update_only') and cmd_type == BasicMotion.Goal.SET:
            # Overshoot past flare (15.0) and slam into wall at x=16.86 (dist_flare=1.86m > 1.50m)
            node._robot_pose[0] = min(16.86, node._robot_pose[0] + 0.5)
            return True, 'ok'
        return orig_send(cmd_type, target, axes, **kw)

    node._send_action_goal = wall_send
    try:
        bumper.execute()
    finally:
        bumper.destroy()
    assert not any('physical contact confirmed' in ln for ln in node._logger.lines), node._logger.lines


def test_spiral_sweep_scales_timeout_and_ignores_open_water_progress_timeout():
    """133359 regression: spiral sweep must scale wp timeout and NOT declare hit when moving in open water."""
    clk = _Clock()
    node = _FakeRunner(x=15.0, y=-2.0, z=1.15, yaw=0.0)
    bumper = FlareBumper(
        node,
        {
            'flare_color': 'blue',
            'flare_class_id': 1,
            'target_x': 15.0,
            'target_y': 0.0,
            'spiral_start_radius': 0.3,
            'spiral_max_radius': 0.6,
            'spiral_radius_step': 0.3,
            'spiral_angle_step_deg': 180.0,
            'spiral_waypoint_timeout': 8.0,
            'spiral_timeout': 60.0,
            'field_bounds_xy': [0.0, 25.0, -12.5, 12.5],
        },
        clock=clk.now,
        sleep=clk.sleep,
    )
    calls = []
    cmd_seq = []

    def spy_send(cmd_type, target, axes='', timeout=10.0, **kw):
        cmd_seq.append(cmd_type)
        if cmd_type == BasicMotion.Goal.STAY:
            return True, 'ok'
        calls.append((list(target), timeout))
        if len(calls) == 1:
            # Move 1.1m toward center before timing out in open water -> MUST continue!
            node._robot_pose[1] += 1.1
            clk.sleep(timeout)
            return False, 'motion timeout'
        # On wp 2, truly blocked (moved 0.02m near center) -> confirm contact!
        node._robot_pose[1] = -0.1
        clk.sleep(1.0)
        return False, 'motion timeout'

    node._send_action_goal = spy_send
    try:
        assert bumper._spiral_sweep_bump(15.0, 0.0, 1.15) is True
    finally:
        bumper.destroy()
    assert cmd_seq[0] == BasicMotion.Goal.STAY
    assert cmd_seq[1] == BasicMotion.Goal.WMOVE
    assert len(calls) >= 2
    assert calls[0][1] > 15.0  # scaled well above 8.0s for ~2.0m approach!
    assert any('open water' in ln for ln in node._logger.lines), node._logger.lines
    assert any('spiral contact/blocked' in ln for ln in node._logger.lines), node._logger.lines


def test_spiral_sweep_stays_first_and_rejects_015m_uturn_displacement():
    """221719 regression: STAY before spiral and moved=0.149m timeout MUST NOT confirm contact."""
    clk = _Clock()
    node = _FakeRunner(x=15.10, y=1.49, z=1.15, yaw=-80.0)
    bumper = FlareBumper(
        node,
        {
            'flare_color': 'red',
            'flare_class_id': 5,
            'target_x': 15.05,
            'target_y': 2.55,
            'spiral_start_radius': 0.3,
            'spiral_max_radius': 0.6,
            'spiral_radius_step': 0.3,
            'spiral_angle_step_deg': 180.0,
            'spiral_waypoint_timeout': 8.0,
            'spiral_timeout': 60.0,
            'field_bounds_xy': [0.0, 25.0, -12.5, 12.5],
        },
        clock=clk.now,
        sleep=clk.sleep,
    )
    cmd_seq = []
    wp_idx = [0]

    def spy_send(cmd_type, target, axes='', timeout=10.0, **kw):
        cmd_seq.append(cmd_type)
        if cmd_type == BasicMotion.Goal.STAY:
            return True, 'ok'
        wp_idx[0] += 1
        if wp_idx[0] == 1:
            # Mimic 221719 net Euclidean displacement ~0.149m after U-turn timeout -> MUST continue!
            node._robot_pose[1] += 0.149
            clk.sleep(timeout)
            return False, 'motion timeout'
        # Genuine block (moved 0.11m, matching 153155) -> MUST confirm contact!
        node._robot_pose[1] += 0.11
        clk.sleep(1.0)
        return False, 'motion timeout'

    node._send_action_goal = spy_send
    try:
        assert bumper._spiral_sweep_bump(15.05, 2.55, 1.15) is True
    finally:
        bumper.destroy()
    assert cmd_seq[0] == BasicMotion.Goal.STAY
    assert wp_idx[0] == 2
    assert any('open water' in ln for ln in node._logger.lines), node._logger.lines
    assert any('moved=0.11m' in ln for ln in node._logger.lines), node._logger.lines


def test_spiral_sweep_aborts_when_too_far_from_center():
    """150743 regression: refuse blind spiral sweep at bump depth when >4.0m from center."""
    clk = _Clock()
    node = _FakeRunner(x=15.0, y=-8.5, z=1.15, yaw=0.0)
    bumper = FlareBumper(
        node,
        {
            'flare_color': 'blue',
            'flare_class_id': 1,
            'target_x': 15.0,
            'target_y': 0.0,
            'spiral_max_radius': 1.2,
        },
        clock=clk.now,
        sleep=clk.sleep,
    )
    try:
        assert bumper._spiral_sweep_bump(15.0, 0.0, 1.15) is False
    finally:
        bumper.destroy()
    assert node.goals == []
    assert any('skipping blind spiral sweep' in ln for ln in node._logger.lines), node._logger.lines


def test_blind_bump_does_not_extend_goal_across_pool():
    """150743 regression: blind bump (aligned_ok=False) must NOT extend bump_goal up to max_bump_dist=9m."""
    clk = _Clock()
    node = _FakeRunner(x=13.0, y=0.0, z=0.85, yaw=0.0)
    bumper = FlareBumper(
        node,
        {
            'flare_color': 'blue',
            'flare_class_id': 1,
            'target_x': 15.0,
            'target_y': 0.0,
            'transit_depth': 0.85,
            'bump_depth': 1.15,
            'align_trigger_dist': 5.0,
            'look_hold_s': 0.05,
            'look_min_hits': 1,
            'yaw_scan_enabled': False,
            'unseen_confirm_enabled': True,
            'unseen_confirm_dist_m': 1.0,
            'stall_confirm_enabled': False,
            'jerk_confirm_enabled': False,
            'bump_servo_enabled': False,
            'bump_overshoot': 0.45,
            'max_bump_distance': 9.0,
            'bump_timeout': 15.0,
            'step_period': 0.1,
            'use_field_nav': False,
            'spiral_fallback_enabled': False,
            'retreat_distance': 0.0,
            'max_bump_attempts': 1,
        },
        clock=clk.now,
        sleep=clk.sleep,
    )
    orig_send = node._send_action_goal
    max_x = [13.0]

    def drag_send(cmd_type, target, axes='', **kw):
        if kw.get('update_only') and cmd_type == BasicMotion.Goal.SET:
            if any('bumping flare' in ln for ln in node._logger.lines):
                # Inject persistent stray detection throughout blind bump
                w = float(bumper._front_size[0])
                bumper._det_cb('front_left', _det_arr(1, w / 2.0, 480.0))
                bumper._det_cb('front_right', _det_arr(1, w / 2.0, 480.0))
                node._robot_pose[0] = min(target[0], node._robot_pose[0] + 0.5)
                max_x[0] = max(max_x[0], node._robot_pose[0])
            return True, 'ok'
        return orig_send(cmd_type, target, axes, **kw)

    node._send_action_goal = drag_send
    try:
        bumper.execute()
    finally:
        bumper.destroy()
    # raw=2.0m + eff_overshoot=1.15m => bump_goal~16.15m; MUST NOT extend to 22m (9m)!
    assert max_x[0] < 17.0, f'blind bump dragged too far: max_x={max_x[0]:.2f}m'
    assert any('passed through flare target' in ln for ln in node._logger.lines), node._logger.lines


def test_bump_servo_caps_cumulative_yaw_drift_and_extension_distance():
    """004022 regression: bump_servo MUST NOT hijack heading >20 deg or extend infinitely."""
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
            'align_trigger_dist': 5.0,
            'look_hold_s': 0.05,
            'look_min_hits': 1,
            'align_observations': 2,
            'align_interval': 0.05,
            'align_pre_settle_s': 0.0,
            'unseen_confirm_enabled': True,
            'stall_confirm_enabled': False,
            'jerk_confirm_enabled': False,
            'bump_servo_enabled': True,
            'bump_servo_gain': 1.0,
            'max_yaw_step_deg': 15.0,
            'bump_overshoot': 0.45,
            'max_bump_distance': 9.0,
            'bump_timeout': 15.0,
            'step_period': 0.1,
            'use_field_nav': False,
            'spiral_fallback_enabled': False,
            'retreat_distance': 0.0,
            'max_bump_attempts': 1,
            'field_bounds_xy': [0.0, 25.0, -12.5, 12.5],
        },
        clock=clk.now,
        sleep=clk.sleep,
    )
    orig_send = node._send_action_goal
    seen_yaws = []
    max_disp = [0.0]

    def hijack_send(cmd_type, target, axes='', **kw):
        if kw.get('update_only') and cmd_type == BasicMotion.Goal.SET:
            if any('bumping flare' in ln for ln in node._logger.lines):
                seen_yaws.append(float(target[3]))
                # Force _measure_flare_bearing_and_pos to report a distracting pole at +75 deg
                rad = math.radians(float(target[3]))
                node._robot_pose[0] += 0.35 * math.cos(rad)
                node._robot_pose[1] += 0.35 * math.sin(rad)
                disp = math.hypot(node._robot_pose[0] - 13.0, node._robot_pose[1])
                max_disp[0] = max(max_disp[0], disp)
                w = float(bumper._front_size[0])
                bumper._det_cb('front_left', _det_arr(5, w / 2.0, 480.0))
                bumper._det_cb('front_right', _det_arr(5, w / 2.0, 480.0))
            return True, 'ok'
        return orig_send(cmd_type, target, axes, **kw)

    bumper._measure_flare_bearing_and_pos = lambda: (75.0, (13.0, 8.0, 1.15)) if any('bumping flare' in ln for ln in node._logger.lines) else (0.0, (15.0, 0.0, 1.15))
    node._send_action_goal = hijack_send
    bumper._det_cb('front_left', _det_arr(5, float(bumper._front_size[0]) / 2.0, 480.0))
    bumper._det_cb('front_right', _det_arr(5, float(bumper._front_size[0]) / 2.0, 480.0))
    try:
        bumper.execute()
    finally:
        bumper.destroy()
    assert seen_yaws, 'expected bump SET commands'
    assert max(abs(y) for y in seen_yaws) <= 20.0 + 1e-6, f'servo hijacked yaw: {seen_yaws}'
    # raw=2.0m -> max_ext_dist = raw + 2.5 = 4.5m (+ at most one 0.35m step)
    assert max_disp[0] <= 5.0, f'bump extended too far: {max_disp[0]:.2f}m'


def test_spiral_sweep_does_not_declare_contact_on_truncated_deadline():
    """060140 regression: 1.0s remaining on spiral_timeout MUST NOT issue doomed WMOVE or report contact."""
    clk = _Clock()
    node = _FakeRunner(x=15.5, y=3.9, z=1.15, yaw=0.0)
    bumper = FlareBumper(
        node,
        {
            'flare_color': 'red',
            'flare_class_id': 5,
            'target_x': 15.75,
            'target_y': 3.43,
            'spiral_start_radius': 0.3,
            'spiral_max_radius': 1.2,
            'spiral_radius_step': 0.35,
            'spiral_angle_step_deg': 45.0,
            'spiral_waypoint_timeout': 8.0,
            'spiral_timeout': 45.0,
            'field_bounds_xy': [0.0, 25.0, -12.5, 12.5],
        },
        clock=clk.now,
        sleep=clk.sleep,
    )
    wmove_calls = []

    def spy_send(cmd_type, target, axes='', timeout=10.0, **kw):
        if cmd_type == BasicMotion.Goal.STAY:
            return True, 'ok'
        wmove_calls.append(timeout)
        # First wp moves 0.40m in open water and consumes 43.9s (only 1.1s left on 45s budget!)
        node._robot_pose[0] += 0.40
        clk.sleep(43.9)
        return False, 'motion timeout'

    node._send_action_goal = spy_send
    try:
        assert bumper._spiral_sweep_bump(15.75, 3.43, 1.15) is False
    finally:
        bumper.destroy()
    assert len(wmove_calls) == 1
    assert not any('spiral contact/blocked' in ln for ln in node._logger.lines), node._logger.lines
    assert any('without stall' in ln for ln in node._logger.lines), node._logger.lines


