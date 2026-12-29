"""Unit tests for SAUVC 2027 BallReacquirer (alignment-only + optional servo2)."""

from __future__ import annotations

import json
import math
import threading
from pathlib import Path
from types import SimpleNamespace

import pytest

from uv_msgs.action import BasicMotion
from uv_task.ball_reacquirer import BallReacquirer, _resolve_drum_class_id


class _FakeLogger:
    def info(self, msg: str) -> None:
        pass

    def warn(self, msg: str) -> None:
        pass

    def warning(self, msg: str) -> None:
        pass

    def error(self, msg: str) -> None:
        pass


class _FakeNode:
    def __init__(self, *, mission_state=None, tracked=None, align_ok=True, align_xy=(20.0, 2.0)):
        self.stopped = False
        self._cmd_x = 15.0
        self._cmd_y = 5.0
        self._cmd_z = 0.85
        self._cmd_yaw = 0.0
        self._robot_pose = (15.0, 5.0, 0.85, 0.0, 0.0, 0.0)
        self._mission_state_lock = threading.Lock()
        self.mission_state = dict(mission_state or {})
        self._tracked = tracked
        self._align_ok = align_ok
        self._last_align_target_xy = align_xy if align_ok else None
        self.goals = []
        self.servos = []
        self.state_updates = []
        self._logger = _FakeLogger()

    def get_logger(self):
        return self._logger

    def _best_tracked_object_odom(self, class_id, *, min_quality=0.25, max_age_s=120.0):
        if self._tracked is None:
            return None
        return self._tracked.get(int(class_id))

    def _send_action_goal(self, cmd_type, values, axes, timeout=10.0, quiet=False, update_only=False):
        self.goals.append((cmd_type, list(values), axes))
        return True, 'ok'

    def _align_to_class(self, class_id, label):
        return self._align_ok

    def _downward_fallback_search(self, class_id, label, **kwargs):
        return False

    def set_servo(self, angle_rad, label, servo_id=1):
        self.servos.append((servo_id, angle_rad, label))

    def update_mission_state(self, **kwargs):
        self.mission_state.update(kwargs)
        self.state_updates.append(dict(kwargs))


def test_resolve_drum_class_id():
    assert _resolve_drum_class_id('blue') == 0
    assert _resolve_drum_class_id('red') == 4
    assert _resolve_drum_class_id('cid_4') == 4
    assert _resolve_drum_class_id(None, fallback=0) == 0


def test_target_resolution_priority_and_missing():
    node_ball = _FakeNode(
        mission_state={
            'dropped_ball_odom': [20.35, -1.05],
            'dropped_drum_odom': [20.1, -1.2],
            'dropped_drum_color': 'red',
        },
        tracked={0: (19.0, 0.0, 1.8, 0.9)},
    )
    r0 = BallReacquirer(node_ball, {'fallback_target_x': 21.0, 'fallback_target_y': 2.0})
    assert r0._resolve_target() == (20.35, -1.05, 4, 'mission_state_ball')

    node = _FakeNode(
        mission_state={'dropped_drum_odom': [20.1, -1.2], 'dropped_drum_color': 'blue'},
        tracked={0: (19.0, 0.0, 1.8, 0.9)},
    )
    r = BallReacquirer(node, {'fallback_target_x': 21.0, 'fallback_target_y': 2.0})
    assert r._resolve_target() == (20.1, -1.2, 0, 'mission_state')

    node_tracked = _FakeNode(tracked={4: (20.5, 3.0, 1.8, 0.7)})
    r2 = BallReacquirer(node_tracked, {})
    assert r2._resolve_target() == (20.5, 3.0, 4, 'perception_fallback_cid_4')

    node_empty = _FakeNode()
    r3 = BallReacquirer(node_empty, {'fallback_target_x': 20.0, 'fallback_target_y': 1.0})
    assert r3._resolve_target() == (20.0, 1.0, 0, 'preset_fallback')
    assert BallReacquirer(node_empty, {}).execute() is False


def test_alignment_only_uses_cad_offset_and_skips_servo2():
    node = _FakeNode(
        mission_state={'dropped_drum_odom': [20.0, 2.0], 'dropped_drum_color': 'blue'},
        align_ok=True,
        align_xy=(20.2, 2.1),
    )
    node._cmd_yaw = 90.0
    r = BallReacquirer(
        node,
        {
            'use_field_nav': False,
            'align_offset_x': 0.0955,
            'align_offset_y': -0.0889,
            'hover_depth': 0.95,
            'hold_after_align_s': 0.0,
            'actuate_servo': False,
        },
    )
    assert r.execute() is True
    assert node.servos == []
    assert node.mission_state['ball_reacquired'] is False

    # WTRAVEL updates node._cmd_yaw to the approach bearing; SET must apply the
    # body-frame ArmMagnet offset rotated by that exact yaw (split into xyrz + z).
    xy_goals = [g for g in node.goals if g[0] == BasicMotion.Goal.SET and g[2] == 'xyrz']
    z_goals = [g for g in node.goals if g[0] == BasicMotion.Goal.SET and g[2] == 'z']
    assert len(xy_goals) == 1
    vals = xy_goals[0][1]
    yaw_rad = math.radians(node._cmd_yaw)
    expected_x = 20.2 + 0.0955 * math.cos(yaw_rad) - (-0.0889) * math.sin(yaw_rad)
    expected_y = 2.1 + 0.0955 * math.sin(yaw_rad) + (-0.0889) * math.cos(yaw_rad)
    assert vals[0] == pytest.approx(expected_x, abs=1e-4)
    assert vals[1] == pytest.approx(expected_y, abs=1e-4)
    assert vals[3] == pytest.approx(node._cmd_yaw, abs=1e-4)
    assert z_goals[-1][1][2] == pytest.approx(0.95, abs=1e-4)

    # Also verify exact yaw=90 deg rotation when already holding yaw=90
    node2 = _FakeNode(
        mission_state={'dropped_drum_odom': [20.0, 2.0], 'dropped_drum_color': 'blue'},
        align_ok=True,
        align_xy=(20.2, 2.1),
    )
    node2._cmd_yaw = 90.0
    r2 = BallReacquirer(
        node2,
        {
            'use_field_nav': False,
            'align_offset_x': 0.0955,
            'align_offset_y': -0.0889,
            'hover_depth': 0.95,
            'hold_after_align_s': 0.0,
            'actuate_servo': False,
        },
    )
    r2._navigate_to_drum = lambda tx, ty: True
    assert r2.execute() is True
    vals2 = [g for g in node2.goals if g[0] == BasicMotion.Goal.SET and g[2] == 'xyrz'][0][1]
    assert vals2[0] == pytest.approx(20.2 + 0.0889, abs=1e-4)
    assert vals2[1] == pytest.approx(2.1 + 0.0955, abs=1e-4)


def test_optional_servo2_actuation():
    node = _FakeNode(
        mission_state={'dropped_drum_odom': [20.0, 2.0], 'dropped_drum_color': 'blue'},
        align_ok=True,
        align_xy=(20.0, 2.0),
    )
    r = BallReacquirer(
        node,
        {
            'use_field_nav': False,
            'hold_after_align_s': 0.0,
            'actuate_servo': True,
            'servo_id': 2,
            'servo_deploy_angle_rad': -1.45,
            'servo_stow_angle_rad': 0.0,
            'servo_reset_delay_s': 0.01,
        },
    )
    assert r.execute() is True
    assert len(node.servos) == 2
    assert node.servos[0][0] == 2 and node.servos[0][1] == pytest.approx(-1.45)
    assert node.servos[1][0] == 2 and node.servos[1][1] == pytest.approx(0.0)
    assert node.mission_state['ball_reacquired'] is True


def test_tasks_json_orders_reacquire_after_flares_before_surface():
    cfg_path = Path(__file__).resolve().parents[1] / 'config' / 'tasks.json'
    data = json.loads(cfg_path.read_text(encoding='utf-8'))
    names = [t['name'] for t in data['tasks']]
    assert 'reacquire_ball' in names
    idx_reacq = names.index('reacquire_ball')
    last_flare = max(i for i, n in enumerate(names) if n == 'bump_flare')
    idx_surface = names.index('surface_in_square')
    assert last_flare < idx_reacq < idx_surface
    reacq_params = data['tasks'][idx_reacq]['params']
    assert reacq_params['servo_id'] == 2
    assert reacq_params['servo_deploy_angle_rad'] == pytest.approx(-1.45)


def test_magnet_align_xy_timeout_scales_with_distance():
    """103012/112802 regression: far down_search offset scales xyrz timeout above 15s."""
    node = _FakeNode(
        mission_state={'dropped_drum_odom': [21.0, -8.5], 'dropped_drum_color': 'blue'},
        align_ok=False,
    )
    node._robot_pose = (24.0, -10.0, 0.50, 0.0, 0.0, 0.0)
    node._cmd_x, node._cmd_y, node._cmd_z = 21.0, -8.5, 0.50
    timeouts = []
    orig_send = node._send_action_goal

    def spy_send(cmd_type, values, axes, timeout=10.0, quiet=False, update_only=False):
        timeouts.append((axes, timeout))
        return orig_send(cmd_type, values, axes, timeout=timeout, quiet=quiet, update_only=update_only)

    node._send_action_goal = spy_send
    r = BallReacquirer(
        node,
        {'use_field_nav': False, 'hover_depth': 0.95, 'hold_after_align_s': 0.0},
    )
    assert r.execute() is True
    xy_to = [to for ax, to in timeouts if ax == 'xyrz'][-1]
    z_to = [to for ax, to in timeouts if ax == 'z'][-1]
    assert xy_to >= 40.0
    assert z_to >= 24.0
