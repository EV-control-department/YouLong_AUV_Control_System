"""Lifecycle tests for ``skill_server`` (review findings 3/7/8).

No executor spin is needed: the node is constructed (so the ActionServer and
subscribers exist) and the callbacks are called directly with fake goal handles.
"""

from __future__ import annotations

import json
import time

import pytest
import rclpy
from std_srvs.srv import Trigger

from uv_msgs.action import ExecuteSkill


class _FakeGoalHandle:
    def __init__(self, name: str, params=None, timeout: float = 0.0,
                 cancel_requested: bool = False):
        self.request = ExecuteSkill.Goal()
        self.request.skill_name = name
        self.request.params_json = json.dumps(params or {})
        self.request.timeout = timeout
        self._cancel_requested = cancel_requested
        self.terminal = None
        self.cancel_calls = 0

    @property
    def is_cancel_requested(self):
        return self._cancel_requested

    def publish_feedback(self, _feedback):
        pass

    def cancel_goal_async(self):
        self.cancel_calls += 1

    def succeed(self):
        self.terminal = 'succeed'

    def abort(self):
        self.terminal = 'abort'

    def canceled(self):
        self.terminal = 'canceled'


@pytest.fixture(scope='module')
def server():
    rclpy.init()
    from uv_agent.skill_server import SkillServerNode
    node = SkillServerNode()
    yield node
    node.destroy_node()
    rclpy.try_shutdown()


def _fresh_pose(server) -> None:
    server._pose = {
        'recv': time.monotonic(),
        'pose': (0.0, 0.0, 0.0, 0.0),
        'origin': (5.0, -9.0, 6.0, 0.0),
    }


def test_start_is_idempotent_and_does_not_rewrite_the_origin(server, monkeypatch):
    called = []

    def boom(*args, **kwargs):
        called.append(args)
        raise AssertionError('second START must not execute')

    monkeypatch.setattr(server.executor_, 'execute', boom)
    _fresh_pose(server)
    server._origin_valid = True
    server._task_busy = False

    handle = _FakeGoalHandle('start')
    result = server._execute_cb(handle)

    assert result.success is True
    assert 'idempotent' in result.message
    assert json.loads(result.data_json)['idempotent'] is True
    assert handle.terminal == 'succeed'
    assert called == []
    assert server._busy is False


def test_motion_is_rejected_while_task_runner_is_busy(server, monkeypatch):
    called = []
    monkeypatch.setattr(server.executor_, 'execute',
                        lambda *a, **k: called.append(a))
    _fresh_pose(server)
    server._origin_valid = True
    server._actuation = True
    server._task_busy = True
    server._task_name = 'setx'

    handle = _FakeGoalHandle('move_to_point', {'x': 1.0, 'y': 0.0})
    result = server._execute_cb(handle)

    assert result.success is False
    assert 'task_runner busy' in result.message
    assert handle.terminal == 'abort'
    assert called == []
    server._task_busy = False


def test_disable_cancels_the_active_goal_and_latches_hold(server, monkeypatch):
    holds = []
    monkeypatch.setattr(server.executor_, 'hold_now',
                        lambda: holds.append(True) or True)
    active = _FakeGoalHandle('move_to_point')
    server._active_handle = active
    server._busy = False
    server._actuation = True

    response = server._disable_cb(None, Trigger.Response())

    assert response.success is True
    assert 'hold latched' in response.message
    assert active.cancel_calls == 1
    assert holds == [True]
    assert server._actuation is False
