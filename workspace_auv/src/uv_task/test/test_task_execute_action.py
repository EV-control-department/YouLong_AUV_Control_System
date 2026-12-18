"""``/task/execute`` ActionServer（`uv_msgs/ExecuteSkill`）与状态同步的测试。

对应 ``docs/agent/mvp_interfaces.md`` §3。原来 task_runner 只有**异步且无结果**
的 ``/task/exec`` 服务（``success`` 只表示"开跑了"，任务成败只能翻日志），Agent
无法知道一个技能到底成没成。``/task/execute`` 补上三件事：

1. 阻塞到任务结束，返回 ``success/message/data_json``；
2. 忙碌（任务列表在跑 / 另一条 action / ``/task/exec``）时在 goal 阶段 REJECT；
3. cancel 走与 ``/task/stop`` 相同的取消路径，并把"取消"作为结果回传。

外加执行前的 ``_sync_cmd_from_pose()``：用最新 ``PoseInfo`` 覆盖 ``_cmd_*``
（无新鲜位姿 ⇒ ``not_ready``），保证连续技能不会从上一条命令的"估计位置"漂移。
"""

from __future__ import annotations

import json
import threading
import time
from collections import deque

import pytest
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

from uv_msgs.action import BasicMotion, ExecuteSkill
from uv_msgs.msg import PoseInfo
from uv_msgs.srv import ExecTask


# --------------------------------------------------------------------------- #
# Fixtures：共用一个节点（__init__ 里有 5 s wait_for_server）
# --------------------------------------------------------------------------- #
@pytest.fixture(scope="module")
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture(scope="module")
def node(ros_context):
    from uv_task.task_runner import TaskRunnerNode

    n = TaskRunnerNode()
    yield n
    n.destroy_node()


@pytest.fixture
def clean(node):
    """保存/恢复会被 action 执行路径改写的节点状态。"""
    saved = (
        node._action_executing,
        node._action_task_name,
        node._execute_cancel_requested,
        node._shutdown_requested,
        node._task_timeout_override,
        node._task_hold_on_timeout,
        node._last_action_code,
        node._last_action_final_pose,
        node.running,
        node.stopped,
        node._debug_executing,
        node._debug_task_name,
        node._debug_mode,
        deque(node._pose_buffer),
        node._robot_pose,
        (node._cmd_x, node._cmd_y, node._cmd_z, node._cmd_yaw),
        node._active_goal_handle,
    )
    # 干净起点：空闲、无位姿、无命令位姿
    node._action_executing = False
    node._action_task_name = None
    node._execute_cancel_requested = False
    node._shutdown_requested = False
    node._task_timeout_override = -1.0
    node._task_hold_on_timeout = False
    node._last_action_code = 0
    node._last_action_final_pose = []
    node.running = False
    node.stopped = False
    node._debug_executing = False
    node._debug_task_name = None
    node._pose_buffer.clear()
    node._robot_pose = None
    node._cmd_x = node._cmd_y = node._cmd_z = node._cmd_yaw = 0.0
    node._active_goal_handle = None
    yield
    (
        node._action_executing,
        node._action_task_name,
        node._execute_cancel_requested,
        node._shutdown_requested,
        node._task_timeout_override,
        node._task_hold_on_timeout,
        node._last_action_code,
        node._last_action_final_pose,
        node.running,
        node.stopped,
        node._debug_executing,
        node._debug_task_name,
        node._debug_mode,
        node._pose_buffer,
        node._robot_pose,
        (node._cmd_x, node._cmd_y, node._cmd_z, node._cmd_yaw),
        node._active_goal_handle,
    ) = saved


def _push_pose(node, age: float = 0.0, x: float = 1.0, y: float = 2.0,
               z: float = 3.0, yaw: float = 45.0) -> None:
    """往 ``_pose_buffer`` 里塞一帧 PoseInfo（stamp = now - age）。"""
    msg = PoseInfo()
    msg.stamp = (node.get_clock().now() - Duration(seconds=age)).to_msg()
    msg.robot_x = x
    msg.robot_y = y
    msg.robot_z = z
    msg.robot_yaw = yaw
    node._pose_cb(msg)


# --------------------------------------------------------------------------- #
# 1) _sync_cmd_from_pose
# --------------------------------------------------------------------------- #
def test_sync_cmd_from_a_fresh_pose(node, clean) -> None:
    _push_pose(node, age=0.05, x=1.5, y=-2.5, z=0.7, yaw=33.0)

    assert node._sync_cmd_from_pose() is True
    assert (node._cmd_x, node._cmd_y, node._cmd_z, node._cmd_yaw) == (
        1.5, -2.5, 0.7, 33.0)


def test_sync_cmd_refuses_a_stale_pose(node, clean) -> None:
    """stamp 与节点时钟差 > 0.5 s ⇒ False（调用方据此回 not_ready）。"""
    _push_pose(node, age=2.0, x=9.0, y=9.0, z=9.0, yaw=99.0)
    node._cmd_x = 0.5

    assert node._sync_cmd_from_pose() is False
    assert node._cmd_x == 0.5, '过期位姿不能覆盖命令位姿'


def test_sync_cmd_reports_false_without_any_pose(node, clean) -> None:
    assert len(node._pose_buffer) == 0
    assert node._sync_cmd_from_pose() is False


# --------------------------------------------------------------------------- #
# 2) goal_callback：busy ⇒ REJECT
# --------------------------------------------------------------------------- #
def _goal(name: str = 'setz', params_json: str = '{"z": 1.0}',
          timeout: float = 0.0) -> ExecuteSkill.Goal:
    goal = ExecuteSkill.Goal()
    goal.skill_name = name
    goal.params_json = params_json
    goal.timeout = timeout
    return goal


def test_goal_rejected_while_the_task_list_runs(node, clean) -> None:
    node.running = True
    assert node._execute_goal_cb(_goal()) == GoalResponse.REJECT
    assert node._action_executing is False, '被拒绝的 goal 不该占位'


def test_goal_rejected_while_task_exec_service_runs(node, clean) -> None:
    node._debug_executing = True
    node._debug_task_name = 'setz'
    assert node._execute_goal_cb(_goal()) == GoalResponse.REJECT


def test_goal_rejected_while_another_action_goal_runs(node, clean) -> None:
    node._action_executing = True
    node._action_task_name = 'setz'
    assert node._execute_goal_cb(_goal()) == GoalResponse.REJECT


def test_goal_accepted_occupies_the_slot_before_execution(node, clean) -> None:
    """ACCEPT 时就占位：两次 DDS 往返之间不占位的话并发 goal 都会通过检查。"""
    assert node._execute_goal_cb(_goal('setz')) == GoalResponse.ACCEPT
    assert node._action_executing is True
    assert node._action_task_name == 'setz'


# --------------------------------------------------------------------------- #
# 3) execute_callback：result 形状 / data_json / 终态
# --------------------------------------------------------------------------- #
class _FakeExecuteGoalHandle:
    def __init__(self, goal: ExecuteSkill.Goal, cancel_requested: bool = False):
        self.request = goal
        self._cancel_requested = cancel_requested
        self.feedback: list[tuple[float, str]] = []
        self.terminal: str | None = None

    @property
    def is_cancel_requested(self) -> bool:
        return self._cancel_requested

    def publish_feedback(self, feedback) -> None:
        self.feedback.append((float(feedback.progress), str(feedback.state)))

    def succeed(self) -> None:
        self.terminal = 'succeed'

    def abort(self) -> None:
        self.terminal = 'abort'

    def canceled(self) -> None:
        self.terminal = 'canceled'


def test_unknown_task_fails_without_running_anything(node, clean) -> None:
    handle = _FakeExecuteGoalHandle(_goal('no_such_task', '{}'))
    result = node._execute_skill_cb(handle)

    assert result.success is False
    assert result.message.startswith('failed:unknown task')
    assert handle.terminal == 'abort'
    payload = json.loads(result.data_json)
    assert payload['task'] == 'no_such_task'
    assert 'elapsed_s' in payload


def test_invalid_params_json_fails(node, clean) -> None:
    handle = _FakeExecuteGoalHandle(_goal('setz', '{not json'))
    result = node._execute_skill_cb(handle)
    assert result.success is False
    assert result.message.startswith('failed:invalid params JSON')
    assert handle.terminal == 'abort'


def test_non_object_params_json_fails(node, clean) -> None:
    handle = _FakeExecuteGoalHandle(_goal('setz', '[1, 2, 3]'))
    result = node._execute_skill_cb(handle)
    assert result.success is False
    assert 'JSON object' in result.message


def test_not_ready_without_a_fresh_pose(node, clean, monkeypatch) -> None:
    """位姿过期⇒拒绝执行：相对/单轴任务从错误起点出发比不动更危险。"""
    called = []
    monkeypatch.setattr(node, '_execute_task',
                        lambda name, params: called.append(name) or True)
    handle = _FakeExecuteGoalHandle(_goal('setz', '{"z": 1.0}'))
    result = node._execute_skill_cb(handle)

    assert result.success is False
    assert result.message == 'not_ready'
    assert handle.terminal == 'abort'
    assert called == [], 'not_ready 时不能执行任务'


def test_success_result_and_data_json(node, clean, monkeypatch) -> None:
    called = []

    def fake_execute(name, params):
        called.append((name, dict(params), node._task_timeout_override))
        return True

    monkeypatch.setattr(node, '_execute_task', fake_execute)
    _push_pose(node, age=0.01)
    handle = _FakeExecuteGoalHandle(_goal('setz', '{"z": 1.0}', timeout=7.5))

    result = node._execute_skill_cb(handle)

    assert result.success is True
    assert result.message == ''
    assert handle.terminal == 'succeed'
    payload = json.loads(result.data_json)
    assert payload['task'] == 'setz'
    assert payload['elapsed_s'] >= 0.0
    # goal.timeout 覆盖该任务内所有 _send_action_goal 的 timeout
    assert called == [('setz', {'z': 1.0}, 7.5)]
    # busy 占位与 timeout 覆盖都必须归还
    assert node._action_executing is False
    assert node._task_timeout_override == -1.0
    # feedback：开始 -1/acting，结束 1.0/idle
    assert handle.feedback[0] == (-1.0, 'acting')
    assert handle.feedback[-1] == (1.0, 'idle')


def test_params_timeout_s_is_used_when_goal_timeout_is_unset(node, clean,
                                                             monkeypatch) -> None:
    seen = []
    monkeypatch.setattr(
        node, '_execute_task',
        lambda name, params: seen.append((dict(params), node._task_timeout_override)) or True)
    _push_pose(node)
    handle = _FakeExecuteGoalHandle(
        _goal('setz', '{"z": 1.0, "timeout_s": 2.5}', timeout=0.0))

    result = node._execute_skill_cb(handle)

    assert result.success is True
    params, override = seen[0]
    assert override == 2.5
    assert 'timeout_s' not in params, 'timeout_s 是任务级覆盖，不能漏给 handler'


def test_goal_timeout_wins_over_params_timeout_s(node, clean, monkeypatch) -> None:
    seen = []
    monkeypatch.setattr(
        node, '_execute_task',
        lambda name, params: seen.append((dict(params), node._task_timeout_override)) or True)
    _push_pose(node)
    handle = _FakeExecuteGoalHandle(
        _goal('setz', '{"z": 1.0, "timeout_s": 2.5}', timeout=9.0))

    assert node._execute_skill_cb(handle).success is True
    params, override = seen[0]
    assert override == 9.0, 'goal.timeout 优先于 params.timeout_s'
    assert 'timeout_s' not in params


def test_handler_failure_maps_to_failed_message(node, clean, monkeypatch) -> None:
    monkeypatch.setattr(node, '_execute_task', lambda name, params: False)
    _push_pose(node)
    handle = _FakeExecuteGoalHandle(_goal('setz'))

    result = node._execute_skill_cb(handle)

    assert result.success is False
    assert result.message.startswith('failed:')
    assert handle.terminal == 'abort'
    assert json.loads(result.data_json)['task'] == 'setz'


def test_handler_exception_is_reported_not_raised(node, clean, monkeypatch) -> None:
    def boom(name, params):
        raise RuntimeError('drive exploded')

    monkeypatch.setattr(node, '_execute_task', boom)
    _push_pose(node)
    handle = _FakeExecuteGoalHandle(_goal('setz'))

    result = node._execute_skill_cb(handle)

    assert result.success is False
    assert result.message.startswith('failed:RuntimeError')
    assert 'drive exploded' in result.message
    assert handle.terminal == 'abort'
    assert node._action_executing is False
    assert node.running is False


def test_cancel_before_execution_returns_cancelled(node, clean, monkeypatch) -> None:
    called = []
    monkeypatch.setattr(node, '_execute_task',
                        lambda name, params: called.append(name) or True)
    handle = _FakeExecuteGoalHandle(_goal('setz'), cancel_requested=True)

    result = node._execute_skill_cb(handle)

    assert (result.success, result.message) == (False, 'cancelled')
    assert handle.terminal == 'canceled'
    assert called == []


# --------------------------------------------------------------------------- #
# 4) cancel_callback：停 + 取消当前 BasicMotion goal
# --------------------------------------------------------------------------- #
class _FakeBasicGoalHandle:
    def __init__(self) -> None:
        self.accepted = True
        self.cancel_calls = 0

    def cancel_goal_async(self):
        self.cancel_calls += 1
        return None


def test_cancel_callback_stops_and_cancels_the_active_goal(node, clean) -> None:
    active = _FakeBasicGoalHandle()
    node._active_goal_handle = active
    handle = _FakeExecuteGoalHandle(_goal('wtravelxy'))

    response = node._execute_cancel_cb(handle)

    assert response == CancelResponse.ACCEPT
    assert node.stopped is True, 'cancel 必须置 stopped，_send_action_goal 才会退出轮询'
    assert node._execute_cancel_requested is True, (
        'cancel 可能比 execute_callback 先到，必须先记下标志再设终态')
    assert active.cancel_calls == 1, '当前 BasicMotion goal 必须被取消（先 hold 再返回）'


def test_cancel_that_arrived_before_execute_is_not_overridden(node, clean,
                                                              monkeypatch) -> None:
    """cancel_callback 已到（CANCELING 尚未置位）时，execute 不能复位 stopped 再开船。

    这是 cancel 与 execute 的竞态：goal 刚 ACCEPT、execute_callback 还没被调度，
    cancel 先到。若 execute 无条件 `stopped=False`，船会把一个已取消的任务跑完。
    """
    called = []
    monkeypatch.setattr(node, '_execute_task',
                        lambda name, params: called.append(name) or True)
    node._execute_cancel_requested = True
    node.stopped = True
    _push_pose(node)      # 即使位姿新鲜也必须拒绝执行
    handle = _FakeExecuteGoalHandle(_goal('setz'))   # is_cancel_requested 仍为 False

    result = node._execute_skill_cb(handle)

    assert (result.success, result.message) == (False, 'cancelled')
    assert handle.terminal == 'canceled'
    assert called == [], '已取消的 goal 不能再执行任务'
    assert node.stopped is True


# --------------------------------------------------------------------------- #
# 5) _send_action_goal 使用任务级 timeout 覆盖
# --------------------------------------------------------------------------- #
class _FakeFuture:
    def __init__(self, value=None, already_done=False):
        self._value = value
        self._done = threading.Event()
        if already_done:
            self._done.set()

    def done(self):
        return self._done.is_set()

    def result(self):
        return self._value


class _FakeResult:
    def __init__(self, success=True, message=''):
        self.success = success
        self.message = message


class _FakeResultWrapper:
    def __init__(self, result):
        self.result = result


class _FakeSendGoalHandle:
    def __init__(self):
        self.accepted = True

    def get_result_async(self):
        return _FakeFuture(
            _FakeResultWrapper(_FakeResult(True, '')), already_done=True)

    def cancel_goal_async(self):
        return _FakeFuture()


class _FakeActionClient:
    def __init__(self):
        self.sent = []

    def wait_for_server(self, timeout_sec=0.0):
        return True

    def send_goal_async(self, goal):
        self.sent.append(goal)
        return _FakeFuture(_FakeSendGoalHandle(), already_done=True)


def test_task_timeout_override_reaches_every_basic_motion_goal(node, clean) -> None:
    fake = _FakeActionClient()
    original = node._action_client
    node._action_client = fake
    try:
        node._task_timeout_override = 3.5
        ok, message = node._send_action_goal(
            BasicMotion.Goal.SET, [1.0, 0.0, 0.0, 0.0],
            timeout=60.0, quiet=True)
        assert (ok, message) == (True, '')
        assert fake.sent[-1].timeout == pytest.approx(3.5)

        # 覆盖 -1（未设置）时回到单条命令的 timeout
        node._task_timeout_override = -1.0
        assert node._send_action_goal(
            BasicMotion.Goal.SET, [1.0, 0.0, 0.0, 0.0],
            timeout=60.0, quiet=True)[0] is True
        assert fake.sent[-1].timeout == pytest.approx(60.0)
    finally:
        node._action_client = original


def test_agent_denied_tasks_are_rejected_before_running(node, clean,
                                                       monkeypatch) -> None:
    """The LLM-facing /task/execute must not expose thrust/velocity/manipulator."""
    called = []
    monkeypatch.setattr(node, '_execute_task',
                        lambda name, params: called.append(name) or True)
    _push_pose(node, age=0.0)
    for task in ('bforce', 'wvelocity', 'start', 'drop_beacon'):
        handle = _FakeExecuteGoalHandle(_goal(task, '{}'))
        result = node._execute_skill_cb(handle)
        assert result.success is False
        assert result.message.startswith('rejected:')
        assert task in result.message
        assert handle.terminal == 'abort'
    assert called == []


def test_agent_goal_forces_hold_on_timeout(node, clean) -> None:
    fake = _FakeActionClient()
    original = node._action_client
    node._action_client = fake
    try:
        node._task_hold_on_timeout = True
        assert node._send_action_goal(
            BasicMotion.Goal.SET, [1.0, 0.0, 0.0, 0.0],
            timeout=5.0, quiet=True)[0] is True
        assert fake.sent[-1].hold_on_timeout is True

        # old task-list / human path keeps the historical default (never stop).
        node._task_hold_on_timeout = False
        assert node._send_action_goal(
            BasicMotion.Goal.SET, [1.0, 0.0, 0.0, 0.0],
            timeout=5.0, quiet=True)[0] is True
        assert fake.sent[-1].hold_on_timeout is False
    finally:
        node._action_client = original


def test_basic_motion_result_code_reaches_data_json(node, clean,
                                                    monkeypatch) -> None:
    def fake_execute(name, params):
        node._last_action_code = 1          # TIMEOUT
        node._last_action_final_pose = [0.5, 0.0, 0.0, 0.0]
        return False

    monkeypatch.setattr(node, '_execute_task', fake_execute)
    _push_pose(node, age=0.0)
    result = node._execute_skill_cb(_FakeExecuteGoalHandle(_goal('setx',
                                                                 '{"x": 1.0}')))
    payload = json.loads(result.data_json)
    assert result.success is False
    assert payload['code'] == 1
    assert payload['final_pose'] == pytest.approx([0.5, 0.0, 0.0, 0.0])


# --------------------------------------------------------------------------- #
# 6) 与 /task/exec 的互斥（反向）
# --------------------------------------------------------------------------- #
def test_exec_service_is_rejected_while_the_action_runs(node, clean) -> None:
    node._debug_mode = True   # /task/exec 本身只在 debug_mode 下可用
    node._action_executing = True
    node._action_task_name = 'wtravelxy'
    request = ExecTask.Request()
    request.task_name = 'setz'
    request.params_json = '{"z": 1.0}'
    response = node._exec_task_cb(request, ExecTask.Response())

    assert response.success is False
    assert '/task/execute' in response.message


# --------------------------------------------------------------------------- #
# 7) 端到端：真实 ActionServer + 客户端（执行由 monkeypatch 的 handler 完成，
#    不需要 basic_motion server）
# --------------------------------------------------------------------------- #
def _wait_done(future, timeout: float = 10.0) -> bool:
    deadline = time.monotonic() + timeout
    while not future.done() and time.monotonic() < deadline:
        time.sleep(0.01)
    return future.done()


def test_action_server_end_to_end(node, clean, monkeypatch) -> None:
    called = []
    monkeypatch.setattr(
        node, '_execute_task',
        lambda name, params: called.append((name, dict(params))) or True)
    _push_pose(node, age=0.0)

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    client_node = Node('task_execute_test_client')
    executor.add_node(client_node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        client = ActionClient(client_node, ExecuteSkill, '/task/execute')
        assert client.wait_for_server(timeout_sec=10.0), 'action server 没起来'

        send_future = client.send_goal_async(
            _goal('setz', '{"z": 1.0}', timeout=5.0))
        assert _wait_done(send_future), 'goal response 超时'
        goal_handle = send_future.result()
        assert goal_handle.accepted is True

        result_future = goal_handle.get_result_async()
        assert _wait_done(result_future), 'result 超时（execute_callback 卡住了？）'
        result = result_future.result().result

        assert result.success is True
        assert result.message == ''
        assert json.loads(result.data_json)['task'] == 'setz'
        assert called == [('setz', {'z': 1.0})]
    finally:
        executor.shutdown()
        client_node.destroy_node()
        spin_thread.join(timeout=5.0)


# --------------------------------------------------------------------------- #
# 8) 端到端（更真实）：`/task/execute` → 真实 `_send_action_goal` → 本地
#    BasicMotion ActionServer。验证 MultiThreadedExecutor 下"action 回调里
#    阻塞等待另一个 action 的 result"不会死锁 —— 这是本次改造最核心的风险点。
# --------------------------------------------------------------------------- #
class _FakeBasicMotionServer(Node):
    """只做两件事：立即成功所有 BasicMotion goal + 30 Hz 发 PoseInfo。"""

    def __init__(self) -> None:
        super().__init__('fake_basic_motion')
        self._server = ActionServer(
            self, BasicMotion, 'basic_motion', execute_callback=self._execute)
        self._pose_pub = self.create_publisher(
            PoseInfo, '/basic_motion/pose_info', 10)
        self.create_timer(1.0 / 30.0, self._publish_pose)

    def _execute(self, goal_handle):
        result = BasicMotion.Result()
        result.success = True
        result.message = ''
        goal_handle.succeed()
        return result

    def _publish_pose(self) -> None:
        msg = PoseInfo()
        msg.stamp = self.get_clock().now().to_msg()
        msg.robot_x = 0.0
        msg.robot_y = 0.0
        msg.robot_z = 0.0
        msg.robot_yaw = 0.0
        self._pose_pub.publish(msg)


def test_execute_reaches_a_real_basic_motion_server(node, clean, monkeypatch) -> None:
    def fake_execute(name, params):
        ok, _message = node._send_action_goal(
            BasicMotion.Goal.SET, [1.0, 0.0, 0.0, 0.0],
            timeout=3.0, quiet=True)
        return ok

    monkeypatch.setattr(node, '_execute_task', fake_execute)

    executor = MultiThreadedExecutor(num_threads=4)
    motion = _FakeBasicMotionServer()
    executor.add_node(motion)
    executor.add_node(node)
    client_node = Node('task_execute_e2e_client')
    executor.add_node(client_node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    try:
        # 等 fresh PoseInfo 到达（execute 前的 _sync_cmd_from_pose 需要）
        deadline = time.monotonic() + 10.0
        while not node._pose_buffer and time.monotonic() < deadline:
            time.sleep(0.01)
        assert node._pose_buffer, 'fake basic_motion 的 PoseInfo 没到'

        client = ActionClient(client_node, ExecuteSkill, '/task/execute')
        assert client.wait_for_server(timeout_sec=10.0)
        send_future = client.send_goal_async(
            _goal('setz', '{"z": 1.0}', timeout=0.0))
        assert _wait_done(send_future), 'goal response 超时'
        goal_handle = send_future.result()
        assert goal_handle.accepted is True

        result_future = goal_handle.get_result_async()
        assert _wait_done(result_future), (
            'result 超时：MultiThreadedExecutor 下 action 内阻塞等另一个 action '
            '的 result 死锁了')
        result = result_future.result().result
        assert result.success is True, result.message
        assert result.message == ''
    finally:
        executor.shutdown()
        motion.destroy_node()
        client_node.destroy_node()
        spin_thread.join(timeout=5.0)
