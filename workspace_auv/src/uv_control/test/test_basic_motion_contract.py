"""``uv_control`` test skeleton: the motion API's contract, without a robot.

``uv_control`` had **no tests at all** until this file, which is why a doc/code
drift (``STEP_Y`` 0.4 vs 0.2, ``STEP_PERIOD`` 0.2 vs 0.3) and a duplicated
``cmd_type`` name map could sit unnoticed.  These tests are deliberately
**offline**: they cover the pure logic that the action server is built from, so
they run in a plain pytest without a simulator, a robot, or an executor.

What is pinned here, and why each one has a plausible wrong version:

* **``cmd_type`` names are derived, not hand-written.**  Three copies of the
  int -> name map existed (``basic_motion``, ``uv_task/task_runner``, the docs).
  A new command used to log ``UNKNOWN(7)`` until someone remembered all three.
* **the ``axes`` fusion rule.**  ``axes="x"`` means "x takes the new value, the
  other axes keep the *previous target*" -- not the current pose, and not zero.
  This is the single most surprising documented behaviour of the action, and it
  was copy-pasted three times in the dispatch before being extracted.
* **the step constants match their documentation** (``basic_motion_action.md``),
  which is the drift this skeleton would have caught.
"""

from __future__ import annotations

import importlib.util
import math
import re
import threading
import time
from pathlib import Path

import pytest
import rclpy

from zit6_interfaces.msg import ZitOdom, ZitStatus
from zit6_interfaces.srv import SetOrigin
from concurrent.futures import Future

from uv_msgs.action import BasicMotion

PACKAGE_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = PACKAGE_ROOT.parents[2]
BASIC_MOTION_PY = PACKAGE_ROOT / "uv_control" / "basic_motion.py"
TASK_RUNNER_PY = (REPO_ROOT / "workspace_auv" / "src" / "uv_task" / "uv_task"
                  / "task_runner.py")
ACTION_DOC = PACKAGE_ROOT.parent.parent / "docs" / "basic_motion_action.md"


def _load_basic_motion():
    """Import ``basic_motion`` as a module (needs rclpy + the message package)."""
    from uv_control import basic_motion

    return basic_motion


# --------------------------------------------------------------------------- #
# cmd_type names come from the action definition
# --------------------------------------------------------------------------- #
def test_cmd_type_names_are_derived_from_the_action_definition() -> None:
    mapping = _load_basic_motion().cmd_type_names()

    assert mapping == {
        1: "WMOVE", 2: "BMOVE", 3: "SET", 4: "WTRAVEL", 5: "BTRAVEL", 6: "START",
        7: "WVELOCITY", 8: "BVELOCITY", 9: "WFORCE", 10: "BFORCE", 11: "STAY",
    }, mapping
    # The derived map must agree with the constants the action actually exports,
    # i.e. it cannot silently drift from BasicMotion.action.
    for value, name in mapping.items():
        assert getattr(BasicMotion.Goal, name) == value


def test_task_runner_derives_the_same_mapping() -> None:
    """``uv_task`` cannot import ``uv_control``; both must derive, and agree.

    They are sibling packages (``docs/architecture/node_dependency.md``), so the
    mapping cannot be shared as a constant.  Deriving it from the generated
    ``BasicMotion.Goal`` in both places is what makes that safe -- this test
    pins that the two derivations cannot diverge.
    """
    text = TASK_RUNNER_PY.read_text(encoding="utf-8")
    assert "_cmd_type_names" in text, (
        "task_runner.py must derive the cmd_type names, not hard-code them"
    )
    # The hand-written map (the thing that used to drift) must be gone.
    assert not re.search(r"type_names\s*=\s*\{\s*1\s*:", text), (
        "a hand-written cmd_type name map is back in task_runner.py; derive it "
        "from BasicMotion.Goal instead (see basic_motion.cmd_type_names)"
    )


# --------------------------------------------------------------------------- #
# axes fusion
# --------------------------------------------------------------------------- #
@pytest.mark.parametrize("axes,value,previous,expected", [
    # empty = all axes (documented default)
    ("", (5.0, 6.0, 7.0, 8.0), (1.0, 2.0, 3.0, 4.0), (5.0, 6.0, 7.0, 8.0)),
    # only the listed axes move; the rest keep the PREVIOUS TARGET
    ("x", (5.0, 6.0, 7.0, 8.0), (1.0, 2.0, 3.0, 4.0), (5.0, 2.0, 3.0, 4.0)),
    ("y", (5.0, 6.0, 7.0, 8.0), (1.0, 2.0, 3.0, 4.0), (1.0, 6.0, 3.0, 4.0)),
    ("z", (5.0, 6.0, 7.0, 8.0), (1.0, 2.0, 3.0, 4.0), (1.0, 2.0, 7.0, 4.0)),
    ("rz", (5.0, 6.0, 7.0, 8.0), (1.0, 2.0, 3.0, 4.0), (1.0, 2.0, 3.0, 8.0)),
    ("xy", (5.0, 6.0, 7.0, 8.0), (1.0, 2.0, 3.0, 4.0), (5.0, 6.0, 3.0, 4.0)),
    ("xyz", (5.0, 6.0, 7.0, 8.0), (1.0, 2.0, 3.0, 4.0), (5.0, 6.0, 7.0, 4.0)),
    ("xyrz", (5.0, 6.0, 7.0, 8.0), (1.0, 2.0, 3.0, 4.0), (5.0, 6.0, 3.0, 8.0)),
])
def test_axes_fusion_keeps_unlisted_axes_at_the_previous_target(
    axes, value, previous, expected
) -> None:
    assert _load_basic_motion().fuse_target_axes(axes, value, previous) == expected


def test_axes_rz_does_not_also_move_z() -> None:
    """``"rz"`` contains a ``z``: without the strip, yaw would drag depth along."""
    out = _load_basic_motion().fuse_target_axes(
        "rz", (0.0, 0.0, 99.0, 8.0), (1.0, 2.0, 3.0, 4.0))
    assert out[2] == 3.0, f"axes='rz' must not change z, got {out}"
    assert out[3] == 8.0


# --------------------------------------------------------------------------- #
# The documented step constants match the code (regression for the doc drift)
# --------------------------------------------------------------------------- #
def test_step_constants_match_the_action_document() -> None:
    """The drift found 2026-10-12: doc said 0.2/0.3, code had 0.4/0.2."""
    module = _load_basic_motion()
    doc = ACTION_DOC.read_text(encoding="utf-8")

    def documented(name: str) -> float:
        match = re.search(rf"\|\s*{name}\s*\|\s*([0-9.]+)", doc)
        assert match, f"{name} is not documented in {ACTION_DOC.name}"
        return float(match.group(1))

    assert module.STEP_X == pytest.approx(documented("STEP_X"))
    assert module.STEP_Y == pytest.approx(documented("STEP_Y"))
    assert module.STEP_PERIOD == pytest.approx(documented("STEP_PERIOD"))
    assert module.LATERAL_LAMBDA == pytest.approx(documented("LATERAL_LAMBDA"))


# --------------------------------------------------------------------------- #
# Command serialisation and preemption (bug found 2026-10-12)
# --------------------------------------------------------------------------- #
@pytest.fixture(scope="module")
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


class _Recorder:
    """Stand-in for the setpoint publisher."""

    def __init__(self) -> None:
        self.messages: list = []

    def publish(self, msg) -> None:
        self.messages.append(msg)


class _FakeGoalHandle:
    """Minimal stand-in for an rclpy ServerGoalHandle (no action server needed)."""

    def __init__(self, goal) -> None:
        self.request = goal
        self.is_cancel_requested = False
        self.succeeded = False
        self.aborted = False
        self.canceled_flag = False
        self.feedbacks: list = []
        self.result = None          # execute_callback 的返回值（新字段测试用）

    def succeed(self) -> None:
        self.succeeded = True

    def abort(self) -> None:
        self.aborted = True

    def canceled(self) -> None:
        self.canceled_flag = True

    def publish_feedback(self, feedback) -> None:
        self.feedbacks.append(feedback)


def _set_goal(target, timeout: float = 60.0):
    goal = BasicMotion.Goal()
    goal.cmd_type = BasicMotion.Goal.SET
    goal.target = list(target)
    goal.timeout = float(timeout)
    return goal


def _wait_until(predicate, timeout: float = 2.0, tick: float = 0.02) -> bool:
    import time as _time

    deadline = _time.monotonic() + timeout
    while _time.monotonic() < deadline:
        if predicate():
            return True
        _time.sleep(tick)
    return predicate()


def _node():
    from uv_control.basic_motion import BasicMotionNode

    node = BasicMotionNode()
    node.pub_setpoint = _Recorder()
    node._origin_client = _OriginClient(node)
    return node


class _OriginClient:
    """Loopback service double. Test the real START handshake without DDS."""
    def __init__(self, node):
        self.node = node

    def wait_for_service(self, timeout_sec):
        return True

    def call_async(self, request):
        n = self.node
        generation = n._sample[0] + 1
        p = n.pose
        reply = SetOrigin.Response(success=True, origin_generation=generation,
            origin_nav=[float(p.x), float(p.y), float(p.z), 0., 0., math.radians(p.rz)])
        n._odom_cb(ZitOdom(nav_valid=True, origin_initialized=True, origin_generation=generation))
        future = Future()
        future.set_result(reply)
        return future


def _start(node):
    p = node.pose
    _fake_pos_cb(node, float(p.x), float(p.y), float(p.z), p.rz)
    assert node.start()
    node._status_cb(ZitStatus(is_armed=True))


def test_new_goal_bumps_the_generation(ros_context) -> None:
    """Preemption is driven by a monotonic generation, not a boolean.

    A boolean flag loses the preemption when three commands meet (A running,
    B and C arriving: B clears the flag on taking the lock and C's request is
    gone, so C can only queue behind B).  The generation is what makes the
    *newest* goal win.
    """
    node = _node()
    try:
        assert node._goal_generation == 0
        node._action_goal_cb(BasicMotion.Goal())
        first = node._goal_generation
        node._action_goal_cb(BasicMotion.Goal())
        assert node._goal_generation == first + 1
    finally:
        node.destroy_node()


def test_running_command_is_interrupted_when_a_newer_goal_arrives(ros_context) -> None:
    node = _node()
    try:
        node._my_generation = node._goal_generation          # 我是当前这一代
        assert node._is_interrupted() is False, (
            "a command must not treat its own generation as an interruption"
        )
        node._action_goal_cb(BasicMotion.Goal())             # 来了更新的 goal
        assert node._is_interrupted() is True, (
            "a newer goal must mark the running command as interrupted"
        )
    finally:
        node.destroy_node()


def test_no_active_command_is_never_interrupted(ros_context) -> None:
    """``_my_generation is None`` means nothing is executing."""
    node = _node()
    try:
        node._action_goal_cb(BasicMotion.Goal())
        assert node._is_interrupted() is False
    finally:
        node.destroy_node()


def test_execute_holds_the_exec_lock_for_the_whole_command(ros_context) -> None:
    """``_exec_lock`` must be held *by execute_callback*, not merely to exist.

    Regression for the observed bug: two goals executed concurrently, so both
    wrote ``/zit6/cmd/setpoint`` and ``_action_goal_handle`` was clobbered.  The
    lock is what removes the second writer, so an idle lock that nothing takes
    would not fix anything.
    """
    node = _node()
    try:
        assert node._exec_lock.acquire(blocking=False) is True, "lock must be free at rest"
        node._exec_lock.release()

        _start(node)
        handle = _FakeGoalHandle(_set_goal((10.0, 0.0, 0.0, 0.0), timeout=5.0))
        worker = threading.Thread(
            target=lambda: node._action_execute_cb(handle), daemon=True)
        worker.start()
        try:
            assert _wait_until(lambda: node._exec_lock.acquire(blocking=False) is False,
                               timeout=2.0), (
                "execute_callback did not take _exec_lock, so a second goal could "
                "run concurrently and write the setpoint topic"
            )
        finally:
            node._action_goal_cb(BasicMotion.Goal())   # 打断它，别等 5 s
            worker.join(timeout=5.0)
            assert not worker.is_alive()
        # 命令退出后锁必须释放
        assert node._exec_lock.acquire(blocking=False) is True
        node._exec_lock.release()
    finally:
        node.destroy_node()


def test_interrupted_command_settles_on_a_position_hold(ros_context) -> None:
    """End-to-end: interrupt a running command, the last setpoint is a hold.

    Requirement: "when an action is interrupted it should use position".  Not
    merely "stop writing" -- dropping a command would leave the MCU still
    executing whatever it was last told (fatal for velocity/force in phase 4).
    The interrupted command must leave a position setpoint at the current pose.
    """
    from uv_control.coordinate import Coordinate

    node = _node()
    try:
        _start(node)
        # 位姿钉死不动 => SET 永远到不了，命令会一直等到被打断
        node.pose = Coordinate(x=1.5, y=-2.5, z=3.25, rz=42.0)

        handle = _FakeGoalHandle(_set_goal((10.0, 0.0, 0.0, 0.0), timeout=8.0))
        worker = threading.Thread(
            target=lambda: _run_execute(node, handle), daemon=True)
        worker.start()
        # 等命令真的发出第一条目标
        assert _wait_until(lambda: len(node.pub_setpoint.messages) >= 1), (
            "the command never wrote a setpoint"
        )
        first = node.pub_setpoint.messages[0]
        assert node._target.x == pytest.approx(10.0, abs=1e-6), (
            "the first setpoint should be the commanded target"
        )

        # 抢占：新一代 goal 到来
        node._action_goal_cb(BasicMotion.Goal())
        worker.join(timeout=6.0)
        assert not worker.is_alive(), "the command did not yield to the newer goal"

        # 收尾必须是一条 position setpoint，目标 = 当前位姿
        assert len(node.pub_setpoint.messages) >= 2, (
            "the interrupted command published no hold setpoint"
        )
        hold = node.pub_setpoint.messages[-1]
        assert hold.control_key == 0, "the hold must be a position setpoint"
        assert hold.type_mask == 0, "the hold must command every axis"
        assert node._target.x == pytest.approx(1.5, abs=1e-6)
        assert node._target.y == pytest.approx(-2.5, abs=1e-6)
        assert node._target.z == pytest.approx(3.25, abs=1e-6)
        assert node._target.rz == pytest.approx(42.0, abs=1e-6)

        assert handle.aborted is True, "a superseded goal must abort, not succeed"
        assert handle.result is not None, "execute_callback 没有返回 Result"
        assert handle.result.code == BasicMotion.Result.SUPERSEDED, (
            "被抢占的 Result.code 必须是 SUPERSEDED")
        assert handle.result.message == "superseded"
        assert first is not hold
    finally:
        node.destroy_node()


def test_cancel_also_settles_on_a_hold(ros_context) -> None:
    """An explicit ``cancel_goal`` takes the same path as preemption."""
    from uv_control.coordinate import Coordinate

    node = _node()
    try:
        _start(node)
        node.pose = Coordinate(x=0.5, y=0.5, z=1.0, rz=10.0)

        handle = _FakeGoalHandle(_set_goal((10.0, 0.0, 0.0, 0.0), timeout=8.0))
        worker = threading.Thread(
            target=lambda: _run_execute(node, handle), daemon=True)
        worker.start()
        assert _wait_until(lambda: len(node.pub_setpoint.messages) >= 1)
        handle.is_cancel_requested = True
        worker.join(timeout=6.0)
        assert not worker.is_alive()
        assert len(node.pub_setpoint.messages) >= 2, "cancel published no hold"
        assert node._target.x == pytest.approx(0.5, abs=1e-6)
        assert handle.canceled_flag is True
        assert handle.result.code == BasicMotion.Result.CANCELLED, (
            "显式 cancel 的 Result.code 必须是 CANCELLED")
        assert handle.result.message == "cancelled"
    finally:
        node.destroy_node()


def test_hold_is_the_shared_primitive_for_stay_and_interrupts() -> None:
    """One implementation, so STAY (phase 3) and interrupts cannot diverge."""
    text = BASIC_MOTION_PY.read_text(encoding="utf-8")
    assert text.count("def _hold_current_position") == 1
    assert "_hold_current_position()" in text, "the interrupt path must call it"


# --------------------------------------------------------------------------- #
# 速度 / 推力 / STAY / duration（第 3、4 期）
# --------------------------------------------------------------------------- #
def _goal(cmd_type, target, *, axes="", timeout=0.0, duration=0.0,
          hold_on_timeout=False):
    goal = BasicMotion.Goal()
    goal.cmd_type = cmd_type
    goal.axes = axes
    goal.target = list(target)
    goal.timeout = float(timeout)
    goal.duration = float(duration)
    goal.hold_on_timeout = bool(hold_on_timeout)
    return goal


def _run_execute(node, handle):
    """跑一次 execute_callback 并把 Result 存到 handle.result 上。"""
    handle.result = node._action_execute_cb(handle)


def _run_to_completion(node, goal, timeout_s=8.0):
    """在后台线程跑一条命令，返回 (node, goal_handle)。

    ``goal_handle.result`` 是 execute_callback 的返回值（结构化 Result），
    ``goal_handle.succeeded/aborted/canceled_flag`` 是终态。
    """
    handle = _FakeGoalHandle(goal)
    worker = threading.Thread(
        target=lambda: _run_execute(node, handle), daemon=True)
    worker.start()
    worker.join(timeout=timeout_s)
    assert not worker.is_alive(), "命令没有在预期时间内结束"
    return node, handle


@pytest.mark.parametrize("cmd_type,control_key", [
    ("WVELOCITY", 0x01), ("BVELOCITY", 0x11),
    ("WFORCE", 0x02), ("BFORCE", 0x12),
])
def test_velocity_and_force_use_the_right_control_key(ros_context, cmd_type, control_key) -> None:
    """control_key 的 frame 位必须真的发出去 —— 那是世界系/机体系的唯一表达。

    B21 之前仿真忽略这个位，世界系命令会退化成机体系；即使仿真已修好，这里
    发错位就等于选错坐标系。
    """
    from uv_control.coordinate import Coordinate

    node = _node()
    try:
        _start(node)
        node.pose = Coordinate(x=0.0, y=0.0, z=1.0, rz=0.0)
        goal = _goal(getattr(BasicMotion.Goal, cmd_type),
                     (0.3, -0.2, 0.1, 0.15 if 'FORCE' in cmd_type else 15.0), duration=0.3)
        _run_to_completion(node, goal)
        sent = [m for m in node.pub_setpoint.messages
                if (m.control_key & 0x03) in (1, 2)]
        assert sent, f"{cmd_type} 没发出任何速度/推力 setpoint"
        assert sent[0].control_key == control_key, (
            f"{cmd_type} 应发 control_key={control_key:#04x}，"
            f"实际 {sent[0].control_key:#04x}")
    finally:
        node.destroy_node()


def test_stay_latches_at_the_current_pose_and_returns_at_once(ros_context) -> None:
    """STAY 是纯 latch：设目标=当前位姿后立即返回，没有 duration。"""
    from uv_control.coordinate import Coordinate
    import time as _time

    node = _node()
    try:
        _start(node)
        node.pose = Coordinate(x=4.0, y=-1.5, z=2.75, rz=-30.0)
        start = _time.monotonic()
        _, handle = _run_to_completion(
            node, _goal(BasicMotion.Goal.STAY, (0.0, 0.0, 0.0, 0.0)))
        elapsed = _time.monotonic() - start
        assert elapsed < 1.0, "STAY 必须立即返回，不能阻塞"
        assert handle.succeeded is True
        msg = node.pub_setpoint.messages[-1]
        assert msg.control_key == 0, "STAY 必须用位置模式"
        assert node._target.x == pytest.approx(4.0, abs=1e-6)
        assert node._target.y == pytest.approx(-1.5, abs=1e-6)
        assert node._target.z == pytest.approx(2.75, abs=1e-6)
        assert node._target.rz == pytest.approx(-30.0, abs=1e-6)
    finally:
        node.destroy_node()


def test_effective_duration_precedence() -> None:
    """duration > timeout > DEFAULT_DURATION；速度命令**必须**有界。"""
    module = _load_basic_motion()
    node_fn = module.BasicMotionNode.effective_duration

    class _Stub:
        pass

    stub = _Stub()
    assert node_fn(stub, 3.0, 99.0) == pytest.approx(3.0), "duration 优先"
    assert node_fn(stub, 0.0, 7.5) == pytest.approx(7.5), "无 duration 时回退 timeout"
    assert node_fn(stub, 0.0, 0.0) == pytest.approx(module.DEFAULT_DURATION)
    assert node_fn(stub, -1.0, -1.0) == pytest.approx(module.DEFAULT_DURATION)


def test_velocity_command_ends_with_a_position_hold(ros_context) -> None:
    """速度命令**正常到期**也必须收尾。

    否则 MCU 会一直执行最后一条速度目标 —— "命令结束了但船还在走"。
    """
    from uv_control.coordinate import Coordinate

    node = _node()
    try:
        _start(node)
        node.pose = Coordinate(x=1.0, y=2.0, z=3.0, rz=45.0)
        goal = _goal(BasicMotion.Goal.BVELOCITY, (0.5, 0.0, 0.0, 0.0),
                     duration=0.3)
        _, handle = _run_to_completion(node, goal)
        assert handle.succeeded is True
        assert handle.result.code == BasicMotion.Result.OK
        assert handle.result.message == "duration elapsed"
        # 第一条是速度，最后一条必须变成位置保持
        assert (node.pub_setpoint.messages[0].control_key & 0x03) == 1
        last = node.pub_setpoint.messages[-1]
        assert last.control_key == 0, "速度命令到期后必须收尾为位置保持"
        assert node._target.x == pytest.approx(1.0, abs=1e-6)
        assert node._target.z == pytest.approx(3.0, abs=1e-6)
    finally:
        node.destroy_node()


def test_velocity_axes_fusion_reuses_the_previous_velocity_target(ros_context) -> None:
    """D10=A：`axes` 沿用**上一条速度**目标（不是位置目标，也不清零）。"""
    from uv_control.coordinate import Coordinate

    node = _node()
    try:
        _start(node)
        node.pose = Coordinate(x=0.0, y=0.0, z=1.0, rz=0.0)
        _run_to_completion(node, _goal(
            BasicMotion.Goal.BVELOCITY, (0.5, 0.2, 0.0, 10.0), duration=0.2))
        assert node._velocity_target == {
            'x': pytest.approx(0.5), 'y': pytest.approx(0.2),
            'z': pytest.approx(0.0), 'rz': pytest.approx(10.0)}

        _run_to_completion(node, _goal(
            BasicMotion.Goal.BVELOCITY, (0.3, 0.0, 0.0, 0.0),
            axes="x", duration=0.2))
        assert node._velocity_target['x'] == pytest.approx(0.3), "x 应更新"
        assert node._velocity_target['y'] == pytest.approx(0.2), "y 应沿用"
        assert node._velocity_target['rz'] == pytest.approx(10.0), "rz 应沿用"
    finally:
        node.destroy_node()


def test_duration_on_a_position_command_is_ignored_not_silently_dropped(ros_context) -> None:
    """位置类传 duration 要告警（不能静默忽略一个用户以为生效的参数）。"""
    from uv_control.coordinate import Coordinate

    node = _node()
    try:
        _start(node)
        node.pose = Coordinate(x=0.0, y=0.0, z=0.0, rz=0.0)
        warnings = []
        node.get_logger().warning = lambda msg: warnings.append(str(msg))
        # 目标=当前位姿 => 立即到位，不会真等
        _run_to_completion(node, _goal(
            BasicMotion.Goal.SET, (0.0, 0.0, 0.0, 0.0),
            timeout=2.0, duration=5.0))
        assert any("duration" in w and "忽略" in w for w in warnings), (
            f"位置类传 duration 应该告警，实际 warnings={warnings}")
    finally:
        node.destroy_node()


def test_emergency_stop_sends_zero_body_force(ros_context) -> None:
    """退出收尾：推力归零必须用机体系推力的 control_key 且全 0。"""
    node = _node()
    try:
        node.emergency_stop()
        assert node.pub_setpoint.messages, "急停没有发出任何 setpoint"
        for msg in node.pub_setpoint.messages:
            assert msg.control_key == 0x12, (
                f"急停应为机体系推力 0x12，实际 {msg.control_key:#04x}")
            assert (msg.x, msg.y, msg.z, msg.yaw) == (0.0, 0.0, 0.0, 0.0)
    finally:
        node.destroy_node()


def test_main_registers_a_sigterm_handler() -> None:
    """`kill`(SIGTERM) 不会让 spin() 抛 KeyboardInterrupt，必须自己转换。

    否则 `ros2 launch` 的某些收尾路径会直接杀掉进程，推力归零来不及发。
    """
    text = BASIC_MOTION_PY.read_text(encoding="utf-8")
    assert "signal.SIGTERM" in text, "main() 没有处理 SIGTERM"
    assert "node.emergency_stop()" in text, "退出路径没有收尾"


def test_feedback_contains_the_new_fields(ros_context) -> None:
    """反馈必须带 velocity_current / velocity_target / control_level。"""
    node = _node()
    try:
        from uv_control.coordinate import Coordinate
        _start(node)
        node.pose = Coordinate(x=0.0, y=0.0, z=0.0, rz=0.0)
        node.vel_body = {'x': 0.4, 'y': -0.1, 'z': 0.05,
                         'rx': 0.0, 'ry': 0.0, 'rz': math.pi / 6.0}   # rad/s
        node._velocity_target = {'x': 0.4, 'y': -0.1, 'z': 0.05, 'rz': 30.0}
        node._action_continuous = True
        handle = _FakeGoalHandle(_goal(BasicMotion.Goal.BVELOCITY,
                                       (0.4, -0.1, 0.05, 30.0), duration=0.2))
        node._action_goal_handle = handle
        node._action_target = None

        node._action_feedback_cb()

        assert handle.feedbacks, "没有发出反馈"
        fb = handle.feedbacks[-1]
        assert fb.distance_remaining == pytest.approx(0.0), (
            "速度命令没有位置目标，distance_remaining 应为 0")
        assert list(fb.velocity_target) == pytest.approx([0.4, -0.1, 0.05, 30.0])
        # rad/s -> 度/秒：π/6 rad/s = 30 °/s
        assert list(fb.velocity_current) == pytest.approx(
            [0.4, -0.1, 0.05, 30.0], abs=1e-6)
        assert fb.control_level == int(getattr(node.status, 'control_level', 0))
    finally:
        node.destroy_node()


def test_request_shutdown_makes_a_running_command_yield(ros_context) -> None:
    """退出前必须能打断正在执行的命令，否则进程要等它跑满 duration。

    实测（2026-10-12）：带一条 60 s 速度命令时，收到 SIGINT 后 15 s 进程仍未退出，
    最后被 SIGKILL —— 因为 `executor.shutdown()` 会等回调返回。`request_shutdown()`
    把代号 +1 让命令立刻让位。
    """
    from uv_control.coordinate import Coordinate

    node = _node()
    try:
        _start(node)
        node.pose = Coordinate(x=0.0, y=0.0, z=1.0, rz=0.0)
        handle = _FakeGoalHandle(_goal(
            BasicMotion.Goal.BVELOCITY, (0.5, 0.0, 0.0, 0.0), duration=60.0))
        worker = threading.Thread(
            target=lambda: node._action_execute_cb(handle), daemon=True)
        worker.start()
        assert _wait_until(lambda: len(node.pub_setpoint.messages) >= 1)

        import time as _time
        start = _time.monotonic()
        assert node.request_shutdown(timeout=5.0) is True, (
            "request_shutdown 没能让正在执行的长命令让位")
        worker.join(timeout=5.0)
        elapsed = _time.monotonic() - start
        assert not worker.is_alive(), "命令没有退出"
        assert elapsed < 3.0, f"让位太慢（{elapsed:.2f}s）"
        # 命令必须是被打断收尾的，不是"自己跑完了"
        assert handle.succeeded is False
        assert node._target is not None, "打断应留下一条位置保持"
    finally:
        node.destroy_node()


def test_request_shutdown_is_harmless_with_nothing_running(ros_context) -> None:
    node = _node()
    try:
        assert node.request_shutdown(timeout=1.0) is True
    finally:
        node.destroy_node()


def test_shutdown_path_interrupts_before_zeroing_thrust() -> None:
    """顺序必须是「先打断命令 → 再推力归零」。

    反过来的话，被打断的命令会在推力归零**之后**再发一条位置保持，把收尾覆盖掉。
    """
    text = BASIC_MOTION_PY.read_text(encoding="utf-8")
    main_body = text[text.index("def main("):]
    # 用带 `node.` 前缀的调用形式定位，避免匹配到注释里提到的 `emergency_stop()`
    interrupt_at = main_body.index("node.request_shutdown()")
    zero_at = main_body.index("node.emergency_stop()")
    assert interrupt_at < zero_at, (
        "main() 里必须先 node.request_shutdown() 再 node.emergency_stop()"
    )


# --------------------------------------------------------------------------- #
# odom 原点必须是 START 的**完整 4-DOF 位姿**（含 z）
# --------------------------------------------------------------------------- #
# 为什么这组测试单独写：上面所有 hold/STAY 测试都在 `origin = (0,0,0)` 下跑，
# 而原点为零时 map 系与 odom 系**数值相同**，于是 `set_map` 与 `set_world`
# 无法区分 —— 2026-10-12 正是因此漏掉了 `_hold_current_position` 用错出口的 bug
# （实测原点在 map(5.5,-9.5) 时，hold 打到偏 ~11 m 的位置）。
# 修法就是**先把原点挪开**，让两个坐标系数值不同。

def test_hold_uses_odom_not_map_when_the_origin_is_offset(ros_context) -> None:
    """原点非零时，`_hold_current_position` 必须按 odom 解释 `self.pose`。

    用 `set_map` 会把 odom 值当 map 再偏移一次，hold 落到错误位置。
    """
    from uv_control.coordinate import Coordinate

    node = _node()
    try:
        # START 在一个远离原点的位置 → origin 非零
        node.pose = Coordinate(x=5.5, y=-9.5, z=0.0, rz=10.0)
        _start(node)
        # 然后艇移动到另一个 odom 位姿
        node.pose = Coordinate(x=1.5, y=-2.5, z=3.25, rz=42.0)

        node._hold_current_position()

        # _target 是 odom：必须**等于**当前 odom 位姿
        assert node._target.x == pytest.approx(1.5, abs=1e-6), (
            "hold 的 odom 目标被 map 偏移污染了（用了 set_map？）")
        assert node._target.y == pytest.approx(-2.5, abs=1e-6)
        assert node._target.z == pytest.approx(3.25, abs=1e-6)
        assert node._target.rz == pytest.approx(42.0, abs=1e-6)

        # 新固件接收 odom 目标，禁止重复叠加原点。
        msg = node.pub_setpoint.messages[-1]
        assert msg.control_key == 0
        exp = node.pose
        assert msg.x == pytest.approx(exp.x, abs=1e-5)
        assert msg.y == pytest.approx(exp.y, abs=1e-5)
        assert msg.z == pytest.approx(exp.z, abs=1e-5)
    finally:
        node.destroy_node()


def test_start_takes_the_full_4dof_origin_including_depth(ros_context) -> None:
    """`start()` 的原点必须含 z —— 否则原点自身的定义就不完整。

    旧实现把 `_origin.z` 写死 0.0，却在 `start()` 里把 `self.pose.z` 清零：
    下一个 `_pos_cb` 又按"绝对深度"覆盖它，那一帧自相矛盾。取完整 4-DOF 后
    `map_z - origin_z == 0` 恰好成立，清零才是对的。
    """
    from uv_control.coordinate import Coordinate

    node = _node()
    try:
        node.pose = Coordinate(x=5.5, y=-9.5, z=6.89, rz=10.0)
        _start(node)

        assert node._origin is not None
        assert node._origin.z == pytest.approx(6.89, abs=1e-6), (
            "原点 z 没取当前深度（还写死 0.0？）")
        assert node._origin.x == pytest.approx(5.5)
        assert node._origin.y == pytest.approx(-9.5)
        assert node._origin.rz == pytest.approx(10.0)
        # rpy 之外的姿态不参与原点（控制栈是 4-DOF）
        assert node._origin.rx == pytest.approx(0.0)
        assert node._origin.ry == pytest.approx(0.0)
    finally:
        node.destroy_node()


def test_set_z_is_relative_to_the_start_depth(ros_context) -> None:
    """`SET z` 是**相对 START 深度**：map_z = origin_z + target_z。

    这条是 2026-10-12 的语义翻转点，实测：START 在 map z=6.89 → origin_z=6.90,
    `SET(z=1)` 到达 map z=7.79（继续下潜），而非上浮到 1 m。
    """
    from uv_control.coordinate import Coordinate

    node = _node()
    try:
        node.pose = Coordinate(x=0.0, y=0.0, z=6.89, rz=0.0)
        _start(node)
        # 线上的位置目标已是 odom，不能重复加 START 深度
        node.set_world(0.0, 0.0, 1.0, 0.0)
        msg = node.pub_setpoint.messages[-1]
        assert msg.z == pytest.approx(1.0, abs=1e-6), (
            "SET z 不是相对 START 深度 —— 语义又变回去了？")
    finally:
        node.destroy_node()


# --------------------------------------------------------------------------- #
# MVP（2026-10-20）：结构化 Result / timeout 参数 / hold_on_timeout / 心跳 / 收船服务
# 接口契约：docs/agent/mvp_interfaces.md §2；安全设计：docs/agent/auv_agent_plan.md §9
# --------------------------------------------------------------------------- #
def _trigger_pair():
    """(std_srvs/Trigger.Request(), Response()) —— 服务回调是纯函数式可直调。"""
    from std_srvs.srv import Trigger

    return Trigger.Request(), Trigger.Response()


def test_timeout_parameters_default_and_clamp(ros_context) -> None:
    """``default_timeout_s``/``max_timeout_s`` 参数 + clamp 规则必须与契约一致。

    契约：``生效值 = clamp(请求>0 ? 请求 : 默认, 1.0, max)``。以前是硬编码
    60 s、无上限 —— LLM/任务传 ``timeout=1e9`` 会把一条超时命令变成永远不超时。
    """
    module = _load_basic_motion()
    node = _node()
    try:
        assert node.default_timeout_s == pytest.approx(module.DEFAULT_TIMEOUT_S)
        assert node.max_timeout_s == pytest.approx(module.MAX_TIMEOUT_S)
        assert node.get_parameter('default_timeout_s').value == pytest.approx(60.0)
        assert node.get_parameter('max_timeout_s').value == pytest.approx(180.0)

        assert node.effective_timeout(0.0) == pytest.approx(60.0)
        assert node.effective_timeout(-5.0) == pytest.approx(60.0)
        assert node.effective_timeout(30.0) == pytest.approx(30.0)
        assert node.effective_timeout(0.2) == pytest.approx(1.0), "下限 1.0 s"
        assert node.effective_timeout(1e9) == pytest.approx(180.0), "上限 180 s"
        # 纯函数版（模块级）与节点版必须一致
        assert module.effective_timeout(0.0, 60.0, 180.0) == pytest.approx(60.0)
        assert module.effective_timeout(1e9, 60.0, 180.0) == pytest.approx(180.0)
    finally:
        node.destroy_node()


def test_estimate_eta_helper() -> None:
    """eta = 剩余距离 / 实测合速度；速度 < 0.01 m/s 或未知给 -1。"""
    module = _load_basic_motion()
    assert module.estimate_eta_s(2.0, 0.5) == pytest.approx(4.0)
    assert module.estimate_eta_s(0.0, 0.5) == pytest.approx(0.0)
    assert module.estimate_eta_s(2.0, 0.01) == pytest.approx(200.0)
    assert module.estimate_eta_s(2.0, 0.009) == -1.0
    assert module.estimate_eta_s(2.0, 0.0) == -1.0
    assert module.estimate_eta_s(-1.0, 0.5) == -1.0


def test_result_code_ok_on_success_and_final_pose(ros_context) -> None:
    """成功路径：code=OK、message 空、final_pose=结束瞬间的 odom 位姿。"""
    from uv_control.coordinate import Coordinate

    node = _node()
    try:
        _start(node)
        node.pose = Coordinate(x=2.0, y=-1.0, z=0.5, rz=15.0)
        _, handle = _run_to_completion(
            node, _goal(BasicMotion.Goal.STAY, (0.0, 0.0, 0.0, 0.0)))
        result = handle.result
        assert result.success is True
        assert result.code == BasicMotion.Result.OK
        assert result.message == ""
        assert result.elapsed_s >= 0.0
        assert list(result.final_pose) == pytest.approx([2.0, -1.0, 0.5, 15.0])
    finally:
        node.destroy_node()


def test_result_code_not_ready_without_start(ros_context) -> None:
    """未 START：code=NOT_READY，final_pose 空（无法表达 odom）。"""
    node = _node()
    try:
        _, handle = _run_to_completion(node, _set_goal((1.0, 0.0, 0.0, 0.0)))
        result = handle.result
        assert result.success is False
        assert result.code == BasicMotion.Result.NOT_READY
        assert result.message == "odom origin not set, call start() first"
        assert list(result.final_pose) == [], (
            "原点未知时 final_pose 必须是空数组（不能拿 map 坐标冒充 odom）")
    finally:
        node.destroy_node()


def test_result_code_invalid_for_short_target_and_unknown_cmd(ros_context) -> None:
    """target < 4 与未知 cmd_type 都是 INVALID（结构性错误，不等运动）。"""
    node = _node()
    try:
        _start(node)
        _, handle = _run_to_completion(node, _set_goal((1.0, 2.0)))
        assert handle.result.code == BasicMotion.Result.INVALID
        assert "target needs 4 values" in handle.result.message

        _, handle = _run_to_completion(node, _goal(99, (0.0, 0.0, 0.0, 0.0)))
        assert handle.result.code == BasicMotion.Result.INVALID
        assert "unknown cmd_type" in handle.result.message
    finally:
        node.destroy_node()


def _timeout_goal(hold_on_timeout: bool):
    goal = _set_goal((10.0, 0.0, 0.0, 0.0), timeout=1.0)
    goal.hold_on_timeout = bool(hold_on_timeout)
    return goal


def test_timeout_default_keeps_legacy_behaviour(ros_context) -> None:
    """``hold_on_timeout=false``（默认）：超时 abort、**不停船**、message 沿用旧串。"""
    from uv_control.coordinate import Coordinate

    node = _node()
    try:
        _start(node)
        node.pose = Coordinate(x=1.0, y=2.0, z=3.0, rz=10.0)
        _, handle = _run_to_completion(node, _timeout_goal(False), timeout_s=6.0)
        result = handle.result
        assert result.success is False
        assert result.code == BasicMotion.Result.TIMEOUT
        assert result.message == "motion timeout", "旧 message 字符串必须保留"
        assert result.elapsed_s == pytest.approx(1.0, abs=0.5), (
            "elapsed_s 应覆盖整条命令（这里是 1 s 的 timeout）")
        assert list(result.final_pose) == pytest.approx([1.0, 2.0, 3.0, 10.0])
        assert len(node.pub_setpoint.messages) == 1, (
            "默认超时不得新增 hold 指令 —— 那是 task_runner 依赖的旧行为")
    finally:
        node.destroy_node()


def test_hold_on_timeout_holds_position_then_aborts(ros_context) -> None:
    """``hold_on_timeout=true``：超时先原地 hold 再 abort，code 仍是 TIMEOUT。"""
    from uv_control.coordinate import Coordinate

    node = _node()
    try:
        _start(node)
        node.pose = Coordinate(x=1.0, y=2.0, z=3.0, rz=10.0)
        _, handle = _run_to_completion(node, _timeout_goal(True), timeout_s=6.0)
        result = handle.result
        assert result.success is False
        assert result.code == BasicMotion.Result.TIMEOUT
        assert result.message == "motion timeout", "契约要求 message 保持兼容串"
        assert handle.aborted is True
        assert len(node.pub_setpoint.messages) >= 2, "超时后必须补一条 hold"
        hold = node.pub_setpoint.messages[-1]
        assert hold.control_key == 0, "hold 必须是位置 setpoint"
        assert hold.type_mask == 0
        assert node._target.x == pytest.approx(1.0, abs=1e-6)
        assert node._target.y == pytest.approx(2.0, abs=1e-6)
        assert node._target.z == pytest.approx(3.0, abs=1e-6)
        assert node._target.rz == pytest.approx(10.0, abs=1e-6)
    finally:
        node.destroy_node()


def test_heartbeat_publishes_incrementing_sequence(ros_context) -> None:
    """``/basic_motion/heartbeat``：10 Hz、std_msgs/UInt32、seq 自增。"""
    from std_msgs.msg import UInt32

    module = _load_basic_motion()
    node = _node()
    try:
        assert node.pub_heartbeat.topic_name == '/basic_motion/heartbeat'
        assert module.HEARTBEAT_PERIOD == pytest.approx(0.1), "契约是 10 Hz"
        node.pub_heartbeat = _Recorder()
        node._heartbeat_cb()
        node._heartbeat_cb()
        node._heartbeat_cb()
        messages = node.pub_heartbeat.messages
        assert [type(m) for m in messages] == [UInt32, UInt32, UInt32]
        assert [m.data for m in messages] == [1, 2, 3], "序号必须自增"
    finally:
        node.destroy_node()


def test_estop_service_latches_rejects_and_zeroes_thrust(ros_context) -> None:
    """/basic_motion/estop：锁存 + 推力归零 + 锁存期间 goal REJECT；幂等。"""
    from rclpy.action import GoalResponse

    node = _node()
    try:
        response = node._estop_srv_cb(*_trigger_pair())
        assert response.success is True
        assert node._estop_latched is True
        assert node.pub_setpoint.messages, "急停没有发出任何 setpoint"
        for msg in node.pub_setpoint.messages:
            assert msg.control_key == 0x12, "急停必须是机体系推力 0x12"
            assert (msg.x, msg.y, msg.z, msg.yaw) == (0.0, 0.0, 0.0, 0.0)

        # 锁存期间新 goal 必须被 REJECT
        assert node._action_goal_cb(
            _goal(BasicMotion.Goal.SET, (1.0, 0.0, 0.0, 0.0))) == GoalResponse.REJECT

        # 竞态兜底：goal 在 latch 之前已被 accept，execute 也不能动
        _start(node)
        _, handle = _run_to_completion(node, _set_goal((1.0, 0.0, 0.0, 0.0)))
        assert handle.aborted is True
        assert handle.result.code == BasicMotion.Result.REJECTED
        assert "estop" in handle.result.message

        # 幂等：再急停一次仍成功，且仍拒绝 goal
        response = node._estop_srv_cb(*_trigger_pair())
        assert response.success is True
        assert node._estop_latched is True

        # clear_estop：分两步构造参数（Python 里 * 展开两个位置参数）
        request, response = _trigger_pair()
        response = node._clear_estop_srv_cb(request, response)
        assert response.success is True
        assert node._estop_latched is False
        assert node._action_goal_cb(
            _goal(BasicMotion.Goal.STAY, (0.0, 0.0, 0.0, 0.0))) == GoalResponse.ACCEPT

        # 未锁存时再清一次也是成功的（幂等）
        request, response = _trigger_pair()
        assert node._clear_estop_srv_cb(request, response).success is True
    finally:
        node.destroy_node()


def test_hold_service_yields_the_running_goal_and_holds(ros_context) -> None:
    """/basic_motion/hold：让当前命令让位 → 发「目标=当前位姿」；幂等。"""
    from uv_control.coordinate import Coordinate

    node = _node()
    try:
        _start(node)
        node.pose = Coordinate(x=1.5, y=-2.5, z=3.25, rz=42.0)
        handle = _FakeGoalHandle(_set_goal((10.0, 0.0, 0.0, 0.0), timeout=30.0))
        worker = threading.Thread(
            target=lambda: _run_execute(node, handle), daemon=True)
        worker.start()
        assert _wait_until(lambda: len(node.pub_setpoint.messages) >= 1), (
            "命令没有发出第一条目标")

        started = time.monotonic()
        response = node._hold_srv_cb(*_trigger_pair())
        elapsed = time.monotonic() - started
        assert response.success is True
        worker.join(timeout=6.0)
        assert not worker.is_alive(), "hold 没有让长命令（30 s）让位"
        assert elapsed < 3.0, f"hold 太慢（{elapsed:.2f}s）"
        assert handle.result.code == BasicMotion.Result.SUPERSEDED

        hold = node.pub_setpoint.messages[-1]
        assert hold.control_key == 0, "hold 必须用位置模式"
        assert node._target.x == pytest.approx(1.5, abs=1e-6)
        assert node._target.y == pytest.approx(-2.5, abs=1e-6)
        assert node._target.z == pytest.approx(3.25, abs=1e-6)
        assert node._target.rz == pytest.approx(42.0, abs=1e-6)

        # 幂等：没有命令在跑时再调一次，仍成功且仍发一条 hold
        before = len(node.pub_setpoint.messages)
        assert node._hold_srv_cb(*_trigger_pair()).success is True
        assert len(node.pub_setpoint.messages) == before + 1
    finally:
        node.destroy_node()


def test_feedback_reports_elapsed_eta_and_fused_target(ros_context) -> None:
    """Feedback 追加字段：elapsed_s / eta_s / target_active（0.5 Hz 定时器）。"""
    from uv_control.coordinate import Coordinate

    node = _node()
    try:
        _start(node)
        node.pose = Coordinate(x=0.0, y=0.0, z=0.0, rz=0.0)
        node.vel_body = {'x': 0.5, 'y': 0.0, 'z': 0.0,
                         'rx': 0.0, 'ry': 0.0, 'rz': 0.0}
        node._action_target = {'x': 2.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0}
        node._action_continuous = False
        handle = _FakeGoalHandle(_goal(BasicMotion.Goal.SET, (2.0, 0.0, 0.0, 0.0)))
        node._action_goal_handle = handle
        node._action_start_time = time.monotonic() - 1.5

        node._action_feedback_cb()
        feedback = handle.feedbacks[-1]
        assert feedback.elapsed_s == pytest.approx(1.5, abs=0.2)
        assert feedback.distance_remaining == pytest.approx(2.0)
        assert feedback.eta_s == pytest.approx(4.0, rel=0.1), (
            "eta = 剩余距离 2.0 m / 实测合速度 0.5 m/s = 4 s")
        assert list(feedback.target_active) == pytest.approx([2.0, 0.0, 0.0, 0.0])

        # 实测速度太小 ⇒ eta 未知 -1（不是无穷大）
        node.vel_body = {'x': 0.0, 'y': 0.0, 'z': 0.0,
                         'rx': 0.0, 'ry': 0.0, 'rz': 0.0}
        node._action_feedback_cb()
        assert handle.feedbacks[-1].eta_s == -1.0

        # 速度命令没有位置目标 ⇒ eta 未知、target_active 空
        node._action_target = None
        node._action_continuous = True
        node._velocity_target = {'x': 0.3, 'y': 0.0, 'z': 0.0, 'rz': 0.0}
        node._action_feedback_cb()
        feedback = handle.feedbacks[-1]
        assert feedback.eta_s == -1.0
        assert list(feedback.target_active) == []
    finally:
        node.destroy_node()


def test_estop_interrupts_a_running_command_and_leaves_thrust_zero(ros_context) -> None:
    """estop 抢 generation 让在飞命令让位，**最后的 setpoint 必须是推力 0**。

    顺序陷阱：让位命令自己会发一条位置 hold（打断收尾），如果 estop 不等它
    收尾就发零推力，那条 hold 会反过来覆盖急停。所以 estop 必须先等
    ``_exec_lock`` 再发零推力。
    """
    from uv_control.coordinate import Coordinate

    node = _node()
    try:
        _start(node)
        node.pose = Coordinate(x=0.0, y=0.0, z=1.0, rz=0.0)
        handle = _FakeGoalHandle(_set_goal((100.0, 0.0, 0.0, 0.0), timeout=60.0))
        worker = threading.Thread(
            target=lambda: _run_execute(node, handle), daemon=True)
        worker.start()
        assert _wait_until(lambda: len(node.pub_setpoint.messages) >= 1)

        response = node._estop_srv_cb(*_trigger_pair())
        assert response.success is True
        worker.join(timeout=6.0)
        assert not worker.is_alive(), "estop 没有让在飞的长命令让位"
        assert handle.result.code == BasicMotion.Result.SUPERSEDED

        last = node.pub_setpoint.messages[-1]
        assert last.control_key == 0x12, (
            "estop 的推力归零必须是最后一条 setpoint（不能被让位 hold 覆盖）")
        assert (last.x, last.y, last.z, last.yaw) == (0.0, 0.0, 0.0, 0.0)
    finally:
        node.destroy_node()


def test_hold_is_ignored_while_estop_latched(ros_context) -> None:
    """锁存急停期间 hold 不得发位置 setpoint（否则重新接通位置环、抵消急停）。"""
    node = _node()
    try:
        _start(node)
        assert node._estop_srv_cb(*_trigger_pair()).success is True
        before = len(node.pub_setpoint.messages)

        response = node._hold_srv_cb(*_trigger_pair())
        assert response.success is True, "服务本身仍成功（幂等，系统已在更安全状态）"
        assert "estop" in response.message
        assert len(node.pub_setpoint.messages) == before, (
            "锁存急停期间 hold 不能发任何 setpoint")
    finally:
        node.destroy_node()


# --------------------------------------------------------------------------- #
# START must not pin the odom origin before the first valid pose (GPU finding)
# --------------------------------------------------------------------------- #
def _start_goal():
    goal = BasicMotion.Goal()
    goal.cmd_type = BasicMotion.Goal.START
    return goal


def _fake_pos_cb(node, x=5.5, y=-9.5, z=6.2, yaw_deg=0.0):
    node._odom_cb(ZitOdom(nav_valid=True, pose_odom=[x, y, z, 0., 0., math.radians(yaw_deg)]))


def test_action_start_rejected_before_first_pose(ros_context) -> None:
    """No /zit6/state/pos yet => START would pin origin to (0,0,0). Refuse."""
    node = _node()
    try:
        handle = _FakeGoalHandle(_start_goal())
        _run_execute(node, handle)

        assert handle.result.success is False
        assert handle.result.code == BasicMotion.Result.NOT_READY
        assert "no pose received" in handle.result.message
        assert handle.aborted is True
        assert node._origin is None
    finally:
        node.destroy_node()


def test_action_start_succeeds_after_first_pose(ros_context) -> None:
    node = _node()
    try:
        _fake_pos_cb(node, x=5.5, y=-9.5, z=6.2)
        assert node._pose_received is True

        handle = _FakeGoalHandle(_start_goal())
        _run_execute(node, handle)

        assert handle.result.success is True
        assert handle.result.code == BasicMotion.Result.OK
        assert node._origin is not None
        assert node._origin.x == pytest.approx(5.5)
        assert node._origin.z == pytest.approx(6.2)
        # 原点建立后，odom pose 应为 0（而不是继续用 map 坐标）
        assert node.pose.x == pytest.approx(0.0)
        assert node.pose.z == pytest.approx(0.0)
    finally:
        node.destroy_node()


def test_travel_world_uses_current_pose_not_previous_target() -> None:
    """Pure vertical BTRAVEL must not rotate toward a stale target.

    Regression: BTRAVEL(dx=0,dy=0,dz=0.2) used the previous commanded target
    for the heading calculation; a small x residual then produced a 180° turn
    before diving (observed as an unexplained large yaw excursion).
    """
    bm = object.__new__(_load_basic_motion().BasicMotionNode)

    class _Pose:
        x, y, z, rz = 1.0, 2.0, 3.0, 0.0

    class _StaleTarget:
        x, y, z, rz = 9.0, 9.0, 0.0, 180.0

    class _Log:
        def info(self, *args, **kwargs):
            pass

    calls = []
    bm.get_state = lambda: (_Pose(), _StaleTarget(), None)
    bm.get_logger = lambda: _Log()
    bm._step_move_world = lambda *args, **kwargs: calls.append(args) or True

    assert bm._travel_world(1.0, 2.0, 3.5, 0.0, timeout=1.0) is True
    assert calls, 'expected a depth-only step'
    # No heading stage: the only call keeps the current pose and yaw 0.
    assert calls[0][0] == 1.0 and calls[0][1] == 2.0
    assert calls[0][3] == 0.0, 'pure vertical travel must not turn'


def test_horizontal_travel_uses_measured_heading_and_propagates_result():
    from types import SimpleNamespace

    bm = object.__new__(_load_basic_motion().BasicMotionNode)
    bm.get_state = lambda: (SimpleNamespace(x=1, y=2, z=0.8, rz=20), None, None)
    bm.get_logger = lambda: SimpleNamespace(info=lambda *args: None)
    calls = []
    bm._step_move_world = lambda *args, **kwargs: calls.append(args) or True
    assert bm._travel_world(3, 4, 0.8, timeout=1) is True
    assert len(calls) == 2
    assert calls[0] == pytest.approx((1, 2, 0.8, 45))
    assert calls[1] == pytest.approx((3, 4, 0.8, 45))


def test_bmove_xyzrz_uses_pose_not_stale_target():
    module = _load_basic_motion()
    from types import SimpleNamespace
    bm = object.__new__(module.BasicMotionNode)
    pose = module.Coordinate(x=1, y=2, z=.3, rz=90)
    stale = module.Coordinate(x=10, y=20, z=30, rz=180)
    bm.get_state = lambda: (pose, stale, None)
    calls = []
    bm._step_move_world = lambda *args: calls.append(args) or True
    assert bm.bmovexyzrz(2, 0, .2, 10, timeout=3)
    assert calls[0] == pytest.approx((1, 4, .5, 100, 3))


def test_restart_origin_rebases_command_target(ros_context):
    node = _node()
    try:
        _start(node)
        node.set_world(4.2, 1.05, 0., -15.)
        node._status_cb(ZitStatus(is_armed=False))
        assert node.start()
        assert node._origin_generation == 2
        assert (node._target.x, node._target.y, node._target.z, node._target.rz) == (0, 0, 0, 0)
    finally:
        node.destroy_node()


def test_world_travel_does_not_translate_after_failed_heading_stage():
    from types import SimpleNamespace
    bm=object.__new__(_load_basic_motion().BasicMotionNode)
    bm.get_state=lambda:(SimpleNamespace(x=1,y=2,z=.2,rz=0),None,None)
    bm.get_logger=lambda:SimpleNamespace(info=lambda *args:None)
    calls=[]
    bm._step_move_world=lambda *args,**kwargs:calls.append((args,kwargs)) or False
    assert bm._travel_world(3,4,.2,timeout=10) is False
    assert len(calls)==1 and calls[0][0][:3]==(1,2,.2)


def test_world_travel_shares_one_deadline_between_turn_and_translation(monkeypatch):
    from types import SimpleNamespace
    module=_load_basic_motion();bm=object.__new__(module.BasicMotionNode)
    bm.get_state=lambda:(SimpleNamespace(x=1,y=2,z=.2,rz=0),None,None)
    bm.get_logger=lambda:SimpleNamespace(info=lambda *args:None)
    ticks=iter([100.,106.]);monkeypatch.setattr(module.time,'monotonic',lambda:next(ticks))
    calls=[];bm._step_move_world=lambda *args,**kwargs:calls.append(kwargs['timeout']) or True
    assert bm._travel_world(3,4,.2,timeout=10) is True
    assert calls==[10,4]


def test_travel_intermediate_yaw_step_uses_shortest_angle_across_180(monkeypatch):
    from types import SimpleNamespace
    module=_load_basic_motion();bm=object.__new__(module.BasicMotionNode)
    p=module.Coordinate(x=0,y=0,z=.2,rz=179)
    bm.get_state=lambda:(p,p,None)
    bm.get_logger=lambda:SimpleNamespace(info=lambda *a:None,warning=lambda *a:None)
    bm._is_interrupted=lambda:False
    bm._odom_to_body=lambda world:p.to_local_frame(world)
    bm._calc_step_size=lambda angle:.25
    monkeypatch.setattr(module.rclpy,'ok',lambda:True)
    captured={}
    class StopAfterStep(Exception):pass
    def capture(**kwargs):
        captured.update(kwargs)
        raise StopAfterStep
    bm.set_step=capture
    with pytest.raises(StopAfterStep):bm._step_move_world(-1,-.01,.2,-179,timeout=5)
    assert 0<captured['dyaw_deg']<=2


def test_shallow_depth_goal_does_not_succeed_seven_centimetres_early(monkeypatch):
    from types import SimpleNamespace
    module=_load_basic_motion()
    errors=iter([.07,.04,.02]);seen=[]
    def error(_):
        value=next(errors);seen.append(value)
        return SimpleNamespace(x=0,y=0,z=value,rz=0)
    node=SimpleNamespace(_target=None,_is_interrupted=lambda:False,_odom_to_body=error,
                         get_logger=lambda:SimpleNamespace(info=lambda *a:None,warning=lambda *a:None))
    monkeypatch.setattr(module.rclpy,'ok',lambda:True)
    monkeypatch.setattr(module.time,'sleep',lambda _:None)
    assert module.BasicMotionNode._wait_reached(node,timeout=1)
    assert seen==[.07,.04,.02]


def test_update_only_sets_new_position_before_previous_target_is_reached(ros_context):
    node=_node()
    try:
        _start(node)
        for target in ((1.,0.,.2,0.),(1.5,.2,.2,0.),(2.,.3,.2,0.)):
            goal=_set_goal(target);goal.update_only=True
            _,handle=_run_to_completion(node,goal,timeout_s=1.)
            assert handle.result.success
            assert node._target.x==pytest.approx(target[0])
        assert node.pose.x==0.  # No motion feedback was needed to update targets.
        assert len(node.pub_setpoint.messages)==3
    finally:node.destroy_node()


def test_update_only_is_rejected_for_non_set_commands(ros_context):
    node=_node()
    try:
        _start(node);goal=_goal(BasicMotion.Goal.BMOVE,(1.,0.,0.,0.));goal.update_only=True
        _,handle=_run_to_completion(node,goal,timeout_s=1.)
        assert not handle.result.success and handle.result.code==BasicMotion.Result.INVALID
        assert not node.pub_setpoint.messages
    finally:node.destroy_node()


def test_origin_generation_loss_invalidates_motion_and_no_duplicate_refresh(ros_context):
    node = _node()
    try:
        _start(node)
        assert not node.start()  # no origin reset while armed
        sample = ZitOdom(nav_valid=True, origin_initialized=True,
                         origin_generation=1, nav_timestamp_ms=10)
        node._odom_cb(sample)
        node._sample_at -= 1.
        node._odom_cb(sample)
        assert not node._fresh_pose()
        node._odom_cb(ZitOdom(nav_valid=True))
        assert node._origin is None and node._origin_generation == 0
        node._hold_current_position()
        assert not node.pub_setpoint.messages
    finally:
        node.destroy_node()


def test_resolve_tolerances_defaults_overrides_and_validation() -> None:
    bm = _load_basic_motion()
    defaults = (bm.TOL_X, bm.TOL_Y, bm.TOL_Z, bm.TOL_RZ)
    assert bm.resolve_tolerances(None) == defaults
    assert bm.resolve_tolerances([]) == defaults
    assert bm.resolve_tolerances([0.45, 0.45, 0.15, 15.0]) == (0.45, 0.45, 0.15, 15.0)
    assert bm.resolve_tolerances([0.50, 0.0, 0.12, 0.0]) == (0.50, bm.TOL_Y, 0.12, bm.TOL_RZ)
    for bad in ([0.5], [0.5, 0.5, 0.1, -1.0], [0.5, 0.5, float('nan'), 10.0]):
        with pytest.raises(ValueError):
            bm.resolve_tolerances(bad)
