"""SIL 心跳失效保护：``mcu_sim.heartbeat_timeout`` 与 ``McuController.force_disarm``。

真机固件在 armed 状态下 1 s 收不到 ``/zit6/cmd/agxhbt`` 会 ``forceDisarmWithNeutralLevel``
（``SafetyMonitor.hpp/cpp``）。MVP 之前在 SIL 里这条路径**根本没有**——``mcu_sim``
注释写着 "always armed; the heartbeat timeout is disabled"，所以「心跳丢失 → disarm →
推力归零」没法在仿真里验证。

新增参数 ``heartbeat_timeout=0.0``（默认 0 = 关闭，保持既有 SIL/黄金样例行为）：

* ``>0`` 且**收到过** ``/zit6/cmd/agxhbt`` 后开始计时，超时 → ``force_disarm()``
  （``armed=False``、``control_level=NONE``、两个环关闭、``force_4dof=0``）+ ERROR；
* 从未收到过心跳 ⇒ 保持上锁；
* disarm 后即使 setpoint 继续到达，输出也必须是 0（真机未 armed 时不驱动）。
"""

from __future__ import annotations

import pytest
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import UInt32

from zit6_interfaces.msg import ZitSetpoint

from uv_sim.mcu_control import MODE_NONE, MODE_POSITION, McuController
from uv_sim.mcu_sim import McuSimNode
from uv_sim.pid_config import DEFAULT_PID_PARAMS, PID_PARAM_PATHS


def _controller() -> McuController:
    return McuController(
        {path: dict(DEFAULT_PID_PARAMS[path]) for path in PID_PARAM_PATHS})


class _Recorder:
    def __init__(self) -> None:
        self.messages: list = []

    def publish(self, msg) -> None:
        self.messages.append(msg)


class _LogCapture:
    def __init__(self) -> None:
        self.errors: list[str] = []


@pytest.fixture(scope="module")
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def _node(ctx, name: str, **params) -> McuSimNode:
    overrides = [Parameter(key, value=value) for key, value in params.items()]
    return McuSimNode(node_name=name, parameter_overrides=overrides or None)


# --------------------------------------------------------------------------- #
# 纯控制核心：force_disarm
# --------------------------------------------------------------------------- #
def test_force_disarm_selects_neutral_and_disables_both_loops() -> None:
    controller = _controller()
    controller.apply_setpoint(0x00, 0, 3.0, 4.0, 5.0, 0.5, now=0.0)
    assert controller.current_mode == MODE_POSITION
    assert controller.position_ctrl_enabled is True

    messages = controller.force_disarm()
    assert messages and 'disarm' in messages[0]
    assert controller.armed is False
    assert controller.current_mode == MODE_NONE
    assert controller.position_ctrl_enabled is False
    assert controller.vel_ctrl_enabled is False
    assert controller.force_4dof == [0.0, 0.0, 0.0, 0.0]
    assert controller.step(0.02) is None, 'disarm 后不得再输出控制力'

    # 幂等：已经 disarmed 时不再重复报告（调用点据此只打一次 ERROR）
    assert controller.force_disarm() == []


def test_a_heartbeat_can_rearm_after_force_disarm() -> None:
    """真机 disarm 后不会自杀锁死：心跳恢复即可重新布防。"""
    controller = _controller()
    controller.force_disarm()
    assert controller.armed is False
    controller.note_heartbeat(3)          # 3 = force arm, 不依赖 INS
    assert controller.armed is True


# --------------------------------------------------------------------------- #
# 节点层：超时判定
# --------------------------------------------------------------------------- #
def _remote_arm(node):
    now = node._now_seconds
    start = now()
    try:
        for i in range(10):
            node._now_seconds = lambda: start + i * 0.125
            node._agxhbt_cb(UInt32(data=3))
            assert node._controller.armed == (i == 9)
    finally:
        node._now_seconds = now


def test_watchdog_is_off_by_default(ros_context) -> None:
    """默认 heartbeat_timeout=0 ⇒ 与 MVP 前完全一致，永远不会 disarm。"""
    node = _node(ros_context, 'mcu_sim_watchdog_off')
    try:
        recorder = _Recorder()
        node.thruster_pub = recorder
        _remote_arm(node)
        node._last_agxhbt_time = node._now_seconds() - 10.0
        node._check_heartbeat_timeout()
        assert node._controller.armed is True
    finally:
        node.destroy_node()


def test_no_heartbeat_ever_received_keeps_the_vehicle_disarmed(ros_context) -> None:
    """未收到心跳时不允许解锁。"""
    node = _node(ros_context, 'mcu_sim_never_hb', heartbeat_timeout=0.2)
    try:
        node.thruster_pub = _Recorder()
        assert node._last_agxhbt_time is None
        node._check_heartbeat_timeout()
        assert node._controller.armed is False
    finally:
        node.destroy_node()


def test_stale_heartbeat_disarms_and_publishes_zero_thrust(ros_context) -> None:
    node = _node(ros_context, 'mcu_sim_stale_hb', heartbeat_timeout=0.2)
    try:
        recorder = _Recorder()
        node.thruster_pub = recorder
        capture = _LogCapture()
        logger = node.get_logger()
        original_error = logger.error
        logger.error = lambda msg, **kw: capture.errors.append(str(msg))
        try:
            # 先让 position 环跑起来，证明 disarm 前是有输出的
            setpoint = ZitSetpoint()
            setpoint.control_key = 0x00
            setpoint.type_mask = 0
            setpoint.x = 3.0
            setpoint.y = 1.0
            setpoint.z = 1.0
            setpoint.yaw = 0.0
            _remote_arm(node)
            node._setpoint_cb(setpoint)
            node._last_agxhbt_time = node._now_seconds() - 5.0   # 然后让它过期

            node._check_heartbeat_timeout()

            assert node._controller.armed is False
            assert node._controller.current_mode == MODE_NONE
            assert node._controller.force_4dof == [0.0, 0.0, 0.0, 0.0]
            assert len(capture.errors) == 1, capture.errors
            assert 'agxhbt' in capture.errors[0] or 'disarm' in capture.errors[0]
            # 立即发出的中性推力
            assert recorder.messages, '超时必须立刻发一帧零推力'
            assert all(abs(value) < 1e-9 for value in recorder.messages[-1].data)

            # 已经 disarmed：不重复 disarm、不重复 ERROR
            node._check_heartbeat_timeout()
            assert len(capture.errors) == 1
        finally:
            logger.error = original_error
    finally:
        node.destroy_node()


def test_disarmed_vehicle_does_not_drive_on_fresh_setpoints(ros_context) -> None:
    """真机未 armed 时 setpoint 被丢弃 / 推力恒 0；SIL 现在也这样。"""
    node = _node(ros_context, 'mcu_sim_disarmed_setpoint', heartbeat_timeout=0.2)
    try:
        recorder = _Recorder()
        node.thruster_pub = recorder
        _remote_arm(node)
        node._last_agxhbt_time = node._now_seconds() - 5.0
        node._check_heartbeat_timeout()
        assert node._controller.armed is False
        recorder.messages.clear()       # 丢掉 disarm 那一次中性推力

        setpoint = ZitSetpoint()
        setpoint.control_key = 0x00
        setpoint.type_mask = 0
        setpoint.x = 5.0
        setpoint.y = 5.0
        setpoint.z = 5.0
        setpoint.yaw = 1.0
        node._setpoint_cb(setpoint)           # 迟到/无主的 setpoint

        assert recorder.messages == [], 'disarm 后 setpoint 不得产生推力'
        node._publish_thrust_from_4dof(10.0, 10.0, 10.0, 10.0)
        assert all(abs(value) < 1e-9 for value in recorder.messages[-1].data)
    finally:
        node.destroy_node()


def test_heartbeat_resume_rearms_and_restores_thrust(ros_context) -> None:
    node = _node(ros_context, 'mcu_sim_rearm', heartbeat_timeout=0.2)
    try:
        recorder = _Recorder()
        node.thruster_pub = recorder
        _remote_arm(node)
        node._last_agxhbt_time = node._now_seconds() - 5.0
        node._check_heartbeat_timeout()
        assert node._controller.armed is False

        _remote_arm(node)       # 心跳恢复
        assert node._controller.armed is True
        node._publish_thrust_from_4dof(1.0, 0.0, 0.0, 0.0)
        assert any(abs(value) > 1e-9 for value in recorder.messages[-1].data)
    finally:
        node.destroy_node()


def test_normalized_force_roundtrip_and_yaw_mask(ros_context):
    node = _node(ros_context, 'mcu_wire_force')
    try:
        _remote_arm(node)
        node._setpoint_cb(ZitSetpoint(control_key=0x12, x=.15, yaw=-.2))
        assert node._wire_forces() == pytest.approx([.15, 0, 0, 0, 0, -.2])
        node._setpoint_cb(ZitSetpoint(control_key=0x12, type_mask=0x20, yaw=.8))
        assert node._wire_forces()[5] == pytest.approx(-.2)
        node._setpoint_cb(ZitSetpoint(control_key=0x12, type_mask=8, yaw=.3))
        assert node._wire_forces()[5] == pytest.approx(.3)
    finally:
        node.destroy_node()


def test_thruster_subscription_watchdog_recreates_when_armed_without_sub(ros_context):
    node = _node(ros_context, 'mcu_sim_sub_watchdog')
    try:
        recreated = []
        destroyed = []

        class _StubPub:
            def __init__(self, count: int) -> None:
                self._count = count
            def get_subscription_count(self) -> int:
                return self._count

        orig_odom_pub = node._odom_pub
        node.thruster_pub = _StubPub(0)
        node._odom_pub = _StubPub(0)
        orig_destroy = node.destroy_publisher
        orig_create = node.create_publisher
        node.destroy_publisher = lambda pub: destroyed.append(pub)
        node.create_publisher = lambda *a, **kw: (recreated.append((a, kw)) or _StubPub(1))

        try:
            # Disarmed: thruster_pub never recreates; _odom_pub recreates after >= 4.0s
            node._check_thruster_subscription(now_mono=10.0)
            node._check_thruster_subscription(now_mono=12.5)
            assert recreated == []
            node._check_thruster_subscription(now_mono=14.1)
            assert len(recreated) == 1
            assert recreated[0][0][1] == '/zit6/state/odom'
            node._check_thruster_subscription(now_mono=15.0)
            assert node._odom_sub_matched is True

            # Armed + 0 subscribers for >= 2.0s: recreates thruster_pub once
            _remote_arm(node)
            node._check_thruster_subscription(now_mono=20.0)
            node._check_thruster_subscription(now_mono=21.5)
            assert len(recreated) == 1
            node._check_thruster_subscription(now_mono=22.1)
            assert len(recreated) == 2
            assert recreated[1][0][1] == '/auv/thrusters_cmd'
            assert len(destroyed) == 2
            # Matched after recreate
            node._check_thruster_subscription(now_mono=23.0)
            assert node._thruster_sub_matched is True
        finally:
            node._odom_pub = orig_odom_pub
            node.destroy_publisher = orig_destroy
            node.create_publisher = orig_create
    finally:
        node.destroy_node()
