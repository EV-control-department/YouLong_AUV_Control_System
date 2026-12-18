"""``hw_manager`` 的 motion-death 看门狗测试（MVP §4 安全链）。

被测行为（``docs/agent/mvp_interfaces.md`` §4）：

* 订阅 ``/basic_motion/heartbeat``（``std_msgs/UInt32``），参数
  ``motion_heartbeat_timeout=1.0``；
* **armed** 且**收到过心跳**且 age > timeout ⇒ **停发** ``/zit6/cmd/agxhbt``
  （只打一次 ERROR），真 MCU 1 s 后自动 disarm；
* 心跳恢复并持续新鲜 2 s 后恢复发送（打一次 WARN）；
* 从未收到过心跳（旧版 basic_motion）或 timeout<=0 ⇒ 保持旧行为（继续发）。

这些测试直接驱动节点方法并伪造时钟，不启动 timer/executor：真实时钟下等 1–2 s
会让测试又慢又抖，而判据本身是纯时间比较。
"""

from __future__ import annotations

import time

import pytest
import rclpy
from rclpy.duration import Duration
from rclpy.parameter import Parameter

from zit6_interfaces.msg import ZitStatus


class _Recorder:
    def __init__(self) -> None:
        self.messages = []

    def publish(self, msg) -> None:
        self.messages.append(msg)


class _LogCapture:
    def __init__(self) -> None:
        self.errors: list[str] = []
        self.warns: list[str] = []


@pytest.fixture(scope="module")
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


@pytest.fixture(scope="module")
def node(ros_context):
    from uv_hm.hw_manager import HwManagerNode

    n = HwManagerNode()
    yield n
    n.destroy_node()


@pytest.fixture
def hw(node):
    """每个测试一个干净看门狗状态 + 记录器 + 日志捕获。"""
    node._mcu_origin = node._confirmed_origin = 1
    node._confirmed_at = time.monotonic()
    original_pub = node._heartbeat_pub
    recorder = _Recorder()
    node._heartbeat_pub = recorder

    capture = _LogCapture()
    logger = node.get_logger()
    original_error, original_warn = logger.error, logger.warn
    logger.error = lambda msg, **kw: capture.errors.append(str(msg))
    logger.warn = lambda msg, **kw: capture.warns.append(str(msg))

    # 干净状态：未收到过心跳、未抑制、MCU 未 armed
    node._last_motion_hb_time = None
    node._motion_hb_suppressed = False
    node._motion_hb_resume_at_ns = None
    node._mcu_status = ZitStatus()

    yield recorder, capture

    node._heartbeat_pub = original_pub
    logger.error, logger.warn = original_error, original_warn
    node._last_motion_hb_time = None
    node._motion_hb_suppressed = False
    node._motion_hb_resume_at_ns = None
    node._mcu_status = ZitStatus()


def _armed(node) -> None:
    node._mcu_status.is_armed = True


def _stale(node, seconds: float = 5.0):
    node._last_motion_hb_time = node.get_clock().now() - Duration(seconds=seconds)


# --------------------------------------------------------------------------- #
# 兼容性：旧 basic_motion / 关闭看门狗
# --------------------------------------------------------------------------- #
def test_no_motion_heartbeat_ever_keeps_sending(node, hw) -> None:
    """从未收到过 `/basic_motion/heartbeat` ⇒ 旧行为：继续发 MCU 心跳。

    这让 hw_manager 在 basic_motion 还没升级（没有心跳话题）时仍然可用 ——
    否则一上电就永远不布防。
    """
    recorder, _ = hw
    _armed(node)
    assert node._motion_heartbeat_allows_publish(node.get_clock().now()) is True
    node._heartbeat_cb()
    assert len(recorder.messages) == 1


def test_zero_timeout_disables_the_watchdog(node, hw) -> None:
    recorder, capture = hw
    node.set_parameters([Parameter('motion_heartbeat_timeout', value=0.0)])
    try:
        _armed(node)
        _stale(node)
        assert node._motion_heartbeat_allows_publish(node.get_clock().now()) is True
        node._heartbeat_cb()
        assert len(recorder.messages) == 1
        assert capture.errors == []
    finally:
        node.set_parameters([Parameter('motion_heartbeat_timeout', value=1.0)])


def test_disarmed_mcu_is_not_suppressed(node, hw) -> None:
    """未 armed 时没有可失效的驱动，不必停发（也让 MCU 能重新布防）。"""
    _stale(node)
    node._mcu_status.is_armed = False
    assert node._motion_heartbeat_allows_publish(node.get_clock().now()) is True


# --------------------------------------------------------------------------- #
# 失效：停发 + 只报一次 ERROR
# --------------------------------------------------------------------------- #
def test_stale_heartbeat_stops_the_mcu_heartbeat_and_logs_once(node, hw) -> None:
    recorder, capture = hw
    _armed(node)
    _stale(node, 5.0)

    now = node.get_clock().now()
    assert node._motion_heartbeat_allows_publish(now) is False
    assert node._motion_hb_suppressed is True
    assert len(capture.errors) == 1, capture.errors
    assert 'basic_motion' in capture.errors[0]
    assert 'agxhbt' in capture.errors[0]

    # 第二次仍然失效：不再重复刷 ERROR，也不再发 MCU 心跳
    assert node._motion_heartbeat_allows_publish(
        now + Duration(seconds=0.1)) is False
    node._heartbeat_cb()
    assert recorder.messages == []
    assert len(capture.errors) == 1, 'ERROR 只该打一次'


# --------------------------------------------------------------------------- #
# 恢复：持续新鲜 2 s 后恢复发送 + WARN
# --------------------------------------------------------------------------- #
def test_recovers_only_after_two_seconds_of_fresh_heartbeats(node, hw) -> None:
    recorder, capture = hw
    _armed(node)
    _stale(node, 5.0)
    assert node._motion_heartbeat_allows_publish(node.get_clock().now()) is False

    t0 = node.get_clock().now()
    # 第一帧恢复的心跳：进入 2 s 宽限，仍不发
    node._last_motion_hb_time = t0
    assert node._motion_heartbeat_allows_publish(t0) is False
    assert node._motion_hb_resume_at_ns is not None

    # 宽限未到（t0+1s，心跳仍然新鲜 ⇒ 更新 last）：继续不发
    t1 = t0 + Duration(seconds=1.0)
    node._last_motion_hb_time = t1
    assert node._motion_heartbeat_allows_publish(t1) is False
    node._heartbeat_cb()
    assert recorder.messages == []

    # 宽限已到（t0+2.1s，心跳持续新鲜）：恢复发送 + WARN 一次
    t2 = t0 + Duration(seconds=2.1)
    node._last_motion_hb_time = t2
    assert node._motion_heartbeat_allows_publish(t2) is True
    assert node._motion_hb_suppressed is False
    assert len(capture.warns) == 1, capture.warns
    assert 'restored' in capture.warns[0]

    node._heartbeat_cb()
    assert len(recorder.messages) == 1


def test_flapping_heartbeat_restarts_the_grace_window(node, hw) -> None:
    """心跳恢复一下又断：2 s 宽限必须重来，不能把船反复重新布防。"""
    _armed(node)
    _stale(node, 5.0)
    assert node._motion_heartbeat_allows_publish(node.get_clock().now()) is False

    t0 = node.get_clock().now()
    node._last_motion_hb_time = t0
    assert node._motion_heartbeat_allows_publish(t0) is False
    assert node._motion_hb_resume_at_ns is not None

    # 又断了：age 超过 timeout ⇒ 清掉宽限，仍在抑制
    later = t0 + Duration(seconds=5.0)
    assert node._motion_heartbeat_allows_publish(later) is False
    assert node._motion_hb_resume_at_ns is None

    # 重新恢复：宽限从这一帧重新开始（不是立刻恢复）
    node._last_motion_hb_time = later
    assert node._motion_heartbeat_allows_publish(later) is False
    assert node._motion_hb_resume_at_ns is not None
    assert node._motion_hb_suppressed is True


def test_normal_heartbeat_requires_current_origin(node, hw):
    recorder, _ = hw
    node._mcu_origin = 2
    node._heartbeat_cb()
    assert not recorder.messages
    node._confirmed_origin = 2
    node._heartbeat_cb()
    assert recorder.messages[-1].data == 1
