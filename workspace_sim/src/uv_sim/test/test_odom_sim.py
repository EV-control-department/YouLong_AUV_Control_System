"""Unit tests for ``odom_sim`` passthrough and deterministic SINS/DVL XY drift."""

from __future__ import annotations

import math

import pytest
import rclpy
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter

from uv_sim.odom_sim import OdomSimNode


@pytest.fixture(scope="module")
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


class _Recorder:
    def __init__(self) -> None:
        self.messages: list[Odometry] = []

    def publish(self, msg: Odometry) -> None:
        self.messages.append(msg)


def _odom(x: float, y: float, z: float, sec: int, nsec: int = 0) -> Odometry:
    msg = Odometry()
    msg.header.frame_id = "world_ned"
    msg.header.stamp.sec = sec
    msg.header.stamp.nanosec = nsec
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.position.z = z
    return msg


def test_default_is_exact_passthrough(ros_context) -> None:
    node = OdomSimNode(node_name="odom_sim_clean")
    try:
        rec = _Recorder()
        node.publisher = rec
        inp = _odom(10.0, -3.0, 0.85, sec=1)
        node._odom_cb(inp)
        node._odom_cb(_odom(12.0, -2.5, 0.90, sec=2))
        assert rec.messages[0] is inp
        assert rec.messages[1].pose.pose.position.x == pytest.approx(12.0)
        assert rec.messages[1].pose.pose.position.y == pytest.approx(-2.5)
        assert rec.messages[1].pose.pose.position.z == pytest.approx(0.90)
    finally:
        node.destroy_node()


def test_drift_accumulates_deterministically_and_preserves_z(ros_context) -> None:
    node = OdomSimNode(
        node_name="odom_sim_drift",
        parameter_overrides=[
            Parameter("xy_drift_rate_mps", value=0.01),
            Parameter("scale_error", value=0.02),
            Parameter("xy_noise_std", value=0.0),
            Parameter("noise_seed", value=12),
        ],
    )
    try:
        rec = _Recorder()
        node.publisher = rec
        for i in range(41):
            t = 10.0 + i * 0.25
            sec = int(t)
            nsec = int(round((t - sec) * 1e9))
            node._odom_cb(_odom(1.0 * i, 0.5 * i, 1.15, sec=sec, nsec=nsec))
        last = rec.messages[-1]
        err = math.hypot(
            last.pose.pose.position.x - 40.0,
            last.pose.pose.position.y - 20.0,
        )
        assert err > 0.05
        assert last.pose.pose.position.z == pytest.approx(1.15)
        assert last.header.frame_id == "world_ned"
    finally:
        node.destroy_node()
