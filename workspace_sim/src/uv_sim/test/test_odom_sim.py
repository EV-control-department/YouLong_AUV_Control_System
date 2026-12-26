"""Unit tests for ``odom_sim`` passthrough, legacy drift, and real external SINS/DVL DR."""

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


def _odom(
    x: float,
    y: float,
    z: float,
    t: float,
    *,
    u: float = 0.0,
    v: float = 0.0,
    w: float = 0.0,
    yaw_rad: float = 0.0,
) -> Odometry:
    msg = Odometry()
    msg.header.frame_id = "world_ned"
    sec = int(t)
    msg.header.stamp.sec = sec
    msg.header.stamp.nanosec = int(round((t - sec) * 1e9))
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.position.z = z
    msg.pose.pose.orientation.z = math.sin(yaw_rad * 0.5)
    msg.pose.pose.orientation.w = math.cos(yaw_rad * 0.5)
    msg.twist.twist.linear.x = u
    msg.twist.twist.linear.y = v
    msg.twist.twist.linear.z = w
    return msg


def test_default_is_exact_passthrough(ros_context) -> None:
    node = OdomSimNode(node_name="odom_sim_clean")
    try:
        rec = _Recorder()
        node.publisher = rec
        inp = _odom(10.0, -3.0, 0.85, 1.0)
        node._odom_cb(inp)
        node._odom_cb(_odom(12.0, -2.5, 0.90, 2.0))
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
            node._odom_cb(_odom(1.0 * i, 0.5 * i, 1.15, 10.0 + i * 0.25))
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


def test_real_ins_scale_and_yaw_offset_match_and_cancel_out_and_back(ros_context) -> None:
    scale = 0.9464
    yaw_off = -1.70
    node = OdomSimNode(
        node_name="odom_sim_real_ins_scale",
        parameter_overrides=[
            Parameter("dvl_scale", value=scale),
            Parameter("dvl_yaw_offset_deg", value=yaw_off),
        ],
    )
    try:
        rec = _Recorder()
        node.publisher = rec
        # Drive +10 m at u=1.0 m/s (yaw=0) over 10 s at 20 Hz (start t=1.0 so stamp_t > 0)
        for i in range(201):
            t = 1.0 + i * 0.05
            node._odom_cb(_odom(i * 0.05, 0.0, 0.85, t, u=1.0 if i > 0 else 0.0))
        mid = rec.messages[-1].pose.pose.position
        assert mid.x == pytest.approx(10.0 * scale * math.cos(math.radians(yaw_off)), abs=0.02)
        assert mid.y == pytest.approx(10.0 * scale * math.sin(math.radians(yaw_off)), abs=0.02)

        # Return -10 m back to origin at u=-1.0 m/s (same heading yaw=0) -> bias cancels
        for i in range(1, 201):
            t = 11.0 + i * 0.05
            node._odom_cb(_odom(10.0 - i * 0.05, 0.0, 0.85, t, u=-1.0))
        end = rec.messages[-1].pose.pose.position
        assert abs(end.x) < 0.02
        assert abs(end.y) < 0.02
    finally:
        node.destroy_node()


def test_real_ins_depth_quant_lag_and_altitude_hold(ros_context) -> None:
    node = OdomSimNode(
        node_name="odom_sim_real_ins_lag",
        parameter_overrides=[
            Parameter("dvl_rate_hz", value=10.0),
            Parameter("dvl_min_altitude_m", value=0.40),
            Parameter("pool_depth_m", value=2.0),
            Parameter("depth_quant_m", value=0.01),
            Parameter("xy_att_lag_s", value=0.18),
            Parameter("depth_lag_s", value=0.06),
        ],
    )
    try:
        rec = _Recorder()
        node.publisher = rec
        # Start stationary at t=1.0, z=0.803 -> quantized to 0.80; step u to 1.0 & z to 1.256 at t=2.0
        for i in range(60):
            t = 1.0 + i * 0.02
            u = 1.0 if t >= 2.0 else 0.0
            z = 1.256 if t >= 2.0 else 0.803
            node._odom_cb(_odom(0.0, 0.0, z, t, u=u))
        # At t=2.08: z has already updated past 0.06s lag, while u is still 0 (lag 0.18s)
        msg_108 = rec.messages[54]  # t = 2.08s
        assert msg_108.pose.pose.position.z == pytest.approx(1.26, abs=1e-6)
        assert msg_108.twist.twist.linear.x == pytest.approx(0.0, abs=1e-6)

        # Push past t=2.20s so u=1.0 emerges from lag buffer
        for i in range(60, 70):
            t = 1.0 + i * 0.02
            node._odom_cb(_odom(0.0, 0.0, 1.256, t, u=1.0))
        assert rec.messages[-1].twist.twist.linear.x == pytest.approx(1.0, abs=1e-6)

        # Now drop below min altitude (z=1.75 -> alt=0.25 < 0.40) and change u to 0.0 -> must hold 1.0
        for i in range(70, 95):
            t = 1.0 + i * 0.02
            node._odom_cb(_odom(0.0, 0.0, 1.75, t, u=0.0))
        assert rec.messages[-1].twist.twist.linear.x == pytest.approx(1.0, abs=1e-6)
    finally:
        node.destroy_node()


def test_real_ins_fault_alt_and_valid_aligned_with_xy_lag(ros_context) -> None:
    node = OdomSimNode(
        node_name="odom_sim_real_ins_fault_lag",
        parameter_overrides=[
            Parameter("dvl_rate_hz", value=10.0),
            Parameter("dvl_min_altitude_m", value=0.40),
            Parameter("pool_depth_m", value=2.0),
            Parameter("xy_att_lag_s", value=0.18),
            Parameter("dvl_fault_enabled", value=True),
            Parameter("dvl_midwater_spike_rate_hz", value=0.0),
            Parameter("noise_seed", value=10),
        ],
    )
    try:
        rec = _Recorder()
        alt_rec = _Recorder()
        valid_rec = _Recorder()
        node.publisher = rec
        node._dvl_alt_pub = alt_rec
        node._dvl_valid_pub = valid_rec

        # Drive 30 Hz odom for 1.5 s, dipping below min_altitude (z=1.75 -> alt=0.25) at t=1.50 s
        aligned_events = []
        for i in range(46):
            t = 1.0 + i * (1.0 / 30.0)
            z = 1.75 if t >= 1.50 else 0.85
            prev_n = len(valid_rec.messages)
            node._odom_cb(_odom(0.0, 0.0, z, t, u=0.2))
            if len(valid_rec.messages) > prev_n:
                aligned_events.append((t, valid_rec.messages[-1].data, alt_rec.messages[-1].data))

        # 10 Hz DVL tick emission -> ~15 events across 1.5 s, NOT 46
        assert 12 <= len(aligned_events) <= 18
        # First invalid altitude event (alt=0.25) must appear lagged by ~0.18 s (t >= 1.66 s)
        first_low_alt_t = next((t for t, v, a in aligned_events if (not v) and a < 0.40), None)
        assert first_low_alt_t is not None
        assert first_low_alt_t >= 1.66
    finally:
        node.destroy_node()

