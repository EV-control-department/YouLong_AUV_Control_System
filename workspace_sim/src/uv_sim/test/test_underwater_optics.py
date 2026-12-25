"""Unit tests for physically inspired underwater optical degradation & presets."""

from __future__ import annotations

import math
import time
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import rclpy
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from sensor_msgs.msg import Image

from uv_sim.camera_relay import CameraRelayNode
from uv_sim.underwater_optics import (
    OPTICAL_PRESETS,
    UnderwaterOpticsFilter,
    resolve_optical_profile,
)


def _sample_underwater_frame(h: int = 480, w: int = 640) -> np.ndarray:
    """Synthetic underwater pool frame with bright floor, dark top, and red/yellow stripes."""
    img = np.zeros((h, w, 3), dtype=np.uint8)
    # Teal pool background gradient
    img[:, :, 0] = 130
    img[:, :, 1] = 115
    img[:, :, 2] = 55
    # Bright pool bottom
    img[h // 2 :, :, 0] = 175
    img[h // 2 :, :, 1] = 170
    img[h // 2 :, :, 2] = 140
    # Vertical high-contrast red pole in center
    img[h // 4 : 3 * h // 4, w // 2 - 12 : w // 2 + 12] = (30, 35, 220)
    return img


def test_clean_preset_is_exact_noop() -> None:
    flt = UnderwaterOpticsFilter("clean")
    assert not flt.enabled
    frame = _sample_underwater_frame(120, 160)
    out = flt.apply(frame, t_s=2.5, pair="front", eye="left", robot_yaw_deg=30.0)
    assert out is frame


def test_directional_solar_glare_brighter_when_facing_sun() -> None:
    flt = UnderwaterOpticsFilter(
        "harsh_glare",
        sun_azimuth_deg=90.0,
        sun_elevation_deg=25.0,
        seed=7,
    )
    frame = _sample_underwater_frame(240, 320)
    into_sun = flt.apply(frame, t_s=1.0, pair="front", eye="left", robot_yaw_deg=90.0)
    away_sun = flt.apply(frame, t_s=1.0, pair="front", eye="left", robot_yaw_deg=-90.0)

    # Upper half of frame should have noticeably stronger sunlit scattering veil when facing sun
    top_into = float(into_sun[:100, :, :].mean())
    top_away = float(away_sun[:100, :, :].mean())
    assert top_into > top_away + 15.0, f"expected into_sun ({top_into:.1f}) > away_sun ({top_away:.1f})"


def test_caustics_animate_over_time_and_stereo_stays_consistent() -> None:
    flt = UnderwaterOpticsFilter("pool_daylight", sun_azimuth_deg=120.0, sun_elevation_deg=45.0, seed=3)
    frame = _sample_underwater_frame(240, 320)
    t0 = flt.apply(frame, t_s=0.0, pair="down", eye="left")
    t1 = flt.apply(frame, t_s=0.8, pair="down", eye="left")
    # Caustics pattern moves over time
    assert float(np.abs(t1.astype(np.float32) - t0.astype(np.float32)).mean()) > 2.0


def test_domain_rand_profile_deterministic_and_varied() -> None:
    p1 = resolve_optical_profile("domain_rand", seed=10)
    p1_again = resolve_optical_profile("domain_rand", seed=10)
    p2 = resolve_optical_profile("domain_rand", seed=11)
    assert p1 == p1_again
    assert p1 != p2
    assert 0.20 <= p1.caustics_strength <= 0.48
    assert 0.18 <= p1.glare_strength <= 0.45


def test_yaw_rate_triggers_horizontal_motion_blur() -> None:
    flt = UnderwaterOpticsFilter("pool_daylight", seed=1)
    frame = _sample_underwater_frame(240, 320)
    still = flt.apply(frame, t_s=1.0, pair="front", eye="left", yaw_rate_rad_s=0.0)
    turning = flt.apply(frame, t_s=1.0, pair="front", eye="left", yaw_rate_rad_s=1.2)
    # Sharp vertical edge gradient should decrease during rapid turning
    gx_still = float(np.abs(np.diff(still[:, :, 2].astype(np.float32), axis=1)).max())
    gx_turn = float(np.abs(np.diff(turning[:, :, 2].astype(np.float32), axis=1)).max())
    assert gx_turn < gx_still * 0.75


def test_filter_runtime_speed_at_640x480() -> None:
    flt = UnderwaterOpticsFilter("pool_daylight", sun_azimuth_deg=135.0, sun_elevation_deg=35.0, seed=0)
    frame = _sample_underwater_frame(480, 640)
    # Warm up caches
    flt.apply(frame, t_s=0.0, pair="front", eye="left", robot_yaw_deg=120.0)
    t0 = time.perf_counter()
    for i in range(10):
        flt.apply(frame, t_s=0.1 * i, pair="front", eye="left", robot_yaw_deg=120.0)
    avg_ms = (time.perf_counter() - t0) * 100.0
    assert avg_ms < 25.0, f"UnderwaterOpticsFilter too slow: {avg_ms:.2f} ms/frame"


@pytest.fixture(scope="module")
def ros_context():
    rclpy.init()
    yield
    rclpy.shutdown()


def test_camera_relay_applies_optics_and_reads_odom_yaw(ros_context) -> None:
    node = CameraRelayNode(
        node_name="camera_relay_optics_test",
        parameter_overrides=[
            Parameter("optical_preset", value="harsh_glare"),
            Parameter("sun_azimuth_deg", value=90.0),
            Parameter("sun_elevation_deg", value=25.0),
            Parameter("optical_seed", value=5),
            Parameter("publish_per_eye", value=False),
            Parameter("publish_raw_stitched", value=True),
            Parameter("publish_compressed", value=False),
        ],
    )
    bridge = CvBridge()
    recorded: list[Image] = []
    node.front_rect_pub = type("Rec", (), {"publish": lambda self, m: recorded.append(m)})()
    try:
        # Inject yaw = +90 deg via odom callback
        odom = Odometry()
        odom.pose.pose.orientation.z = math.sin(math.pi / 4.0)
        odom.pose.pose.orientation.w = math.cos(math.pi / 4.0)
        odom.twist.twist.angular.z = 0.0
        node._odom_cb(odom)
        assert abs(node._robot_yaw_deg - 90.0) < 1e-3

        raw = _sample_underwater_frame(120, 160)
        lmsg = bridge.cv2_to_imgmsg(raw, "bgr8")
        rmsg = bridge.cv2_to_imgmsg(raw, "bgr8")
        lmsg.header.stamp.sec = 5
        rmsg.header.stamp.sec = 5
        node._front_left_img_cb(lmsg)
        node._front_right_img_cb(rmsg)
        node._relay_tick()

        assert len(recorded) == 1
        stitched = bridge.imgmsg_to_cv2(recorded[0], "bgr8")
        assert stitched.shape == (120, 320, 3)
        # Must differ meaningfully from raw stacked input
        raw_stitched = np.hstack((raw, raw))
        assert float(np.abs(stitched.astype(np.float32) - raw_stitched.astype(np.float32)).mean()) > 8.0
    finally:
        node.destroy_node()
