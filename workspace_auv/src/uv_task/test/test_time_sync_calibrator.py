"""Unit tests for dual-stage timestamp self-calibration (dive + yaw NCC)."""

from __future__ import annotations

import math
from types import SimpleNamespace

import numpy as np

from uv_task.time_sync_calibrator import (
    TimeSyncCalibrator,
    estimate_time_offset_ncc,
)


def _stamp(sec_float: float):
    sec = int(math.floor(sec_float))
    nsec = int(round((sec_float - sec) * 1e9))
    return SimpleNamespace(sec=sec, nanosec=nsec)


def test_ncc_recovers_positive_and_negative_delays():
    """NCC must recover known camera-to-pose time offsets within 5 ms."""
    t_cam = np.linspace(10.0, 13.0, 90)
    # Smooth bipolar yaw-rate pulse (like +10 -> -10 -> 0 sweep)
    wz_true = lambda t: 25.0 * np.sin(2.0 * np.pi * (t - 10.0) / 2.2) * np.exp(-0.2 * (t - 11.5) ** 2)

    for true_offset in (+0.085, -0.042, 0.0):
        # Pose is stamped at t_pose = t_physical + true_offset
        t_pose = np.linspace(10.0, 13.0, 120)
        pose_vel = wz_true(t_pose - true_offset)
        flow_rate = -18.0 * wz_true(t_cam)  # opposite sign, scaled

        res = estimate_time_offset_ncc(t_pose, pose_vel, t_cam, flow_rate)
        assert res is not None
        est_offset, corr = res
        assert corr >= 0.95
        assert abs(est_offset - true_offset) <= 0.006, (
            f'true={true_offset:+.3f}s, est={est_offset:+.3f}s'
        )


def test_shallow_depth_degrades_dive_calib_and_never_exceeds_target_depth():
    """When target_depth - start_z < min_dive_delta_m, skip dive calib and clamp z <= target_depth."""
    subs = {}
    published = []

    class FakePub:
        def publish(self, msg):
            published.append(float(msg.data))

    class FakeNode:
        def __init__(self):
            self._cmd_x = 0.0
            self._cmd_y = 0.0
            self._cmd_z = 0.65
            self._cmd_yaw = 0.0
            self._robot_pose = [0.0, 0.0, 0.65]
            self._camera_time_offset_s = 0.0
            self.stopped = False
            self.goals = []

        def create_publisher(self, *_a, **_k):
            return FakePub()

        def create_subscription(self, _t, topic, cb, _q):
            subs[topic] = cb
            return topic

        def destroy_subscription(self, _s):
            pass

        def get_logger(self):
            return SimpleNamespace(info=lambda *a: None, warn=lambda *a: None, error=lambda *a: None)

        def _send_action_goal(self, _cmd, target, axes, **_kw):
            self.goals.append((axes, list(target)))
            # Simulate yaw sweep producing synchronized pose + flow with +60ms offset
            if 'rz' in axes:
                t0 = 100.0 + len(self.goals) * 2.0
                for k in range(40):
                    t = t0 + k * 0.04
                    yaw = 10.0 * math.sin(2.0 * math.pi * (k / 40.0))
                    wz = 10.0 * (2.0 * math.pi / 1.6) * math.cos(2.0 * math.pi * (k / 40.0))
                    subs['/basic_motion/pose_info'](SimpleNamespace(
                        stamp=_stamp(t + 0.060), robot_z=target[2], robot_yaw=yaw
                    ))
                    subs['/perception/optical_flow/front'](SimpleNamespace(
                        header=SimpleNamespace(stamp=_stamp(t)),
                        vector=SimpleNamespace(x=-15.0 * wz, y=0.0, z=0.5),
                    ))
            return True, 'OK'

    node = FakeNode()
    # Target depth 0.85m, start_z 0.65m -> delta=0.20m < min_dive_delta_m=0.45m
    cal = TimeSyncCalibrator(
        node,
        {
            'target_depth': 0.85,
            'min_dive_delta_m': 0.45,
            'dive_calib_enabled': True,
            'yaw_calib_enabled': True,
            'yaw_sweep_deg': 10.0,
            'settle_after_dive_s': 0.0,
        },
        sleep=lambda _: None,
    )
    ok = cal.execute()
    cal.destroy()

    assert ok is True
    # Safety invariant: NO goal ever exceeded target_depth=0.85m
    assert all(g[1][2] <= 0.85 + 1e-9 for g in node.goals)
    assert len(published) == 1
    assert abs(published[0] - 0.060) <= 0.012, f'expected ~+0.060s, got {published[0]:+.4f}s'
