"""Unit tests for weak/zero-shot YOLO tolerance in GatePasser and FlareBumper."""

from __future__ import annotations

import math
from types import SimpleNamespace

import numpy as np
import pytest

from uv_task.flare_bumper import FlareBumper
from uv_task.gate_passer import GatePasser
from uv_task.stereo_alignment import rotation


class _FakeLogger:
    def info(self, msg: str) -> None:
        pass

    def warn(self, msg: str) -> None:
        pass

    def error(self, msg: str) -> None:
        pass


class _FakeNode:
    def __init__(self, pose=(8.4, -4.5, 0.85, 0.0, 0.0, 0.0)):
        self.stopped = False
        self._robot_pose = pose
        self._cmd_x, self._cmd_y, self._cmd_z, self._cmd_yaw = pose[0], pose[1], pose[2], pose[5]
        self._logger = _FakeLogger()

    def get_logger(self):
        return self._logger

    def create_subscription(self, *args, **kwargs):
        return object()

    def destroy_subscription(self, sub):
        pass

    def _lookup_pose(self, stamp_sec: float):
        return self._robot_pose


def _project_front_px(
    world_xyz: tuple[float, float, float],
    pose: tuple[float, float, float, float, float, float],
    *,
    side_y: float,
    width: int = 1280,
    height: int = 960,
    hfov_deg: float = 57.19,
    offset_x: float = 0.23,
    offset_z: float = 0.076,
) -> tuple[float, float]:
    R = rotation(pose)
    cam_world = np.array(pose[:3]) + R @ np.array([offset_x, side_y, offset_z])
    rel_body = R.T @ (np.array(world_xyz) - cam_world)
    assert rel_body[0] > 0.1
    fx = width / (2.0 * math.tan(math.radians(hfov_deg) / 2.0))
    px = width / 2.0 + fx * (rel_body[1] / rel_body[0])
    py = height / 2.0 + fx * (rel_body[2] / rel_body[0])
    return float(px), float(py)


def _det(cid: int, px: float, py: float, conf: float = 0.40):
    return SimpleNamespace(class_id=cid, pixel_x=px, pixel_y=py, confidence=conf)


def _msg(dets, sec: int = 10):
    return SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=0)),
        detections=dets,
    )


def test_gate_passer_accepts_red_and_yellow_stick_aliases_and_rejects_far_flare():
    # Robot at x=8.4, y=-4.5 facing yaw=0 toward gate at x=11.7, y=-4.5 (red=-5.25, green=-3.75)
    pose = (8.4, -4.5, 0.85, 0.0, 0.0, 0.0)
    node = _FakeNode(pose=pose)
    now = [10.0]
    passer = GatePasser(
        node,
        {
            'gate_class_id': -1,
            'gate_red_class_id': 3,
            'gate_green_class_id': 2,
            'gate_red_alias_ids': [5],
            'gate_green_alias_ids': [7],
            'gate_x_bounds': [9.0, 14.8],
            'min_confidence': 0.30,
            'fallback_gate_y': -4.2,
        },
        clock=lambda: now[0],
        sleep=lambda dt: None,
    )

    gate_red = (11.7, -5.25, 0.85)
    gate_green = (11.7, -3.75, 0.85)
    far_red_flare = (16.8, -4.0, 1.15)  # higher conf, but outside gate_x_bounds [9.0, 14.8]!

    l_dets = [
        _det(5, *_project_front_px(far_red_flare, pose, side_y=-0.05), conf=0.85),
        _det(5, *_project_front_px(gate_red, pose, side_y=-0.05), conf=0.42),
        _det(7, *_project_front_px(gate_green, pose, side_y=-0.05), conf=0.38),
    ]
    r_dets = [
        _det(5, *_project_front_px(far_red_flare, pose, side_y=+0.05), conf=0.85),
        _det(5, *_project_front_px(gate_red, pose, side_y=+0.05), conf=0.42),
        _det(7, *_project_front_px(gate_green, pose, side_y=+0.05), conf=0.38),
    ]
    passer._det_cb('front_left', _msg(l_dets))
    passer._det_cb('front_right', _msg(r_dets))

    center = passer._triangulate_gate_center()
    assert center is not None
    assert center[0] == pytest.approx(11.7, abs=0.15)
    assert center[1] == pytest.approx(-4.5, abs=0.15)


def test_flare_bumper_rejects_out_of_bounds_gate_post_without_mono_fallthrough():
    # Yellow flare preset at (15.4, -9.9); robot at (18.0, -9.0) panning left at yaw=140°
    # sees the gate green post at (11.7, -3.9) misclassified as yellow_stick (cid=7)!
    pose = (18.0, -9.0, 1.15, 0.0, 0.0, 140.0)
    node = _FakeNode(pose=pose)
    now = [10.0]
    bumper = FlareBumper(
        node,
        {
            'flare_color': 'yellow',
            'flare_class_id': 7,
            'target_x': 15.4,
            'target_y': -9.9,
            'min_confidence': 0.28,
            'min_flare_x': 12.5,
            'max_flare_offset_from_preset': 4.5,
            'allow_any_stick_fallback': True,
        },
        clock=lambda: now[0],
        sleep=lambda dt: None,
    )

    gate_post = (11.7, -3.9, 1.15)
    l_det = _det(7, *_project_front_px(gate_post, pose, side_y=-0.05), conf=0.65)
    r_det = _det(7, *_project_front_px(gate_post, pose, side_y=+0.05), conf=0.65)
    bumper._det_cb('front_left', _msg([l_det]))
    bumper._det_cb('front_right', _msg([r_det]))

    # Must reject completely instead of falling through to monocular bearing!
    assert bumper._measure_flare_bearing_and_pos() is None


def test_flare_bumper_locks_misclassified_pole_within_prior_zone():
    # Yellow flare truly at (15.7, -9.5), preset at (15.4, -9.9), robot at (18.3, -9.4) facing -178°.
    # Weak zero-shot YOLO mislabels the yellow flare as gate_green_stick (cid=2, conf=0.35)!
    pose = (18.3, -9.4, 1.15, 0.0, 0.0, -178.0)
    node = _FakeNode(pose=pose)
    now = [10.0]
    bumper = FlareBumper(
        node,
        {
            'flare_color': 'yellow',
            'flare_class_id': 7,
            'target_x': 15.4,
            'target_y': -9.9,
            'min_confidence': 0.28,
            'min_flare_x': 12.5,
            'max_flare_offset_from_preset': 4.5,
            'allow_any_stick_fallback': True,
        },
        clock=lambda: now[0],
        sleep=lambda dt: None,
    )

    true_yellow = (15.7, -9.5, 1.15)
    l_det = _det(2, *_project_front_px(true_yellow, pose, side_y=-0.05), conf=0.35)
    r_det = _det(2, *_project_front_px(true_yellow, pose, side_y=+0.05), conf=0.35)
    bumper._det_cb('front_left', _msg([l_det]))
    bumper._det_cb('front_right', _msg([r_det]))

    meas = bumper._measure_flare_bearing_and_pos()
    assert meas is not None
    yaw, pos3d = meas
    assert pos3d is not None
    assert pos3d[0] == pytest.approx(15.7, abs=0.15)
    assert pos3d[1] == pytest.approx(-9.5, abs=0.15)
    assert abs(((yaw - (-177.8) + 180.0) % 360.0) - 180.0) < 3.0
