"""Common interfaces and lightweight math helpers for DVL mitigation estimators."""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
import math

import numpy as np


@dataclass(frozen=True)
class CameraIntrinsics:
    """Pinhole intrinsics for a downward-facing (optionally stereo) camera."""

    fx: float = 320.0
    fy: float = 320.0
    cx: float = 160.0
    cy: float = 120.0
    baseline_m: float = 0.12  # stereo baseline along body +y (camera +u)


@dataclass(frozen=True)
class Observation:
    """One synchronized step of sensor inputs fed to every estimator."""

    t_s: float
    # Potentially faulted DVL inputs
    dvl_vel_body: tuple[float, float, float]
    dvl_altitude_m: float
    dvl_valid: bool
    # IMU inputs (body frame, SI)
    imu_acc_body: tuple[float, float, float] = (0.0, 0.0, 0.0)
    imu_gyro_body: tuple[float, float, float] = (0.0, 0.0, 0.0)
    # Optional attitude (rad) and pressure depth (m, positive down)
    yaw_rad: float = 0.0
    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    depth_m: float | None = None
    # False on camera-only steps during an INS/DVL dropout (nav_gap)
    has_dvl: bool = True
    # Optional downward grayscale images (uint8 HxW) and seabed ROI mask
    down_left_gray: np.ndarray | None = None
    down_right_gray: np.ndarray | None = None
    roi_mask: np.ndarray | None = None
    intrinsics: CameraIntrinsics = field(default_factory=CameraIntrinsics)


def default_seabed_mask(shape: tuple[int, int]) -> np.ndarray:
    """Mask out self-occluding hull/thruster regions seen in Stonefish down_cam.

    Keeps the upper-center seabed band and masks out the bottom 26% (hull/frame
    corners) and rightmost 8% edge artifact.
    """
    h, w = shape[:2]
    mask = np.zeros((h, w), dtype=np.uint8)
    y_end = int(round(h * 0.74))
    x_end = int(round(w * 0.92))
    mask[:y_end, :x_end] = 255
    return mask


@dataclass(frozen=True)
class Estimate:
    """Uniform output returned by every estimator for apples-to-apples scoring."""

    t_s: float
    pos_world: tuple[float, float, float]
    vel_body: tuple[float, float, float]
    vel_std_m_s: float
    source: str  # e.g. "dvl", "imu", "of", "vio", "hybrid", "dvl_gated"
    rejected_dvl: bool
    extra: dict[str, float] = field(default_factory=dict)


def body_to_world_xy(vx: float, vy: float, yaw_rad: float) -> tuple[float, float]:
    c = math.cos(yaw_rad)
    s = math.sin(yaw_rad)
    return (c * vx - s * vy, s * vx + c * vy)


def integrate_pos(
    pos: tuple[float, float, float],
    vel_body: tuple[float, float, float],
    yaw_rad: float,
    dt: float,
) -> tuple[float, float, float]:
    wx, wy = body_to_world_xy(vel_body[0], vel_body[1], yaw_rad)
    return (pos[0] + wx * dt, pos[1] + wy * dt, pos[2] + vel_body[2] * dt)


def kalman_fuse_1d(est: float, var_est: float, meas: float, var_meas: float) -> tuple[float, float]:
    gain = var_est / max(var_est + var_meas, 1e-12)
    return est + gain * (meas - est), max(1e-6, (1.0 - gain) * var_est)


class EstimatorBase(ABC):
    """Base class implemented by S0, S-A, S-B, S-C, and S-D."""

    name: str = "base"

    def __init__(self) -> None:
        self._last_t: float | None = None
        self._pos: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._vel: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._var: float = 0.01

    def reset(self) -> None:
        self._last_t = None
        self._pos = (0.0, 0.0, 0.0)
        self._vel = (0.0, 0.0, 0.0)
        self._var = 0.01

    def _dt(self, t_s: float) -> float:
        if self._last_t is None:
            self._last_t = t_s
            return 0.0
        dt = max(0.0, min(0.5, t_s - self._last_t))
        self._last_t = t_s
        return dt

    @abstractmethod
    def step(self, obs: Observation) -> Estimate:
        """Process one observation and return the updated state estimate."""
