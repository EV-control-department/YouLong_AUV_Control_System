"""S-C: Downward stereo VO/VIO (depth from stereo disparity, no DVL-altitude dependency)."""

from __future__ import annotations

import math

import cv2
import numpy as np

from uv_dvl_mitigation.estimators.base import (
    CameraIntrinsics,
    Estimate,
    EstimatorBase,
    Observation,
    integrate_pos,
    kalman_fuse_1d,
)
from uv_dvl_mitigation.estimators.s1_gating_only import DvlHealthGate


class StereoDepthEstimator:
    """Estimates seabed altitude purely from downward stereo disparity."""

    def __init__(self, min_matches: int = 8) -> None:
        self.min_matches = min_matches

    def estimate_altitude(
        self,
        left_gray: np.ndarray | None,
        right_gray: np.ndarray | None,
        intrinsics: CameraIntrinsics,
        roi_mask: np.ndarray | None = None,
    ) -> tuple[float | None, float]:
        if left_gray is None or right_gray is None:
            return None, 0.0
        region = left_gray[roi_mask > 0] if roi_mask is not None else left_gray
        if region.size == 0 or float(region.std()) < 4.0 or float(region.mean()) < 8.0:
            return None, 0.0

        p0 = cv2.goodFeaturesToTrack(
            left_gray,
            maxCorners=100,
            qualityLevel=0.01,
            minDistance=10,
            blockSize=5,
            mask=roi_mask,
        )
        if p0 is None or len(p0) < self.min_matches:
            return None, 0.0

        p1, st, _ = cv2.calcOpticalFlowPyrLK(
            left_gray,
            right_gray,
            p0,
            None,
            winSize=(15, 15),
            maxLevel=2,
            criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 15, 0.03),
        )
        good = st.reshape(-1) == 1
        if int(good.sum()) < self.min_matches:
            return None, 0.0

        pts_l = p0[good].reshape(-1, 2)
        pts_r = p1[good].reshape(-1, 2)
        # Rectified horizontal stereo pair: disp = u_left - u_right > 0, |v_l - v_r| small
        dy = np.abs(pts_l[:, 1] - pts_r[:, 1])
        disp = pts_l[:, 0] - pts_r[:, 0]
        valid = (dy < 3.0) & (disp > 1.0) & (disp < 200.0)
        if int(valid.sum()) < self.min_matches:
            return None, 0.0

        med_disp = float(np.median(disp[valid]))
        alt_m = (intrinsics.fx * intrinsics.baseline_m) / max(med_disp, 1e-3)
        conf = float(np.clip(int(valid.sum()) / 40.0, 0.1, 1.0))
        return alt_m, conf


class S3StereoVio(EstimatorBase):
    """Stereo-visual-inertial estimator independent of ``dvl_altitude_m``."""

    name = "S-C_stereo_vio"

    def __init__(self, max_speed_m_s: float = 1.0, max_mad_px: float = 4.0) -> None:
        super().__init__()
        self.max_speed_m_s = max_speed_m_s
        self.max_mad_px = max_mad_px
        self.last_vision_valid: bool = False
        self.last_vision_reason: str = "init"
        self.gate = DvlHealthGate()
        self.stereo_depth = StereoDepthEstimator()
        self._prev_gray: np.ndarray | None = None
        self._prev_t: float | None = None
        self._last_stereo_alt: float = 1.5
        self._initialized = False

    def reset(self) -> None:
        super().reset()
        self.gate.reset()
        self.last_vision_valid = False
        self.last_vision_reason = "init"
        self._prev_gray = None
        self._prev_t = None
        self._last_stereo_alt = 1.5
        self._initialized = False

    def estimate_vo_velocity(
        self,
        obs: Observation,
    ) -> tuple[tuple[float, float] | None, float | None, float]:
        """Return ``(vel_xy, stereo_alt_m, confidence)`` and update ``last_vision_valid``."""
        self.last_vision_valid = False
        left = obs.down_left_gray
        right = obs.down_right_gray
        if left is None:
            self.last_vision_reason = "no_image"
            return None, None, 0.0
        if right is None:
            # Never fabricate monocular VO scaled by a hardcoded default altitude
            self.last_vision_reason = "no_right_image"
            return None, None, 0.0
        region = left[roi_mask > 0] if (roi_mask := obs.roi_mask) is not None else left
        if region.size == 0 or float(region.mean()) < 8.0:
            self._prev_gray = left
            self._prev_t = obs.t_s
            self.last_vision_reason = "too_dark"
            return None, None, 0.0
        if float(region.std()) < 4.0:
            self._prev_gray = left
            self._prev_t = obs.t_s
            self.last_vision_reason = "low_texture"
            return None, None, 0.0

        stereo_alt, depth_conf = self.stereo_depth.estimate_altitude(
            left, right, obs.intrinsics, roi_mask=obs.roi_mask
        )
        if stereo_alt is not None:
            self._last_stereo_alt = stereo_alt
        use_alt = stereo_alt if stereo_alt is not None else self._last_stereo_alt

        if self._prev_gray is None or self._prev_t is None:
            self._prev_gray = left
            self._prev_t = obs.t_s
            self.last_vision_reason = "warmup"
            return None, stereo_alt, 0.0

        dt = obs.t_s - self._prev_t
        if dt <= 1e-4:
            self.last_vision_reason = "bad_dt"
            return None, stereo_alt, 0.0

        p0 = cv2.goodFeaturesToTrack(
            self._prev_gray,
            maxCorners=120,
            qualityLevel=0.01,
            minDistance=10,
            blockSize=5,
            mask=obs.roi_mask,
        )
        if p0 is None or len(p0) < 8:
            self._prev_gray = left
            self._prev_t = obs.t_s
            self.last_vision_reason = "few_features"
            return None, stereo_alt, 0.0

        p1, st, _ = cv2.calcOpticalFlowPyrLK(
            self._prev_gray, left, p0, None, winSize=(15, 15), maxLevel=2
        )
        good = st.reshape(-1) == 1
        self._prev_gray = left
        self._prev_t = obs.t_s
        if int(good.sum()) < 8:
            self.last_vision_reason = "few_inliers"
            return None, stereo_alt, 0.0

        diff = (p1[good] - p0[good]).reshape(-1, 2)
        du = float(np.median(diff[:, 0]))
        dv = float(np.median(diff[:, 1]))
        mad = float(np.median(np.linalg.norm(diff - np.array([du, dv]), axis=1)))
        if mad > self.max_mad_px:
            self.last_vision_reason = "high_spread"
            return None, stereo_alt, 0.0

        wx, wy, _ = obs.imu_gyro_body
        du_trans = du - obs.intrinsics.fx * wx * dt
        dv_trans = dv - obs.intrinsics.fy * wy * dt

        vx_vo = +(dv_trans / max(obs.intrinsics.fy, 1.0)) * (use_alt / dt)
        vy_vo = -(du_trans / max(obs.intrinsics.fx, 1.0)) * (use_alt / dt)
        if not (math.isfinite(vx_vo) and math.isfinite(vy_vo)) or math.hypot(vx_vo, vy_vo) > self.max_speed_m_s:
            self.last_vision_reason = "speed_outlier"
            return None, stereo_alt, 0.0

        track_conf = float(np.clip(int(good.sum()) / 40.0, 0.1, 1.0))
        conf = track_conf * (depth_conf if stereo_alt is not None else 0.5)
        self.last_vision_valid = conf >= 0.20
        self.last_vision_reason = "ok" if self.last_vision_valid else "low_conf"
        return (vx_vo, vy_vo), stereo_alt, conf

    def step(self, obs: Observation) -> Estimate:
        dt = self._dt(obs.t_s)

        if not self._initialized and obs.dvl_valid and obs.dvl_altitude_m >= 0.30:
            self._vel = obs.dvl_vel_body
            self._initialized = True
            self.gate.check(obs, self._vel)
            self.estimate_vo_velocity(obs)
            return Estimate(obs.t_s, self._pos, self._vel, 0.05, "dvl_init", False)

        # IMU prediction
        decay = math.exp(-0.20 * dt)
        vx = self._vel[0] * decay + obs.imu_acc_body[0] * dt
        vy = self._vel[1] * decay + obs.imu_acc_body[1] * dt
        vz = self._vel[2] * decay + obs.imu_acc_body[2] * dt
        pred = (vx, vy, vz)
        self._var = min(2.0, self._var + 0.04 * dt)

        dvl_ok, reason = self.gate.check(obs, pred)
        vo_vel, stereo_alt, vo_conf = self.estimate_vo_velocity(obs)

        var_x = var_y = var_z = self._var
        src = f"imu:{reason}"
        rejected = not dvl_ok

        if vo_vel is not None and vo_conf >= 0.20:
            vo_var = 0.006 / max(vo_conf, 0.20)
            vx, var_x = kalman_fuse_1d(vx, var_x, vo_vel[0], vo_var)
            vy, var_y = kalman_fuse_1d(vy, var_y, vo_vel[1], vo_var)
            src = "vio"

        if dvl_ok:
            vx, var_x = kalman_fuse_1d(vx, var_x, obs.dvl_vel_body[0], 0.006)
            vy, var_y = kalman_fuse_1d(vy, var_y, obs.dvl_vel_body[1], 0.006)
            vz, var_z = kalman_fuse_1d(vz, var_z, obs.dvl_vel_body[2], 0.004)
            src = "dvl+vio" if vo_vel is not None else "dvl"

        self._vel = (vx, vy, vz)
        self._var = (var_x + var_y + var_z) / 3.0
        self._pos = integrate_pos(self._pos, self._vel, obs.yaw_rad, dt)

        return Estimate(
            t_s=obs.t_s,
            pos_world=self._pos,
            vel_body=self._vel,
            vel_std_m_s=self._var ** 0.5,
            source=src,
            rejected_dvl=rejected,
            extra={
                "vo_conf": vo_conf,
                "stereo_alt_m": -1.0 if stereo_alt is None else stereo_alt,
                "vision_valid": 1.0 if self.last_vision_valid else 0.0,
            },
        )
