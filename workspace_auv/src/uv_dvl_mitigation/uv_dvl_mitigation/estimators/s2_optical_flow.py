"""S-B: Downward optical flow + gyro derotation + gated DVL-altitude scaling."""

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


class DownwardOpticalFlow:
    """Computes body-frame (vx, vy) from consecutive downward grayscale frames.

    Convention (camera optical axis = body +z down, image +u = body +y right,
    image +v = body -x aft):
    - Pure forward motion ``+vx`` shifts static seabed pixels by ``+dv``.
    - Pure starboard motion ``+vy`` shifts static seabed pixels by ``-du``.
    """

    def __init__(
        self,
        method: str = "lk",
        min_inliers: int = 8,
        min_std: float = 4.0,
        min_mean: float = 8.0,
        max_speed_m_s: float = 1.0,
        max_mad_px: float = 4.0,
        R_bc: np.ndarray | None = None,
        t_bc: np.ndarray | None = None,
    ) -> None:
        self.method = method
        self.min_inliers = min_inliers
        self.min_std = min_std
        self.min_mean = min_mean
        self.max_speed_m_s = max_speed_m_s
        self.max_mad_px = max_mad_px
        self.R_bc = np.eye(3, dtype=np.float64) if R_bc is None else np.asarray(R_bc, dtype=np.float64)
        self.R_cb = self.R_bc.T
        self.t_bc = np.zeros(3, dtype=np.float64) if t_bc is None else np.asarray(t_bc, dtype=np.float64)
        self._has_extrinsics = (R_bc is not None) or (t_bc is not None)
        self.last_valid: bool = False
        self.last_reason: str = "init"
        self._prev_gray: np.ndarray | None = None
        self._prev_t: float | None = None

    def reset(self) -> None:
        self._prev_gray = None
        self._prev_t = None
        self.last_valid = False
        self.last_reason = "init"

    def estimate_velocity(
        self,
        gray: np.ndarray | None,
        t_s: float,
        altitude_m: float,
        gyro_body: tuple[float, float, float],
        intrinsics: CameraIntrinsics,
        roi_mask: np.ndarray | None = None,
    ) -> tuple[tuple[float, float] | None, float]:
        """Return ``((vx_body, vy_body), confidence in [0, 1])`` and update ``last_valid``."""
        self.last_valid = False
        if gray is None or gray.ndim != 2:
            self.last_reason = "no_image"
            return None, 0.0
        if altitude_m < 0.05:
            self.last_reason = "bad_altitude"
            return None, 0.0

        # Evaluate contrast inside the unmasked seabed ROI when provided
        region = gray[roi_mask > 0] if roi_mask is not None else gray
        if region.size == 0 or float(region.mean()) < self.min_mean:
            self._prev_gray = gray
            self._prev_t = t_s
            self.last_reason = "too_dark"
            return None, 0.0
        if float(region.std()) < self.min_std:
            self._prev_gray = gray
            self._prev_t = t_s
            self.last_reason = "low_texture"
            return None, 0.0

        if self._prev_gray is None or self._prev_t is None:
            self._prev_gray = gray
            self._prev_t = t_s
            self.last_reason = "warmup"
            return None, 0.0

        dt = t_s - self._prev_t
        if dt <= 1e-4:
            self.last_reason = "bad_dt"
            return None, 0.0

        if self.method == "farneback":
            flow = cv2.calcOpticalFlowFarneback(
                self._prev_gray, gray, None, 0.5, 3, 15, 3, 5, 1.2, 0
            )
            valid_px = (roi_mask > 0) if roi_mask is not None else np.ones(gray.shape, dtype=bool)
            du = float(np.median(flow[..., 0][valid_px]))
            dv = float(np.median(flow[..., 1][valid_px]))
            spread = float(np.std(flow[..., 0][valid_px]) + np.std(flow[..., 1][valid_px]))
            if spread > 12.0:
                self._prev_gray = gray
                self._prev_t = t_s
                self.last_reason = "high_spread"
                return None, 0.0
            conf = float(np.clip(1.0 / (1.0 + 0.15 * spread), 0.1, 0.9))
        else:
            p0 = cv2.goodFeaturesToTrack(
                self._prev_gray,
                maxCorners=120,
                qualityLevel=0.01,
                minDistance=10,
                blockSize=5,
                mask=roi_mask,
            )
            if p0 is None or len(p0) < self.min_inliers:
                self._prev_gray = gray
                self._prev_t = t_s
                self.last_reason = "few_features"
                return None, 0.0
            p1, st, _ = cv2.calcOpticalFlowPyrLK(
                self._prev_gray,
                gray,
                p0,
                None,
                winSize=(15, 15),
                maxLevel=2,
                criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 15, 0.03),
            )
            good = st.reshape(-1) == 1
            if int(good.sum()) < self.min_inliers:
                self._prev_gray = gray
                self._prev_t = t_s
                self.last_reason = "few_inliers"
                return None, 0.0
            pts0 = p0[good].reshape(-1, 2)
            diff = (p1[good] - p0[good]).reshape(-1, 2)
            wb = np.asarray(gyro_body, dtype=np.float64)
            wc = self.R_cb @ wb
            # Per-feature rotational optical-flow compensation in camera frame:
            # rotated image axes (+u = +Y_c, +v = -X_c, optical axis = +Z_c)
            # v_pt = -wc x [x_n, y_n, 1] * Z_c => subtract rotational pixel shift.
            yn = (pts0[:, 0] - intrinsics.cx) / max(intrinsics.fx, 1.0)
            xn = -(pts0[:, 1] - intrinsics.cy) / max(intrinsics.fy, 1.0)
            z_term = wc[1] * xn - wc[0] * yn
            du_rot = intrinsics.fx * (wc[0] - wc[2] * xn + yn * z_term) * dt
            dv_rot = intrinsics.fy * (wc[1] + wc[2] * yn - xn * z_term) * dt
            diff_trans = np.column_stack([diff[:, 0] - du_rot, diff[:, 1] - dv_rot])
            du_trans = float(np.median(diff_trans[:, 0]))
            dv_trans = float(np.median(diff_trans[:, 1]))
            inlier_ratio = float(good.sum()) / float(len(p0))
            mad = float(np.median(np.linalg.norm(diff_trans - np.array([du_trans, dv_trans]), axis=1)))
            if mad > self.max_mad_px:
                self._prev_gray = gray
                self._prev_t = t_s
                self.last_reason = "high_spread"
                return None, 0.0
            conf = float(np.clip(inlier_ratio * (1.0 / (1.0 + 0.2 * mad)), 0.0, 1.0))

        self._prev_gray = gray
        self._prev_t = t_s

        wb = np.asarray(gyro_body, dtype=np.float64)
        wc = self.R_cb @ wb
        if self.method == "farneback":
            # Small-angle gyro derotation at image center (subtract rotational shift)
            du_trans = du - intrinsics.fx * float(wc[0]) * dt
            dv_trans = dv - intrinsics.fy * float(wc[1]) * dt

        if self._has_extrinsics:
            z_c = altitude_m / max(float(self.R_bc[2, 2]), 0.5)
            vc_x = +(dv_trans / max(intrinsics.fy, 1.0)) * (z_c / dt)
            vc_y = -(du_trans / max(intrinsics.fx, 1.0)) * (z_c / dt)
            vc_z = -(float(self.R_bc[2, 0]) * vc_x + float(self.R_bc[2, 1]) * vc_y) / max(
                float(self.R_bc[2, 2]), 0.5
            )
            vb = self.R_bc @ np.array([vc_x, vc_y, vc_z]) - np.cross(wb, self.t_bc)
            vx_body, vy_body = float(vb[0]), float(vb[1])
        else:
            vx_body = +(dv_trans / max(intrinsics.fy, 1.0)) * (altitude_m / dt)
            vy_body = -(du_trans / max(intrinsics.fx, 1.0)) * (altitude_m / dt)

        # Physical speed sanity gate (mirrors DVL invalid flag)
        if not (math.isfinite(vx_body) and math.isfinite(vy_body)) or math.hypot(vx_body, vy_body) > self.max_speed_m_s:
            self.last_reason = "speed_outlier"
            return None, 0.0

        self.last_valid = True
        self.last_reason = "ok"
        return (vx_body, vy_body), conf


class S2OpticalFlow(EstimatorBase):
    """Adaptive EKF fusing gated DVL with downward optical flow scaled by altitude."""

    name = "S-B_optical_flow"

    def __init__(self, method: str = "lk") -> None:
        super().__init__()
        self.gate = DvlHealthGate()
        self.flow = DownwardOpticalFlow(method=method)
        self._initialized = False

    def reset(self) -> None:
        super().reset()
        self.gate.reset()
        self.flow.reset()
        self._initialized = False

    def step(self, obs: Observation) -> Estimate:
        dt = self._dt(obs.t_s)

        if not self._initialized and obs.dvl_valid and obs.dvl_altitude_m >= self.gate.min_altitude_m:
            self._vel = obs.dvl_vel_body
            self._initialized = True
            self.gate.check(obs, self._vel)
            if obs.down_left_gray is not None:
                self.flow.estimate_velocity(
                    obs.down_left_gray,
                    obs.t_s,
                    obs.dvl_altitude_m,
                    obs.imu_gyro_body,
                    obs.intrinsics,
                    roi_mask=obs.roi_mask,
                )
            return Estimate(obs.t_s, self._pos, self._vel, 0.05, "dvl_init", False)

        # IMU predict
        decay = math.exp(-0.20 * dt)
        vx = self._vel[0] * decay + obs.imu_acc_body[0] * dt
        vy = self._vel[1] * decay + obs.imu_acc_body[1] * dt
        vz = self._vel[2] * decay + obs.imu_acc_body[2] * dt
        pred = (vx, vy, vz)
        self._var = min(2.0, self._var + 0.04 * dt)

        # Check DVL health
        dvl_ok, reason = self.gate.check(obs, pred)
        scale_alt = obs.dvl_altitude_m if dvl_ok else self.gate.last_good_alt

        # Optical flow update
        of_vel, of_conf = self.flow.estimate_velocity(
            obs.down_left_gray,
            obs.t_s,
            scale_alt,
            obs.imu_gyro_body,
            obs.intrinsics,
            roi_mask=obs.roi_mask,
        )

        var_x = var_y = var_z = self._var
        src = "imu"
        rejected = not dvl_ok

        if dvl_ok:
            vx, var_x = kalman_fuse_1d(vx, var_x, obs.dvl_vel_body[0], 0.004)
            vy, var_y = kalman_fuse_1d(vy, var_y, obs.dvl_vel_body[1], 0.004)
            vz, var_z = kalman_fuse_1d(vz, var_z, obs.dvl_vel_body[2], 0.004)
            src = "dvl"

        if of_vel is not None and of_conf >= 0.25:
            # Lower measurement noise when DVL is out and visual confidence is high
            of_var = (0.008 if not dvl_ok else 0.025) / max(of_conf, 0.25)
            vx, var_x = kalman_fuse_1d(vx, var_x, of_vel[0], of_var)
            vy, var_y = kalman_fuse_1d(vy, var_y, of_vel[1], of_var)
            src = "dvl+of" if dvl_ok else "of"

        self._vel = (vx, vy, vz)
        self._var = (var_x + var_y + var_z) / 3.0
        self._pos = integrate_pos(self._pos, self._vel, obs.yaw_rad, dt)

        return Estimate(
            t_s=obs.t_s,
            pos_world=self._pos,
            vel_body=self._vel,
            vel_std_m_s=self._var ** 0.5,
            source=src if (dvl_ok or of_vel is not None) else f"imu:{reason}",
            rejected_dvl=rejected,
            extra={
                "of_conf": of_conf,
                "scale_alt_m": scale_alt,
                "vision_valid": 1.0 if (self.flow.last_valid and of_conf >= 0.25) else 0.0,
            },
        )
