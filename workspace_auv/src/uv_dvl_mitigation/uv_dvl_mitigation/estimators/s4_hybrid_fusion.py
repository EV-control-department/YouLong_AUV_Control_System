"""S-D: Hybrid adaptive fusion with DVL / OF / Stereo-VO / IMU consistency voting."""

from __future__ import annotations

import math

from uv_dvl_mitigation.estimators.base import (
    Estimate,
    EstimatorBase,
    Observation,
    integrate_pos,
    kalman_fuse_1d,
)
from uv_dvl_mitigation.estimators.s1_gating_only import DvlHealthGate
from uv_dvl_mitigation.estimators.s2_optical_flow import DownwardOpticalFlow
from uv_dvl_mitigation.estimators.s3_stereo_vio import S3StereoVio


class S4HybridFusion(EstimatorBase):
    """Cross-checks DVL against IMU, downward optical flow, and stereo VO.

    Specifically targets two opposite failure modes:
    - **False-lock DVL spike (``0x0f``):** DVL disagrees with both IMU and vision -> reject DVL.
    - **Turbidity / textureless seabed:** vision confidence drops -> fall back to gated DVL + IMU.
    """

    name = "S-D_hybrid_voting"

    def __init__(self, vote_thresh_m_s: float = 0.18) -> None:
        super().__init__()
        self.vote_thresh_m_s = vote_thresh_m_s
        self.gate = DvlHealthGate()
        self.flow = DownwardOpticalFlow(method="lk")
        self.vio = S3StereoVio()
        self._initialized = False

    def reset(self) -> None:
        super().reset()
        self.gate.reset()
        self.flow.reset()
        self.vio.reset()
        self._initialized = False

    def _dist(self, a: tuple[float, float], b: tuple[float, float]) -> float:
        return math.hypot(a[0] - b[0], a[1] - b[1])

    def step(self, obs: Observation) -> Estimate:
        dt = self._dt(obs.t_s)

        if not self._initialized and obs.dvl_valid and obs.dvl_altitude_m >= 0.30:
            self._vel = obs.dvl_vel_body
            self._initialized = True
            self.gate.check(obs, self._vel)
            self.flow.estimate_velocity(
                obs.down_left_gray,
                obs.t_s,
                obs.dvl_altitude_m,
                obs.imu_gyro_body,
                obs.intrinsics,
                roi_mask=obs.roi_mask,
            )
            self.vio.estimate_vo_velocity(obs)
            return Estimate(obs.t_s, self._pos, self._vel, 0.05, "dvl_init", False)

        # IMU predict
        decay = math.exp(-0.20 * dt)
        vx = self._vel[0] * decay + obs.imu_acc_body[0] * dt
        vy = self._vel[1] * decay + obs.imu_acc_body[1] * dt
        vz = self._vel[2] * decay + obs.imu_acc_body[2] * dt
        pred_xy = (vx, vy)
        self._var = min(2.0, self._var + 0.04 * dt)

        dvl_ok, reason = self.gate.check(obs, (vx, vy, vz))
        vo_vel, stereo_alt, vo_conf = self.vio.estimate_vo_velocity(obs)
        scale_alt = stereo_alt if stereo_alt is not None else (
            obs.dvl_altitude_m if dvl_ok else self.gate.last_good_alt
        )
        of_vel, of_conf = self.flow.estimate_velocity(
            obs.down_left_gray,
            obs.t_s,
            scale_alt,
            obs.imu_gyro_body,
            obs.intrinsics,
            roi_mask=obs.roi_mask,
        )

        # Consistency voting: if vision is healthy and agrees with IMU while DVL jumps, reject DVL
        rejected = not dvl_ok
        if dvl_ok:
            dvl_xy = (obs.dvl_vel_body[0], obs.dvl_vel_body[1])
            vis_candidates = []
            if vo_vel is not None and vo_conf >= 0.25:
                vis_candidates.append(vo_vel)
            if of_vel is not None and of_conf >= 0.30:
                vis_candidates.append(of_vel)
            if vis_candidates:
                d_dvl_vis = min(self._dist(dvl_xy, v) for v in vis_candidates)
                d_vis_imu = min(self._dist(v, pred_xy) for v in vis_candidates)
                if d_dvl_vis > self.vote_thresh_m_s and d_vis_imu < self.vote_thresh_m_s:
                    dvl_ok = False
                    rejected = True
                    reason = "vote_reject"

        var_x = var_y = var_z = self._var
        sources: list[str] = []

        if dvl_ok:
            vx, var_x = kalman_fuse_1d(vx, var_x, obs.dvl_vel_body[0], 0.004)
            vy, var_y = kalman_fuse_1d(vy, var_y, obs.dvl_vel_body[1], 0.004)
            vz, var_z = kalman_fuse_1d(vz, var_z, obs.dvl_vel_body[2], 0.004)
            sources.append("dvl")

        if vo_vel is not None and vo_conf >= 0.20:
            vo_var = (0.006 if not dvl_ok else 0.015) / max(vo_conf, 0.20)
            vx, var_x = kalman_fuse_1d(vx, var_x, vo_vel[0], vo_var)
            vy, var_y = kalman_fuse_1d(vy, var_y, vo_vel[1], vo_var)
            sources.append("vio")

        if of_vel is not None and of_conf >= 0.25:
            of_var = (0.008 if not dvl_ok else 0.025) / max(of_conf, 0.25)
            vx, var_x = kalman_fuse_1d(vx, var_x, of_vel[0], of_var)
            vy, var_y = kalman_fuse_1d(vy, var_y, of_vel[1], of_var)
            sources.append("of")

        self._vel = (vx, vy, vz)
        self._var = (var_x + var_y + var_z) / 3.0
        self._pos = integrate_pos(self._pos, self._vel, obs.yaw_rad, dt)

        src = "+".join(sources) if sources else f"imu:{reason}"
        return Estimate(
            t_s=obs.t_s,
            pos_world=self._pos,
            vel_body=self._vel,
            vel_std_m_s=self._var ** 0.5,
            source=src,
            rejected_dvl=rejected,
            extra={
                "of_conf": of_conf,
                "vo_conf": vo_conf,
                "vision_valid": 1.0 if (self.flow.last_valid or self.vio.last_vision_valid) else 0.0,
            },
        )
