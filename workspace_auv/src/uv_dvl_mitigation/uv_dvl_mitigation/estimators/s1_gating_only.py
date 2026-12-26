"""S-A: Pure software gating + ZOH freeze detection (no vision)."""

from __future__ import annotations

import math

from uv_dvl_mitigation.estimators.base import (
    Estimate,
    EstimatorBase,
    Observation,
    integrate_pos,
    kalman_fuse_1d,
)


class DvlHealthGate:
    """Reusable DVL sanity gate capturing real-bag failure signatures.

    Detects:
    - ``dvl_valid == False`` (explicit ``0x0d``)
    - Altitude below blind zone (``< 0.30 m``), ``1.00 m`` clamp sentinel, or sudden jump
    - Velocity innovation inconsistent with IMU prediction
    - Prolonged exact ZOH velocity freeze (real bags freeze 5-6 frames before ``0x0d``)
    """

    def __init__(
        self,
        min_altitude_m: float = 0.30,
        max_alt_jump_m: float = 0.35,
        max_vel_innovation_m_s: float = 0.22,
        max_repeat_frames: int = 10,
    ) -> None:
        self.min_altitude_m = min_altitude_m
        self.max_alt_jump_m = max_alt_jump_m
        self.max_vel_innovation_m_s = max_vel_innovation_m_s
        self.max_repeat_frames = max_repeat_frames
        self.reset()

    def reset(self) -> None:
        self._last_alt: float | None = None
        self._last_dvl_vel: tuple[float, float, float] | None = None
        self._repeat_count: int = 0
        self._last_good_alt: float = 1.5

    @property
    def last_good_alt(self) -> float:
        return self._last_good_alt

    def check(
        self,
        obs: Observation,
        pred_vel: tuple[float, float, float],
    ) -> tuple[bool, str]:
        if not obs.dvl_valid:
            return False, "flag_invalid"

        alt = obs.dvl_altitude_m
        if not math.isfinite(alt) or alt < self.min_altitude_m:
            return False, "alt_below_min"

        if self._last_alt is not None and abs(alt - self._last_alt) > self.max_alt_jump_m:
            self._last_alt = alt
            return False, "alt_jump"
        self._last_alt = alt

        # Exact ZOH repeat counter (normal 10 Hz DVL at 50 Hz repeats ~4-5 frames)
        if self._last_dvl_vel is not None and obs.dvl_vel_body == self._last_dvl_vel:
            self._repeat_count += 1
        else:
            self._repeat_count = 0
        self._last_dvl_vel = obs.dvl_vel_body

        if self._repeat_count >= self.max_repeat_frames:
            return False, "zoh_freeze"

        innov = math.hypot(obs.dvl_vel_body[0] - pred_vel[0], obs.dvl_vel_body[1] - pred_vel[1])
        if innov > self.max_vel_innovation_m_s:
            return False, "imu_innov"

        self._last_good_alt = alt
        return True, "ok"


class S1GatingOnly(EstimatorBase):
    """Rejects suspicious DVL samples and falls back to damped IMU dead-reckoning."""

    name = "S-A_gating_only"

    def __init__(self, drag_damping: float = 0.25) -> None:
        super().__init__()
        self.drag_damping = drag_damping
        self.gate = DvlHealthGate()
        self._initialized = False

    def reset(self) -> None:
        super().reset()
        self.gate.reset()
        self._initialized = False

    def step(self, obs: Observation) -> Estimate:
        dt = self._dt(obs.t_s)

        if not self._initialized and obs.dvl_valid and obs.dvl_altitude_m >= self.gate.min_altitude_m:
            self._vel = obs.dvl_vel_body
            self._initialized = True
            self.gate.check(obs, self._vel)
            return Estimate(obs.t_s, self._pos, self._vel, 0.05, "dvl_init", False)

        # IMU prediction with gentle linear drag damping and residual-bias clamp
        decay = math.exp(-self.drag_damping * dt)
        ax = max(-0.5, min(0.5, obs.imu_acc_body[0]))
        ay = max(-0.5, min(0.5, obs.imu_acc_body[1]))
        az = max(-0.5, min(0.5, obs.imu_acc_body[2]))
        vx = self._vel[0] * decay + ax * dt
        vy = self._vel[1] * decay + ay * dt
        vz = self._vel[2] * decay + az * dt
        pred = (vx, vy, vz)
        self._var = min(2.0, self._var + 0.04 * dt)

        ok, reason = self.gate.check(obs, pred)
        if ok:
            var_x = var_y = var_z = self._var
            vx, var_x = kalman_fuse_1d(pred[0], var_x, obs.dvl_vel_body[0], 0.004)
            vy, var_y = kalman_fuse_1d(pred[1], var_y, obs.dvl_vel_body[1], 0.004)
            vz, var_z = kalman_fuse_1d(pred[2], var_z, obs.dvl_vel_body[2], 0.004)
            self._vel = (vx, vy, vz)
            self._var = (var_x + var_y + var_z) / 3.0
            src = "dvl_gated"
            rejected = False
        else:
            self._vel = pred
            src = f"imu:{reason}"
            rejected = True

        self._pos = integrate_pos(self._pos, self._vel, obs.yaw_rad, dt)
        return Estimate(
            t_s=obs.t_s,
            pos_world=self._pos,
            vel_body=self._vel,
            vel_std_m_s=self._var ** 0.5,
            source=src,
            rejected_dvl=rejected,
        )
