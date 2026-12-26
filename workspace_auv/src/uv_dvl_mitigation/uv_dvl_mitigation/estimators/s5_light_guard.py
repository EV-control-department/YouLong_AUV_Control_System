"""S-E: Light-touch DVL anomaly guard with online PoolFloorMap-scaled optical flow.

Design philosophy (validated on real AUV sessions 001313, 004354, 001800):
- Healthy DVL (95%+ of time): 100% pass-through (zero optical-flow bias mixing),
  silently learning ``Z_floor(x, y) = depth + dvl_altitude * cos(r) * cos(p)``.
- Lock-free anomaly detection: intercepts only clear-cut faults (``0x0d``,
  ``nav_gap`` timeout, ``alt < 0.30 m``, ``|alt - h_map|`` mismatch, raw DVL
  step-jump velocity spike, or prolonged ZOH freeze while moving). Never compares
  against decaying velocity -> zero self-sustaining lockout.
- DVL-free optical-flow takeover: during severe faults or prolonged ``0x0d``
  (>= 0.25 s), scales monocular optical flow using ``h_map = Z_floor(x, y) - depth``
  (never trusting potentially corrupted ``dvl_altitude``), active only within
  ``0.25 <= h_map <= 2.5 m``.
"""

from __future__ import annotations

import math

import numpy as np

from uv_dvl_mitigation.estimators.base import Estimate, EstimatorBase, Observation, integrate_pos
from uv_dvl_mitigation.estimators.pool_floor_map import PoolFloorMap
from uv_dvl_mitigation.estimators.s2_optical_flow import DownwardOpticalFlow


class S5LightGuard(EstimatorBase):
    """Minimally invasive DVL guard with online pool-floor depth map and standby optical flow."""

    name = "S-E_light_guard"

    def __init__(
        self,
        R_bc: np.ndarray | None = None,
        t_bc: np.ndarray | None = None,
        cell_size_m: float = 1.0,
        min_alt_m: float = 0.30,
        alt_map_tol_m: float = 0.45,
        vel_step_thresh_m_s: float = 0.25,
        nav_gap_timeout_s: float = 0.15,
        short_0x0d_hold_s: float = 0.25,
        max_of_alt_m: float = 2.50,
        of_cross_check_max_age_s: float = 0.10,
        of_cross_check_max_streak: int = 3,
    ) -> None:
        super().__init__()
        self.floor_map = PoolFloorMap(cell_size_m=cell_size_m)
        self.flow = DownwardOpticalFlow(method="lk", R_bc=R_bc, t_bc=t_bc)
        self.min_alt_m = min_alt_m
        self.alt_map_tol_m = alt_map_tol_m
        self.vel_step_thresh_m_s = vel_step_thresh_m_s
        self.nav_gap_timeout_s = nav_gap_timeout_s
        self.short_0x0d_hold_s = short_0x0d_hold_s
        self.max_of_alt_m = max_of_alt_m
        self.of_cross_check_max_age_s = of_cross_check_max_age_s
        self.of_cross_check_max_streak = of_cross_check_max_streak
        self.reset()

    def reset(self) -> None:
        super().reset()
        self.floor_map.reset()
        self.flow.reset()
        self._last_ins_t: float | None = None
        self._initialized: bool = False
        self._prev_raw_dvl: tuple[float, float, float] | None = None
        self._prev_raw_alt: float | None = None
        self._last_good_alt: float | None = None
        self._repeat_count: int = 0
        self._in_0x0d_since: float | None = None
        self._recovery_streak: int = 0
        self._smooth_raw_streak: int = 0
        self._was_spike: bool = False
        self._spike_start_t: float | None = None
        self._spike_raw_vel: tuple[float, float] | None = None
        self._last_of_vel: tuple[float, float] | None = None
        self._last_of_conf: float = 0.0
        self._last_of_t: float = -1e9

    def step(self, obs: Observation) -> Estimate:
        dt = self._dt(obs.t_s)
        has_dvl = obs.has_dvl
        if has_dvl:
            self._last_ins_t = obs.t_s

        ins_gap = (self._last_ins_t is None) or ((obs.t_s - self._last_ins_t) > self.nav_gap_timeout_s)

        # Query PoolFloorMap for independent altitude h_map = Z_floor(x, y) - depth
        h_map = self.floor_map.predict_altitude(self._pos[0], self._pos[1], obs.depth_m)

        # Scale optical flow using h_map whenever available (fallback to last healthy alt if depth_m omitted)
        if h_map is not None:
            scale_alt: float | None = h_map
        elif has_dvl and obs.dvl_valid and obs.dvl_altitude_m >= 0.35:
            scale_alt = obs.dvl_altitude_m
        else:
            scale_alt = self._last_good_alt

        # Standby optical flow runs in background to stay warm and cross-check spikes/freezes
        if obs.down_left_gray is not None and scale_alt is not None and 0.25 <= scale_alt <= self.max_of_alt_m:
            of_vel, of_conf = self.flow.estimate_velocity(
                obs.down_left_gray,
                obs.t_s,
                scale_alt,
                obs.imu_gyro_body,
                obs.intrinsics,
                roi_mask=obs.roi_mask,
            )
            if of_vel is not None and of_conf >= 0.30:
                self._last_of_vel = of_vel
                self._last_of_conf = of_conf
                self._last_of_t = obs.t_s

        of_fresh = (self._last_of_vel is not None) and ((obs.t_s - self._last_of_t) <= 0.35)

        if not self._initialized:
            if has_dvl and obs.dvl_valid and obs.dvl_altitude_m >= self.min_alt_m:
                self._vel = obs.dvl_vel_body
                self._prev_raw_dvl = obs.dvl_vel_body
                self._prev_raw_alt = obs.dvl_altitude_m
                self._last_good_alt = obs.dvl_altitude_m
                self._initialized = True
                self.floor_map.update(
                    self._pos[0],
                    self._pos[1],
                    obs.depth_m,
                    obs.dvl_altitude_m,
                    obs.roll_rad,
                    obs.pitch_rad,
                )
                return Estimate(
                    t_s=obs.t_s,
                    pos_world=self._pos,
                    vel_body=self._vel,
                    vel_std_m_s=0.05,
                    source="dvl_init",
                    rejected_dvl=False,
                    extra={"vision_valid": 1.0 if of_fresh else 0.0, "has_floor_map": 1.0 if self.floor_map.has_map else 0.0},
                )
            return Estimate(obs.t_s, self._pos, self._vel, 0.2, "wait_init", False)

        # Camera-only step (between INS packets or during nav_gap timeout)
        if not has_dvl:
            if not ins_gap:
                self._pos = integrate_pos(self._pos, self._vel, obs.yaw_rad, dt)
                return Estimate(
                    t_s=obs.t_s,
                    pos_world=self._pos,
                    vel_body=self._vel,
                    vel_std_m_s=self._var ** 0.5,
                    source="cam_standby",
                    rejected_dvl=False,
                    extra={"vision_valid": 1.0 if of_fresh else 0.0},
                )
            if of_fresh and scale_alt is not None and scale_alt <= self.max_of_alt_m:
                assert self._last_of_vel is not None
                self._vel = (self._last_of_vel[0], self._last_of_vel[1], 0.0)
                self._var = 0.02
                src = "of_bridge:nav_gap"
            else:
                decay = math.exp(-0.15 * dt)
                self._vel = (self._vel[0] * decay, self._vel[1] * decay, 0.0)
                self._var = min(1.0, self._var + 0.05 * dt)
                src = "coast:nav_gap"
            self._pos = integrate_pos(self._pos, self._vel, obs.yaw_rad, dt)
            return Estimate(
                t_s=obs.t_s,
                pos_world=self._pos,
                vel_body=self._vel,
                vel_std_m_s=self._var ** 0.5,
                source=src,
                rejected_dvl=True,
                extra={"vision_valid": 1.0 if of_fresh else 0.0},
            )

        # --- INS/DVL packet arrived: lock-free anomaly check ---
        reason = "ok"
        severe = False

        if not obs.dvl_valid:
            reason = "flag_invalid"
            if self._in_0x0d_since is None:
                self._in_0x0d_since = obs.t_s
            if (obs.t_s - self._in_0x0d_since) >= self.short_0x0d_hold_s:
                severe = True
            self._recovery_streak = 0
        else:
            alt = obs.dvl_altitude_m
            alt_bad = (not math.isfinite(alt)) or (alt < self.min_alt_m)
            alt_mismatch = (
                (h_map is not None)
                and (h_map < 2.8)
                and (abs(alt - h_map) > self.alt_map_tol_m)
            )
            alt_jump = (
                (self._prev_raw_alt is not None)
                and ((h_map is None) or (h_map < 2.8))
                and (abs(alt - self._prev_raw_alt) > 0.45)
                and ((h_map is None) or (abs(alt - h_map) > 0.30))
            )

            # Lock-free step-to-step raw DVL velocity jump check
            # Use a tighter threshold specifically on the recovery edge (0x0d -> 0x0f)
            dv_step = 0.0
            if self._prev_raw_dvl is not None:
                dv_step = math.hypot(
                    obs.dvl_vel_body[0] - self._prev_raw_dvl[0],
                    obs.dvl_vel_body[1] - self._prev_raw_dvl[1],
                )
            if dv_step < 0.08:
                self._smooth_raw_streak += 1
            else:
                self._smooth_raw_streak = 0
            step_thresh = 0.18 if (self._in_0x0d_since is not None) else self.vel_step_thresh_m_s
            vel_spike = dv_step > step_thresh
            if self._was_spike and vel_spike:
                d_to_guarded = math.hypot(
                    obs.dvl_vel_body[0] - self._vel[0],
                    obs.dvl_vel_body[1] - self._vel[1],
                )
                if d_to_guarded <= 0.18:
                    vel_spike = False

            # Camera-free plateau guard: keep rejecting a constant false-lock spike
            # while its magnitude stays near the initial jumped velocity.
            if (
                (not vel_spike)
                and self._was_spike
                and self._spike_raw_vel is not None
                and self._spike_start_t is not None
                and (obs.t_s - self._spike_start_t) <= 0.80
            ):
                d_to_spike = math.hypot(
                    obs.dvl_vel_body[0] - self._spike_raw_vel[0],
                    obs.dvl_vel_body[1] - self._spike_raw_vel[1],
                )
                d_to_guarded = math.hypot(
                    obs.dvl_vel_body[0] - self._vel[0],
                    obs.dvl_vel_body[1] - self._vel[1],
                )
                if d_to_spike <= 0.15 and d_to_guarded > 0.25:
                    vel_spike = True

            # Also catch spike contradicting freshly-measured optical flow (never locks out sustained smooth cruise)
            of_very_fresh = (
                self._last_of_vel is not None
                and (obs.t_s - self._last_of_t) <= self.of_cross_check_max_age_s
            )
            if (
                (not vel_spike)
                and of_very_fresh
                and self._smooth_raw_streak < self.of_cross_check_max_streak
                and (scale_alt is not None)
                and (scale_alt <= self.max_of_alt_m)
            ):
                assert self._last_of_vel is not None
                d_dvl_of = math.hypot(
                    obs.dvl_vel_body[0] - self._last_of_vel[0],
                    obs.dvl_vel_body[1] - self._last_of_vel[1],
                )
                d_dvl_last = math.hypot(
                    obs.dvl_vel_body[0] - self._vel[0],
                    obs.dvl_vel_body[1] - self._vel[1],
                )
                if d_dvl_of > 0.25 and d_dvl_last > 0.18:
                    vel_spike = True

            # Multi-tick false-lock plateau guard & clean falling-edge recovery
            if self._was_spike and self._spike_start_t is not None:
                if (
                    (not vel_spike)
                    and self._last_of_vel is not None
                    and self._last_of_t > self._spike_start_t
                    and (obs.t_s - self._last_of_t) <= 0.35
                    and (obs.t_s - self._spike_start_t) <= 1.5
                    and (scale_alt is not None)
                    and (scale_alt <= self.max_of_alt_m)
                ):
                    d_dvl_of = math.hypot(
                        obs.dvl_vel_body[0] - self._last_of_vel[0],
                        obs.dvl_vel_body[1] - self._last_of_vel[1],
                    )
                    d_dvl_last = math.hypot(
                        obs.dvl_vel_body[0] - self._vel[0],
                        obs.dvl_vel_body[1] - self._vel[1],
                    )
                    if d_dvl_of > 0.25 and d_dvl_last > 0.18:
                        vel_spike = True
                elif vel_spike and of_fresh and (self._last_of_vel is not None):
                    d_dvl_of = math.hypot(
                        obs.dvl_vel_body[0] - self._last_of_vel[0],
                        obs.dvl_vel_body[1] - self._last_of_vel[1],
                    )
                    if d_dvl_of < 0.15:
                        vel_spike = False

            # Prolonged ZOH freeze confirmed by optical flow showing motion
            if self._prev_raw_dvl is not None and obs.dvl_vel_body == self._prev_raw_dvl:
                self._repeat_count += 1
            else:
                self._repeat_count = 0
            zoh_moving = False
            if self._repeat_count >= 12 and of_fresh and (scale_alt is not None) and (scale_alt <= self.max_of_alt_m):
                assert self._last_of_vel is not None
                of_speed = math.hypot(self._last_of_vel[0], self._last_of_vel[1])
                d_dvl_of = math.hypot(
                    obs.dvl_vel_body[0] - self._last_of_vel[0],
                    obs.dvl_vel_body[1] - self._last_of_vel[1],
                )
                if of_speed > 0.05 and d_dvl_of > 0.08:
                    zoh_moving = True

            if alt_bad:
                reason, severe = "alt_blind", True
                self._was_spike = True
                self._recovery_streak = 0
            elif alt_mismatch:
                reason, severe = "alt_map_mismatch", True
                self._was_spike = True
                self._recovery_streak = 0
            elif alt_jump:
                reason, severe = "alt_jump", True
                self._was_spike = True
                self._recovery_streak = 0
            elif vel_spike:
                if not self._was_spike:
                    self._spike_start_t = obs.t_s
                    self._spike_raw_vel = (obs.dvl_vel_body[0], obs.dvl_vel_body[1])
                reason, severe = "vel_spike", True
                self._was_spike = True
                self._recovery_streak = 0
            elif zoh_moving:
                reason, severe = "zoh_moving", True
                self._recovery_streak = 0
            else:
                if self._was_spike:
                    self._recovery_streak += 1
                    if self._recovery_streak < 2:
                        reason, severe = "spike_settle", True
                    else:
                        self._was_spike = False
                        self._spike_start_t = None
                        self._spike_raw_vel = None
                        self._in_0x0d_since = None
                else:
                    self._in_0x0d_since = None

            self._prev_raw_dvl = obs.dvl_vel_body
            self._prev_raw_alt = alt

        # --- Output arbitration ---
        if reason == "ok":
            # 100% pure DVL pass-through during healthy operation
            self._vel = obs.dvl_vel_body
            self._var = 0.0025
            self._last_good_alt = obs.dvl_altitude_m
            self.floor_map.update(
                self._pos[0],
                self._pos[1],
                obs.depth_m,
                obs.dvl_altitude_m,
                obs.roll_rad,
                obs.pitch_rad,
            )
            rejected = False
            src = "dvl_pass"
        else:
            rejected = True
            if severe and of_fresh and (scale_alt is not None) and (scale_alt <= self.max_of_alt_m):
                assert self._last_of_vel is not None
                self._vel = (self._last_of_vel[0], self._last_of_vel[1], 0.0)
                self._var = 0.015 / max(self._last_of_conf, 0.30)
                src = f"of_guard:{reason}"
            else:
                decay = math.exp(-0.10 * dt)
                self._vel = (self._vel[0] * decay, self._vel[1] * decay, 0.0)
                self._var = min(1.0, self._var + 0.04 * dt)
                src = f"hold:{reason}"

        self._pos = integrate_pos(self._pos, self._vel, obs.yaw_rad, dt)
        extra = {
            "of_conf": self._last_of_conf if of_fresh else 0.0,
            "vision_valid": 1.0 if of_fresh else 0.0,
            "has_floor_map": 1.0 if self.floor_map.has_map else 0.0,
        }
        if h_map is not None:
            extra["h_map_m"] = h_map
        return Estimate(
            t_s=obs.t_s,
            pos_world=self._pos,
            vel_body=self._vel,
            vel_std_m_s=self._var ** 0.5,
            source=src,
            rejected_dvl=rejected,
            extra=extra,
        )
