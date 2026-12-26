"""S0: Pure DVL/INS baseline (no visual aid, no false-lock gating)."""

from __future__ import annotations

from uv_dvl_mitigation.estimators.base import Estimate, EstimatorBase, Observation, integrate_pos


class S0Baseline(EstimatorBase):
    """Trusts ``obs.dvl_valid`` unconditionally and integrates body velocity."""

    name = "S0_dvl_baseline"

    def step(self, obs: Observation) -> Estimate:
        dt = self._dt(obs.t_s)
        if obs.dvl_valid:
            self._vel = obs.dvl_vel_body
            self._var = 0.0025
            src = "dvl"
            rejected = False
        else:
            # Mimics real INS dead-reckoning with held velocity during 0x0d
            self._var = min(1.0, self._var + 0.05 * dt)
            src = "dvl_hold"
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
