"""Deterministic fault & visual-degradation scenarios for controlled ablation."""

from __future__ import annotations

from dataclasses import dataclass
import math
import random

import cv2
import numpy as np


@dataclass(frozen=True)
class FaultScenario:
    """Parameters defining one controlled experiment scenario."""

    name: str
    description: str
    seed: int = 42
    # Standard 0x0d dropout + ZOH pre-freeze
    dropout_enabled: bool = False
    dropout_rate_hz: float = 0.28
    lead_freeze_s: float = 0.10
    dropout_dur_range_s: tuple[float, float] = (0.20, 0.55)
    alt_clamp_prob: float = 0.06
    # Recovery spike (0x0d -> 0x0f)
    recovery_spike_prob: float = 0.05
    # Low-altitude false-lock spike (0x0f with fake velocity + optional low alt drop)
    false_lock_rate_hz: float = 0.0
    false_lock_speed_range_m_s: tuple[float, float] = (0.45, 0.80)
    false_lock_dur_s: float = 0.30
    false_lock_drops_alt_to_m: float | None = 0.11
    # Visual turbidity / low-texture degradation windows
    turbidity_enabled: bool = False
    turbidity_period_s: float = 12.0
    turbidity_duration_s: float = 3.5


def build_scenarios() -> list[FaultScenario]:
    """Return the 6 standard controlled experiment scenarios."""
    return [
        FaultScenario(
            name="clean",
            description="No DVL or vision faults (checks baseline regression).",
            seed=100,
        ),
        FaultScenario(
            name="real_bag_empirical",
            description="Empirical real-bag 0x0d rate (~0.28/s), 0.10s pre-freeze, 1.00m clamp, recovery spikes.",
            seed=101,
            dropout_enabled=True,
            dropout_rate_hz=0.28,
            lead_freeze_s=0.10,
            dropout_dur_range_s=(0.20, 0.45),
            alt_clamp_prob=0.06,
            recovery_spike_prob=0.05,
        ),
        FaultScenario(
            name="low_alt_false_lock",
            description="Frequent 0x0f false-lock spikes (0.45-0.80 m/s) with alt dropping to 0.11 m.",
            seed=102,
            false_lock_rate_hz=0.22,
            false_lock_speed_range_m_s=(0.45, 0.80),
            false_lock_dur_s=0.30,
            false_lock_drops_alt_to_m=0.11,
        ),
        FaultScenario(
            name="long_dropout",
            description="Long 2.0-4.5 s explicit 0x0d dropouts testing vision/IMU dead-reckoning drift.",
            seed=103,
            dropout_enabled=True,
            dropout_rate_hz=0.14,
            lead_freeze_s=0.10,
            dropout_dur_range_s=(2.0, 4.5),
            alt_clamp_prob=0.15,
            recovery_spike_prob=0.10,
        ),
        FaultScenario(
            name="turbidity_and_false_lock",
            description="0x0f false-lock spikes combined with periodic turbid/low-contrast camera windows.",
            seed=104,
            false_lock_rate_hz=0.20,
            false_lock_speed_range_m_s=(0.45, 0.80),
            false_lock_dur_s=0.30,
            false_lock_drops_alt_to_m=0.11,
            turbidity_enabled=True,
            turbidity_period_s=10.0,
            turbidity_duration_s=3.5,
        ),
        FaultScenario(
            name="mixed_stress",
            description="All fault modes active simultaneously (dropout + pre-freeze + false-lock + turbidity).",
            seed=105,
            dropout_enabled=True,
            dropout_rate_hz=0.22,
            lead_freeze_s=0.10,
            dropout_dur_range_s=(0.40, 2.20),
            alt_clamp_prob=0.10,
            recovery_spike_prob=0.10,
            false_lock_rate_hz=0.18,
            false_lock_speed_range_m_s=(0.45, 0.80),
            false_lock_dur_s=0.30,
            false_lock_drops_alt_to_m=0.11,
            turbidity_enabled=True,
            turbidity_period_s=12.0,
            turbidity_duration_s=3.0,
        ),
    ]


class ScenarioInjector:
    """Applies one :class:`FaultScenario` to clean synchronized observations."""

    def __init__(self, scenario: FaultScenario) -> None:
        self.scenario = scenario
        self._rng = random.Random(scenario.seed)
        self._last_t: float | None = None
        self._state: str = "ok"
        self._state_until: float = 0.0
        self._freeze_end: float = 0.0
        self._held_vel: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._held_alt: float = 1.5
        self._alt_clamped: bool = False
        self._spike: tuple[float, float, float] = (0.0, 0.0, 0.0)

    def _apply_turbidity(self, img: np.ndarray | None, t_s: float) -> tuple[np.ndarray | None, bool]:
        sc = self.scenario
        if img is None or not sc.turbidity_enabled:
            return img, False
        phase = t_s % sc.turbidity_period_s
        if phase < sc.turbidity_duration_s:
            blurred = cv2.GaussianBlur(img, (21, 21), 8.0)
            dark = np.clip(blurred.astype(np.float32) * 0.20 + 18.0, 0, 255).astype(np.uint8)
            return dark, True
        return img, False

    def apply(
        self,
        t_s: float,
        vel_body: tuple[float, float, float],
        alt_m: float,
        left_gray: np.ndarray | None,
        right_gray: np.ndarray | None,
    ) -> dict:
        """Return dict with faulted dvl fields, images, and ground-truth fault label."""
        sc = self.scenario
        dt = 0.0 if self._last_t is None else max(0.0, min(0.5, t_s - self._last_t))
        self._last_t = t_s

        left_out, turbid = self._apply_turbidity(left_gray, t_s)
        right_out, _ = self._apply_turbidity(right_gray, t_s)

        if self._state == "pre_freeze":
            if t_s < self._state_until:
                return {
                    "vel": self._held_vel,
                    "alt": alt_m,
                    "valid": True,
                    "fault_label": "pre_freeze",
                    "left": left_out,
                    "right": right_out,
                    "turbid": turbid,
                }
            self._state = "dropout"
            self._state_until = self._freeze_end

        if self._state == "dropout":
            if t_s < self._state_until:
                alt_out = 1.00 if self._alt_clamped else self._held_alt
                return {
                    "vel": self._held_vel,
                    "alt": alt_out,
                    "valid": False,
                    "fault_label": "dropout",
                    "left": left_out,
                    "right": right_out,
                    "turbid": turbid,
                }
            if self._rng.random() < sc.recovery_spike_prob:
                self._state = "recovery_spike"
                self._state_until = t_s + 0.08
                ang = self._rng.uniform(0.0, 2.0 * math.pi)
                mag = self._rng.uniform(0.22, 0.36)
                self._spike = (mag * math.cos(ang), mag * math.sin(ang), 0.0)
            else:
                self._state = "ok"

        if self._state in ("recovery_spike", "false_lock_spike"):
            if t_s < self._state_until:
                spiked = (
                    vel_body[0] + self._spike[0],
                    vel_body[1] + self._spike[1],
                    vel_body[2],
                )
                alt_out = (
                    sc.false_lock_drops_alt_to_m
                    if (self._state == "false_lock_spike" and sc.false_lock_drops_alt_to_m is not None)
                    else alt_m
                )
                return {
                    "vel": spiked,
                    "alt": alt_out,
                    "valid": True,
                    "fault_label": self._state,
                    "left": left_out,
                    "right": right_out,
                    "turbid": turbid,
                }
            self._state = "ok"

        # Possibly enter new fault
        if dt > 0.0:
            if sc.false_lock_rate_hz > 0.0 and self._rng.random() < (1.0 - math.exp(-sc.false_lock_rate_hz * dt)):
                self._state = "false_lock_spike"
                self._state_until = t_s + sc.false_lock_dur_s
                ang = self._rng.uniform(0.0, 2.0 * math.pi)
                mag = self._rng.uniform(*sc.false_lock_speed_range_m_s)
                self._spike = (mag * math.cos(ang), mag * math.sin(ang), 0.0)
                alt_out = sc.false_lock_drops_alt_to_m if sc.false_lock_drops_alt_to_m is not None else alt_m
                return {
                    "vel": (vel_body[0] + self._spike[0], vel_body[1] + self._spike[1], vel_body[2]),
                    "alt": alt_out,
                    "valid": True,
                    "fault_label": "false_lock_spike",
                    "left": left_out,
                    "right": right_out,
                    "turbid": turbid,
                }
            if sc.dropout_enabled and self._rng.random() < (1.0 - math.exp(-sc.dropout_rate_hz * dt)):
                dur = self._rng.uniform(*sc.dropout_dur_range_s)
                self._held_vel = vel_body
                self._held_alt = alt_m
                self._alt_clamped = self._rng.random() < sc.alt_clamp_prob
                self._state = "pre_freeze"
                self._state_until = t_s + sc.lead_freeze_s
                self._freeze_end = self._state_until + dur
                return {
                    "vel": self._held_vel,
                    "alt": alt_m,
                    "valid": True,
                    "fault_label": "pre_freeze",
                    "left": left_out,
                    "right": right_out,
                    "turbid": turbid,
                }

        return {
            "vel": vel_body,
            "alt": alt_m,
            "valid": True,
            "fault_label": "ok",
            "left": left_out,
            "right": right_out,
            "turbid": turbid,
        }
