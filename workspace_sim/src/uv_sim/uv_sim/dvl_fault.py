"""Empirically-grounded DVL failure / dropout injector for simulation.

Parameters are fitted to 38.91 min (116,720 frames @ 50 Hz) of real AUV
UNAV-IP/DVL recordings across 4 sessions (``20260519_001011``, ``001313``,
``001800``, ``004354``):

* **Baseline dropout rate (``1.0-2.0 m``)**: ~17 bursts/min (``0.28 /s``),
  total ``sensor_flags == 0x0d`` frame share **8.13%** (632 bursts).
* **Speed dependence**: stronger than altitude (<0.03 m/s -> 4.75%,
  0.08-0.15 m/s -> 8.52%, >0.25 m/s -> 25.94%).
* **Pre-freeze lead**: in 632/632 bursts, velocity freezes (ZOH) **5-6 frames
  (0.10-0.12 s)** *before* ``sensor_flags`` flips to ``0x0d``.
* **Burst duration (``0x0d`` flag)**: median 0.220 s, P90 0.447 s, max 1.640 s.
* **Altitude behavior during dropout**: ~73% frozen/near-frozen (±0.02 m),
  ~18.4% jump >0.10 m, ~6% clamped to ``1.00 m`` sentinel.
* **Rare false-lock / recovery spikes**:
  - Recovery edge (``0x0d -> 0x0f``): short 0.20-0.35 m/s velocity pulse.
  - Ultra-low altitude (<0.30 m): false-lock spike (0.40-0.80 m/s) with
    ``velocity_valid=True``.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
import random


@dataclass(frozen=True)
class DvlFaultConfig:
    """Configuration for :class:`DvlFaultInjector`."""

    enabled: bool = False
    seed: int | None = None

    # Dropout entry rate (Poisson hazard in 1/s)
    rate_base_hz: float = 0.28
    rate_high_alt_m: float = 2.0
    rate_high_alt_scale: float = 0.70
    rate_low_speed_m_s: float = 0.05
    rate_low_speed_scale: float = 0.60
    rate_high_speed_m_s: float = 0.25
    rate_high_speed_scale: float = 2.75

    # Freeze + flag timing
    lead_freeze_s: float = 0.10
    short_burst_prob: float = 0.80
    short_burst_min_s: float = 0.20
    short_burst_max_s: float = 0.30
    long_burst_base_s: float = 0.30
    long_burst_tail_mean_s: float = 0.35
    max_burst_s: float = 1.64

    # Altitude behavior while in dropout (0x0d)
    alt_clamp_prob: float = 0.06
    alt_clamp_value_m: float = 1.00
    alt_jump_prob: float = 0.184
    alt_jump_min_m: float = 0.10
    alt_jump_max_m: float = 2.00
    alt_jitter_m: float = 0.01

    # Rare recovery-edge velocity spike (on 0x0d -> 0x0f)
    recovery_spike_prob: float = 0.005
    recovery_spike_min_m_s: float = 0.20
    recovery_spike_max_m_s: float = 0.35
    recovery_spike_duration_s: float = 0.08

    # Ultra-low altitude false-lock spike (keeps velocity_valid=True)
    low_alt_false_lock_threshold_m: float = 0.30
    low_alt_false_lock_rate_hz: float = 0.15
    low_alt_false_lock_min_m_s: float = 0.40
    low_alt_false_lock_max_m_s: float = 0.80
    low_alt_false_lock_duration_s: float = 0.25

    # Occasional mid-water multipath/bubble false-lock velocity spike (keeps velocity_valid=True)
    midwater_spike_rate_hz: float = 0.0
    midwater_spike_min_m_s: float = 0.55
    midwater_spike_max_m_s: float = 0.85
    midwater_spike_duration_s: float = 0.45


@dataclass(frozen=True)
class DvlFaultOutput:
    """Result of one injector step."""

    velocity: tuple[float, float, float]
    altitude: float
    velocity_valid: bool
    state: str  # "ok" | "pre_freeze" | "dropout" | "recovery_spike" | "false_lock_spike"


class DvlFaultInjector:
    """Stateful fault injector matching real UNAV-IP/DVL dropout statistics."""

    def __init__(self, config: DvlFaultConfig | None = None) -> None:
        self.config = DvlFaultConfig() if config is None else config
        self._rng = random.Random(self.config.seed)

        self._last_t: float | None = None
        self._state: str = "ok"
        self._state_until: float = 0.0
        self._freeze_end: float = 0.0

        self._held_vel: tuple[float, float, float] = (0.0, 0.0, 0.0)
        self._held_alt: float = 0.0
        self._dropout_alt_mode: str = "hold"  # "hold" | "clamp" | "jump"
        self._dropout_alt_value: float = 0.0
        self._spike_vec: tuple[float, float, float] = (0.0, 0.0, 0.0)

        # Diagnostics
        self.total_frames: int = 0
        self.dropout_frames: int = 0
        self.pre_freeze_frames: int = 0
        self.dropout_events: int = 0
        self.recovery_spikes: int = 0
        self.false_lock_spikes: int = 0

    @property
    def state(self) -> str:
        return self._state

    def _entry_rate_hz(self, velocity: tuple[float, float, float], altitude: float) -> float:
        cfg = self.config
        rate = cfg.rate_base_hz
        speed_xy = math.hypot(velocity[0], velocity[1])
        if speed_xy < cfg.rate_low_speed_m_s:
            rate *= cfg.rate_low_speed_scale
        elif speed_xy > cfg.rate_high_speed_m_s:
            rate *= cfg.rate_high_speed_scale
        if altitude > cfg.rate_high_alt_m:
            rate *= cfg.rate_high_alt_scale
        return max(0.0, rate)

    def _sample_burst_duration(self) -> float:
        cfg = self.config
        if self._rng.random() < cfg.short_burst_prob:
            return self._rng.uniform(cfg.short_burst_min_s, cfg.short_burst_max_s)
        tail = self._rng.expovariate(1.0 / max(cfg.long_burst_tail_mean_s, 1e-3))
        return min(cfg.max_burst_s, cfg.long_burst_base_s + tail)

    def _random_xy_spike(self, min_mag: float, max_mag: float) -> tuple[float, float, float]:
        mag = self._rng.uniform(min_mag, max_mag)
        angle = self._rng.uniform(0.0, 2.0 * math.pi)
        return (mag * math.cos(angle), mag * math.sin(angle), 0.0)

    def _start_dropout(self, t_s: float, velocity: tuple[float, float, float], altitude: float) -> None:
        cfg = self.config
        burst_dur = self._sample_burst_duration()
        self._held_vel = velocity
        self._held_alt = altitude
        self._state = "pre_freeze"
        self._state_until = t_s + max(0.0, cfg.lead_freeze_s)
        self._freeze_end = self._state_until + burst_dur

        r = self._rng.random()
        if r < cfg.alt_clamp_prob:
            self._dropout_alt_mode = "clamp"
            self._dropout_alt_value = cfg.alt_clamp_value_m
        elif r < cfg.alt_clamp_prob + cfg.alt_jump_prob:
            self._dropout_alt_mode = "jump"
            delta = self._rng.uniform(cfg.alt_jump_min_m, cfg.alt_jump_max_m)
            sign = 1.0 if self._rng.random() < 0.7 else -1.0
            self._dropout_alt_value = max(0.05, altitude + sign * delta)
        else:
            self._dropout_alt_mode = "hold"
            self._dropout_alt_value = altitude

        self.dropout_events += 1

    def _dropout_altitude(self) -> float:
        if self._dropout_alt_mode == "clamp":
            return self._dropout_alt_value
        if self._dropout_alt_mode == "jump":
            return self._dropout_alt_value
        jitter = self._rng.uniform(-self.config.alt_jitter_m, self.config.alt_jitter_m)
        return max(0.0, self._held_alt + jitter)

    def step(
        self,
        t_s: float,
        velocity: tuple[float, float, float],
        altitude: float,
        base_valid: bool,
    ) -> DvlFaultOutput:
        """Apply one sample step and return potentially faulted DVL output."""
        self.total_frames += 1

        if not self.config.enabled or not base_valid:
            self._last_t = t_s
            return DvlFaultOutput(velocity, altitude, base_valid, "ok")

        dt = 0.0 if self._last_t is None else max(0.0, min(0.5, t_s - self._last_t))
        self._last_t = t_s

        # Active state transitions
        if self._state == "pre_freeze":
            if t_s >= self._state_until:
                self._state = "dropout"
                self._state_until = self._freeze_end
            else:
                self.pre_freeze_frames += 1
                return DvlFaultOutput(self._held_vel, altitude, True, "pre_freeze")

        if self._state == "dropout":
            if t_s < self._state_until:
                self.dropout_frames += 1
                return DvlFaultOutput(self._held_vel, self._dropout_altitude(), False, "dropout")
            # Exiting dropout -> maybe inject recovery-edge velocity spike
            if self._rng.random() < self.config.recovery_spike_prob:
                self._state = "recovery_spike"
                self._state_until = t_s + self.config.recovery_spike_duration_s
                self._spike_vec = self._random_xy_spike(
                    self.config.recovery_spike_min_m_s,
                    self.config.recovery_spike_max_m_s,
                )
                self.recovery_spikes += 1
            else:
                self._state = "ok"

        if self._state in ("recovery_spike", "false_lock_spike"):
            if t_s < self._state_until:
                spiked = (
                    velocity[0] + self._spike_vec[0],
                    velocity[1] + self._spike_vec[1],
                    velocity[2] + self._spike_vec[2],
                )
                return DvlFaultOutput(spiked, altitude, True, self._state)
            self._state = "ok"

        # Currently "ok": check ultra-low-altitude false-lock first
        if 0.0 <= altitude < self.config.low_alt_false_lock_threshold_m and dt > 0.0:
            p_false = 1.0 - math.exp(-self.config.low_alt_false_lock_rate_hz * dt)
            if self._rng.random() < p_false:
                self._state = "false_lock_spike"
                self._state_until = t_s + self.config.low_alt_false_lock_duration_s
                self._spike_vec = self._random_xy_spike(
                    self.config.low_alt_false_lock_min_m_s,
                    self.config.low_alt_false_lock_max_m_s,
                )
                self.false_lock_spikes += 1
                spiked = (
                    velocity[0] + self._spike_vec[0],
                    velocity[1] + self._spike_vec[1],
                    velocity[2] + self._spike_vec[2],
                )
                return DvlFaultOutput(spiked, altitude, True, "false_lock_spike")

        # Currently "ok": check mid-water occasional false-lock spike
        if self.config.midwater_spike_rate_hz > 0.0 and dt > 0.0:
            p_mid = 1.0 - math.exp(-self.config.midwater_spike_rate_hz * dt)
            if self._rng.random() < p_mid:
                self._state = "false_lock_spike"
                self._state_until = t_s + self.config.midwater_spike_duration_s
                self._spike_vec = self._random_xy_spike(
                    self.config.midwater_spike_min_m_s,
                    self.config.midwater_spike_max_m_s,
                )
                self.false_lock_spikes += 1
                spiked = (
                    velocity[0] + self._spike_vec[0],
                    velocity[1] + self._spike_vec[1],
                    velocity[2] + self._spike_vec[2],
                )
                return DvlFaultOutput(spiked, altitude, True, "false_lock_spike")

        # Otherwise check standard Poisson dropout entry
        if dt > 0.0:
            rate = self._entry_rate_hz(velocity, altitude)
            p_enter = 1.0 - math.exp(-rate * dt)
            if self._rng.random() < p_enter:
                self._start_dropout(t_s, velocity, altitude)
                if self.config.lead_freeze_s > 0.0:
                    self.pre_freeze_frames += 1
                    return DvlFaultOutput(self._held_vel, altitude, True, "pre_freeze")
                self._state = "dropout"
                self._state_until = self._freeze_end
                self.dropout_frames += 1
                return DvlFaultOutput(self._held_vel, self._dropout_altitude(), False, "dropout")

        return DvlFaultOutput(velocity, altitude, True, "ok")
