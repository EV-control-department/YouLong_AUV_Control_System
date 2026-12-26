"""Tests for the empirically-grounded DVL fault injector."""

from __future__ import annotations

import math

import pytest

from uv_sim.dvl_fault import DvlFaultConfig, DvlFaultInjector


def test_disabled_injector_is_passthrough() -> None:
    inj = DvlFaultInjector(DvlFaultConfig(enabled=False, seed=42))
    out = inj.step(1.0, (0.12, -0.04, 0.01), 1.5, True)
    assert out.velocity == (0.12, -0.04, 0.01)
    assert out.altitude == 1.5
    assert out.velocity_valid is True
    assert out.state == "ok"


def test_dropout_statistics_match_real_bag_order_of_magnitude() -> None:
    # 30 min @ 50 Hz = 90,000 frames at typical 1.5 m altitude, 0.12 m/s speed
    inj = DvlFaultInjector(DvlFaultConfig(enabled=True, seed=7))
    dt = 0.02
    frozen_ok = 0
    frozen_total = 0
    prev_out = None
    clamp_hits = 0

    for i in range(90_000):
        t = i * dt
        v = (0.12 + 0.02 * math.sin(t), 0.03 * math.cos(t), 0.0)
        out = inj.step(t, v, 1.5, True)
        if out.state == "dropout":
            if out.altitude == pytest.approx(1.00):
                clamp_hits += 1
            if prev_out is not None and prev_out.state in ("pre_freeze", "dropout"):
                frozen_total += 1
                if out.velocity == prev_out.velocity:
                    frozen_ok += 1
        prev_out = out

    dropout_frac = inj.dropout_frames / inj.total_frames
    # Real combined 4-session dropout fraction is 8.13%
    assert 0.05 <= dropout_frac <= 0.12
    assert inj.dropout_events >= 300
    assert inj.pre_freeze_frames > 0
    assert frozen_total > 0 and frozen_ok == frozen_total
    assert clamp_hits > 0


def test_high_speed_increases_dropout_rate() -> None:
    dt = 0.02
    n = 45_000  # 15 min each

    low = DvlFaultInjector(DvlFaultConfig(enabled=True, seed=11))
    for i in range(n):
        low.step(i * dt, (0.02, 0.0, 0.0), 1.5, True)

    high = DvlFaultInjector(DvlFaultConfig(enabled=True, seed=11))
    for i in range(n):
        high.step(i * dt, (0.30, 0.0, 0.0), 1.5, True)

    assert high.dropout_events > low.dropout_events * 2.5


def test_ultra_low_altitude_triggers_false_lock_spike() -> None:
    inj = DvlFaultInjector(
        DvlFaultConfig(enabled=True, seed=3, rate_base_hz=0.0, low_alt_false_lock_rate_hz=2.0)
    )
    dt = 0.02
    spikes = 0
    for i in range(2_000):
        out = inj.step(i * dt, (0.0, 0.0, 0.0), 0.15, True)
        if out.state == "false_lock_spike":
            assert out.velocity_valid is True
            assert math.hypot(out.velocity[0], out.velocity[1]) >= 0.39
            spikes += 1
    assert spikes > 0
    assert inj.false_lock_spikes > 0
