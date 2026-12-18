"""Unit tests for :mod:`uv_agent.timeout` (frozen v1 static formula)."""

from __future__ import annotations

import math

import pytest

from uv_agent.timeout import (
    IMMEDIATE_COMMANDS,
    STEP_COMMANDS,
    TRAVEL_COMMANDS,
    TimeoutConfig,
    active_axes,
    estimate_timeout,
    normalize_cmd_type,
    wrap_deg,
)

ZERO = (0.0, 0.0, 0.0, 0.0)


# ---------------------------------------------------------------------------
# Formula examples from the plan (§6.6.3 table)
# ---------------------------------------------------------------------------

@pytest.mark.parametrize("target, expected", [
    ((0.5, 0.0, 0.0, 0.0), 10.0),   # 2.5 s -> 9 -> min 10
    ((1.0, 0.0, 0.0, 0.0), 14.0),   # 5 s -> 13.5 -> ceil 14
    ((2.0, 0.0, 0.0, 0.0), 23.0),   # 10 s -> 22.5 -> ceil 23
    ((5.0, 0.0, 0.0, 0.0), 50.0),   # 25 s -> 49.5 -> ceil 50
    ((10.0, 0.0, 0.0, 0.0), 95.0),  # 50 s -> 94.5 -> ceil 95
    ((20.0, 0.0, 0.0, 0.0), 120.0),  # 100 s -> 184.5 -> max 120
])
def test_set_translation_table(target, expected):
    assert estimate_timeout("SET", ZERO, target) == expected


def test_set_dive_and_rotation_examples():
    # 下潜 1 m: 8.33 s -> 4.5 + 15 = 19.5 -> ceil 20
    assert estimate_timeout("SET", ZERO, (0.0, 0.0, 1.0, 0.0), "z") == 20.0
    # 原地转 90°: 7.5 s -> 18
    assert estimate_timeout("SET", ZERO, (0.0, 0.0, 0.0, 90.0), "rz") == 18.0
    # 原地转 180°: 15 s -> 31.5 -> ceil 32
    assert estimate_timeout("SET", ZERO, (0.0, 0.0, 0.0, 180.0), "rz") == 32.0


def test_wtravel_behind_uses_bearing():
    # 2 m target behind: turn 180° (15 s) + linear 10 s = 25 s -> 49.5 -> ceil 50
    assert estimate_timeout("WTRAVEL", ZERO, (-2.0, 0.0, 0.0, 0.0)) == 50.0


def test_wtravel_uses_bearing_not_target_yaw():
    # Target straight ahead with yaw=90: travel ignores target yaw (bearing=0)
    ahead = estimate_timeout("WTRAVEL", ZERO, (2.0, 0.0, 0.0, 90.0))
    ahead_no_yaw = estimate_timeout("WTRAVEL", ZERO, (2.0, 0.0, 0.0, 0.0))
    assert ahead == ahead_no_yaw


def test_wtravel_side_formula():
    # bearing 90° -> t_turn = 7.5 s, t_lin = 2/0.2 = 10 s, t_step = 5*0.2 = 1 s
    expected = math.ceil(4.5 + 1.8 * (7.5 + 10.0))
    assert estimate_timeout("WTRAVEL", ZERO, (0.0, 2.0, 0.0, 0.0)) == expected


def test_wtravel_near_zero_uses_target_yaw():
    # dist <= 0.01 m: the code applies the target yaw -> pure rotation estimate
    target = (0.005, 0.0, 0.0, 180.0)
    assert estimate_timeout("WTRAVEL", ZERO, target) == 32.0


def test_bmove_and_btravel_behave_like_plan():
    # The caller passes odom absolute targets for body-offset commands.
    assert estimate_timeout("BMOVE", ZERO, (0.3, 0.0, 0.0, 0.0)) == 10.0
    assert estimate_timeout("BTRAVEL", ZERO, (2.0, 0.0, 0.0, 0.0)) == 23.0


def test_nudge_example():
    # 0.3 m -> 7.2 -> ceil 8 -> min 10
    assert estimate_timeout("BMOVE", ZERO, (0.0, 0.3, 0.0, 0.0)) == 10.0


def test_immediate_and_velocity_commands_return_min():
    for cmd in ("START", "STAY", "WVELOCITY", "BVELOCITY", "WFORCE", "BFORCE"):
        assert estimate_timeout(cmd, ZERO, (100.0, 100.0, 100.0, 180.0)) == 10.0


# ---------------------------------------------------------------------------
# Monotonicity / bounds / scale
# ---------------------------------------------------------------------------

def test_monotone_in_distance():
    previous = 0.0
    for distance in (0.1, 0.5, 1.0, 2.0, 4.0, 8.0, 15.0, 40.0):
        value = estimate_timeout("SET", ZERO, (distance, 0.0, 0.0, 0.0))
        assert value >= previous
        previous = value


def test_monotone_in_angle():
    assert estimate_timeout("SET", ZERO, (0, 0, 0, 30), "rz") <= \
        estimate_timeout("SET", ZERO, (0, 0, 0, 90), "rz") <= \
        estimate_timeout("SET", ZERO, (0, 0, 0, 179), "rz")


def test_bounds_and_scale():
    cfg = TimeoutConfig(timeout_scale=2.0)
    assert 10.0 <= estimate_timeout("SET", ZERO, (1.0, 0, 0, 0), cfg=cfg) <= 120.0
    # scale multiplies after ceil: 14 * 2 = 28
    assert estimate_timeout("SET", ZERO, (1.0, 0, 0, 0), cfg=cfg) == 28.0
    big = TimeoutConfig(max_timeout_s=300.0)
    assert estimate_timeout("SET", ZERO, (30.0, 0, 0, 0), cfg=big) == 275.0


def test_min_max_from_mapping_ignores_unknown_keys():
    cfg = TimeoutConfig.from_mapping({"v_xy_mps": 0.1, "unknown": 5, "max_timeout_s": 60})
    assert cfg.v_xy_mps == 0.1
    assert cfg.max_timeout_s == 60.0
    # 1 m at 0.1 m/s = 10 s -> 4.5 + 18 = 22.5 -> ceil 23
    assert estimate_timeout("SET", ZERO, (1.0, 0, 0, 0), cfg=cfg) == 23.0


def test_axes_filtering():
    # y is not active -> pure x distance, no hypot surprise
    with_y = estimate_timeout("SET", ZERO, (1.0, 1.0, 0.0, 0.0))
    only_x = estimate_timeout("SET", ZERO, (1.0, 1.0, 0.0, 0.0), "x")
    assert with_y > only_x
    # z not active -> ignores target depth
    assert estimate_timeout("SET", ZERO, (0.0, 0.0, 5.0, 0.0), "x") == 10.0
    # axes ignored for body-frame commands (all axes active)
    assert estimate_timeout("BMOVE", ZERO, (0.0, 1.0, 0.0, 0.0), "x") == \
        estimate_timeout("BMOVE", ZERO, (0.0, 1.0, 0.0, 0.0))


def test_pose_and_cmd_coercion():
    assert estimate_timeout(3, ZERO, (1.0, 0, 0, 0)) == 14.0  # SET numeric
    assert estimate_timeout("set", ZERO, (1.0, 0, 0, 0)) == 14.0
    assert estimate_timeout("SET", {"x": 0, "y": 0, "z": 0, "yaw": 0},
                            {"x": 1.0, "y": 0, "z": 0, "yaw": 0}) == 14.0
    assert estimate_timeout("SET", [0, 0, 0, 0], [1.0, 0, 0, 0]) == 14.0


def test_unknown_cmd_raises():
    with pytest.raises(ValueError):
        estimate_timeout("TELEPORT", ZERO, (1.0, 0, 0, 0))
    with pytest.raises(ValueError):
        normalize_cmd_type(999)


def test_wrap_deg_and_sets():
    assert wrap_deg(0.0) == 0.0
    assert wrap_deg(180.0) == -180.0
    assert wrap_deg(370.0) == 10.0
    assert wrap_deg(-190.0) == 170.0
    assert {immediate for immediate in IMMEDIATE_COMMANDS} == {"START", "STAY"}
    assert "WMOVE" in STEP_COMMANDS and "SET" not in STEP_COMMANDS
    assert TRAVEL_COMMANDS == {"WTRAVEL", "BTRAVEL"}


def test_active_axes_rules():
    assert active_axes("SET", "") == {"x", "y", "z", "rz"}
    assert active_axes("SET", "xy") == {"x", "y"}
    assert active_axes("SET", "x,r") == {"x", "rz"} or active_axes("SET", "x,rz") == {"x", "rz"}
    assert active_axes("BMOVE", "x") == {"x", "y", "z", "rz"}
    assert active_axes("START", "") == set()


def test_invalid_config_rejected():
    with pytest.raises(ValueError):
        TimeoutConfig(v_xy_mps=0.0)
    with pytest.raises(ValueError):
        TimeoutConfig(min_timeout_s=20.0, max_timeout_s=10.0)
    with pytest.raises(ValueError):
        TimeoutConfig(timeout_scale=0.0)
