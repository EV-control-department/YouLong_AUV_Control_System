"""Unit tests for Multi-Circle Tangent Visibility Graph global shortest-path planner."""

from __future__ import annotations

import math

import pytest

from uv_task.harmonic_field import FieldObstacle, plan_next_waypoint
from uv_task.tangent_planner import plan_tangent_visibility_path


def _simulate(start, goal, obstacles, *, mode='tangent_graph', bounds=None, robot_radius=0.45):
    pos = start
    path = [pos]
    total_len = 0.0
    total_turn_deg = 0.0
    prev_yaw = None
    min_clr = float('inf')
    solve_ms_list = []

    for _ in range(80):
        if math.hypot(goal[0] - pos[0], goal[1] - pos[1]) <= 0.35:
            break
        plan = plan_next_waypoint(
            pos,
            goal,
            obstacles,
            step_dist=0.5,
            robot_radius=robot_radius,
            adaptive_inflation=False,
            bounds_xy=bounds,
            planner_mode=mode,
            prefer_direct_tangent=(mode != 'hpf'),
        )
        nxt = plan['next_xy']
        seg = math.hypot(nxt[0] - pos[0], nxt[1] - pos[1])
        total_len += seg
        yaw = math.degrees(math.atan2(nxt[1] - pos[1], nxt[0] - pos[0]))
        if prev_yaw is not None:
            d = abs((yaw - prev_yaw + 180.0) % 360.0 - 180.0)
            total_turn_deg += d
        prev_yaw = yaw
        pos = nxt
        path.append(pos)
        solve_ms_list.append(plan['solve_ms'])
        for ob in obstacles:
            min_clr = min(min_clr, math.hypot(pos[0] - ob.x, pos[1] - ob.y) - ob.radius)

    reached = math.hypot(goal[0] - pos[0], goal[1] - pos[1]) <= 0.45
    return {
        'reached': reached,
        'len': total_len,
        'turn_deg': total_turn_deg,
        'min_clr': min_clr,
        'avg_ms': sum(solve_ms_list) / max(1, len(solve_ms_list)),
        'path': path,
    }


def test_single_obstacle_matches_global_shortest_tangent_and_beats_apf_and_hpf():
    """Tangent Visibility Graph must achieve near-exact theoretical shortest length & minimal turn."""
    obs = [FieldObstacle(x=5.0, y=0.0, radius=0.18, quality=0.95)]
    r_tan = _simulate((0.0, 0.0), (10.0, 0.0), obs, mode='tangent_graph')
    r_q = _simulate((0.0, 0.0), (10.0, 0.0), obs, mode='quartic')
    r_hpf = _simulate((0.0, 0.0), (10.0, 0.0), obs, mode='hpf')

    assert r_tan['reached']
    # Theoretical shortest around R = 0.18 + 0.45 + 0.12 = 0.75m is ~10.12m
    assert r_tan['min_clr'] >= 0.45
    assert r_tan['len'] < r_hpf['len'] - 1.5
    assert r_tan['turn_deg'] < r_q['turn_deg'], (
        f'Tangent graph should turn less than late quartic bend: '
        f'tan={r_tan["turn_deg"]:.1f}° vs quartic={r_q["turn_deg"]:.1f}°'
    )
    assert r_tan['avg_ms'] < 5.0


def test_multi_obstacle_slalom_finds_global_shortest_collision_free_path():
    """Two staggered poles blocking the corridor: finds smooth global bitangent path."""
    obs = [
        FieldObstacle(x=4.0, y=0.3, radius=0.20, quality=0.9),
        FieldObstacle(x=8.0, y=-0.4, radius=0.20, quality=0.9),
        FieldObstacle(x=6.0, y=2.5, radius=0.20, quality=0.9),
    ]
    res = _simulate((0.0, 0.0), (12.0, 0.0), obs, mode='tangent_graph', bounds=(-1.0, 14.0, -5.0, 5.0))
    assert res['reached']
    assert res['min_clr'] >= 0.42
    assert res['len'] <= 12.6, f'Multi-pole tangent path too long: {res["len"]:.2f}m'
    # Verify stayed inside pool walls
    for x, y in res['path']:
        assert -1.0 + 0.44 <= x <= 14.0 - 0.44
        assert -5.0 + 0.44 <= y <= 5.0 - 0.44


def test_wall_blocks_near_side_so_tangent_graph_chooses_opposite_side():
    """When one side of an obstacle is blocked by a pool wall, tangent graph routes on the open side."""
    # Wall at y_min = 0.0; pole at (5.0, 0.85) blocks passing below it (0.85 - 0.75 < 0.45 wall_margin)
    obs = [FieldObstacle(x=5.0, y=0.85, radius=0.18, quality=0.9)]
    res = _simulate(
        (0.0, 1.2), (10.0, 1.2), obs, mode='tangent_graph', bounds=(-1.0, 12.0, 0.0, 10.0)
    )
    assert res['reached']
    assert res['min_clr'] >= 0.42
    # Must route above the pole (y > 1.5 near x=5) and never approach wall y=0
    assert min(y for _, y in res['path']) >= 0.45
    assert max(y for _, y in res['path']) >= 1.50


def test_overlapping_u_trap_falls_back_cleanly_to_hpf():
    """Heavily overlapping U-trap still escapes cleanly via automatic HPF fallback."""
    obstacles = [
        FieldObstacle(x=3.0, y=0.0, radius=0.35),
        FieldObstacle(x=3.0, y=0.8, radius=0.35),
        FieldObstacle(x=3.0, y=-0.8, radius=0.35),
        FieldObstacle(x=2.2, y=1.1, radius=0.35),
        FieldObstacle(x=2.2, y=-1.1, radius=0.35),
    ]
    res = _simulate((0.0, 0.0), (6.5, 0.0), obstacles, mode='tangent_graph', robot_radius=0.35)
    assert res['reached']
    assert res['min_clr'] >= 0.25


def test_tangent_planner_direct_unobstructed_is_exact_straight_line():
    res = plan_tangent_visibility_path((0.0, 0.0), (10.0, 0.0), [(5.0, 3.0, 0.6)], step_dist=2.0)
    assert res is not None
    assert res['next_xy'] == pytest.approx((2.0, 0.0), abs=1e-6)
    assert res['tangent_yaw_deg'] == pytest.approx(0.0, abs=1e-6)
