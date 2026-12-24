"""Unit tests for Harmonic Potential Field (HPF) planner and FieldNavigator."""

from __future__ import annotations

import math
from types import SimpleNamespace

from uv_task.field_navigator import FieldNavigator
from uv_task.harmonic_field import (
    FieldObstacle,
    build_local_hpf_grid,
    plan_next_waypoint,
)


def test_hpf_escapes_u_trap_and_avoids_obstacle():
    """HPF must route cleanly around a blocking U-shaped obstacle cluster."""
    # U-trap facing the robot at (0, 0) blocking direct line to (6, 0)
    obstacles = [
        FieldObstacle(x=3.0, y=0.0, radius=0.35),
        FieldObstacle(x=3.0, y=0.8, radius=0.35),
        FieldObstacle(x=3.0, y=-0.8, radius=0.35),
        FieldObstacle(x=2.2, y=1.1, radius=0.35),
        FieldObstacle(x=2.2, y=-1.1, radius=0.35),
    ]
    pos = (0.0, 0.0)
    goal = (6.5, 0.0)
    reached = False
    min_clr = float('inf')

    for _ in range(30):
        if math.hypot(goal[0] - pos[0], goal[1] - pos[1]) <= 0.45:
            reached = True
            break
        plan = plan_next_waypoint(
            pos,
            goal,
            obstacles,
            step_dist=0.55,
            win_size=12.0,
            resolution=0.25,
            robot_radius=0.35,
            adaptive_inflation=False,
        )
        pos = plan['next_xy']
        for ob in obstacles:
            min_clr = min(min_clr, math.hypot(pos[0] - ob.x, pos[1] - ob.y) - ob.radius)

    assert reached, f'HPF failed to escape U-trap, ended at {pos}'
    assert min_clr >= 0.20, f'HPF collided with obstacle (min_clr={min_clr:.3f}m)'


def test_adaptive_inflation_expands_low_quality_obstacle():
    """Low localization_quality must inflate more cells than high quality."""
    obs_good = [FieldObstacle(x=4.0, y=0.0, radius=0.18, quality=0.95, residual_m=0.02)]
    obs_poor = [FieldObstacle(x=4.0, y=0.0, radius=0.18, quality=0.30, residual_m=0.35)]
    g_good = build_local_hpf_grid((0.0, 0.0), (8.0, 0.0), obs_good, adaptive_inflation=True)
    g_poor = build_local_hpf_grid((0.0, 0.0), (8.0, 0.0), obs_poor, adaptive_inflation=True)
    assert int(g_poor.obstacles.sum()) > int(g_good.obstacles.sum())


def test_field_navigator_avoids_orange_flare_and_reaches_goal():
    """End-to-end mocked ROS FieldNavigator test with map->odom transform."""
    subs = {}

    class FakeNode:
        def __init__(self):
            self._cmd_x = 0.0
            self._cmd_y = 0.0
            self._cmd_z = 1.2
            self._cmd_yaw = 0.0
            self._robot_pose = [0.0, 0.0, 1.2]
            self.stopped = False
            self.goals = []

        def create_subscription(self, _msg_type, topic, cb, _qos):
            subs[topic] = cb
            return topic

        def destroy_subscription(self, _sub):
            pass

        def get_logger(self):
            return SimpleNamespace(info=lambda *a: None, warn=lambda *a: None, error=lambda *a: None)

        def _send_action_goal(self, _cmd, target, axes, **_kw):
            self.goals.append((axes, list(target)))
            self._robot_pose = [target[0], target[1], target[2]]
            return True, 'OK'

    node = FakeNode()
    t = [0.0]

    def fake_clock():
        return t[0]

    def fake_sleep(dt):
        t[0] += dt

    nav = FieldNavigator(
        node,
        {
            'target_x': 8.0,
            'target_y': 0.0,
            'target_z': 1.2,
            'arrive_tol_m': 0.45,
            'step_dist_m': 0.65,
            'replan_period_s': 0.1,
            'robot_radius_m': 0.45,
            'yaw_mode': 'keep',
            'fixed_yaw_deg': 0.0,
        },
        clock=fake_clock,
        sleep=fake_sleep,
    )

    # Origin at map=(10, 5, yaw=0) -> obstacle at odom=(4.0, 0.0) is map=(14.0, 5.0)
    subs['/basic_motion/pose_info'](SimpleNamespace(origin_x=10.0, origin_y=5.0, origin_yaw=0.0))
    subs['/perception/objects'](SimpleNamespace(objects=[
        SimpleNamespace(
            class_id=6,
            class_name='yellow_flag',
            world_x=14.0,
            world_y=5.0,
            world_z=1.2,
            confidence=0.90,
            localization_quality=0.80,
            ray_residual_m=0.05,
        )
    ]))

    ok = nav.execute()
    nav.destroy()

    assert ok is True
    assert len(node.goals) >= 10
    min_dist = min(math.hypot(g[1][0] - 4.0, g[1][1] - 0.0) for g in node.goals)
    assert min_dist >= 0.55, f'Too close to obstacle at (4,0): min_dist={min_dist:.3f}m'
    max_lat = max(abs(g[1][1]) for g in node.goals)
    assert max_lat >= 0.60, f'Expected smooth lateral detour, max |y|={max_lat:.3f}m'
