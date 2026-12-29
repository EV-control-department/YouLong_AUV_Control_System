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


def test_quartic_repulsion_stays_straight_outside_range_and_tight_near_pole():
    """Outside repulsion_range_m the path is dead straight; dead-ahead pole bends tightly."""
    # Off-axis pole 2.5m away (outside r_eff + 1.6m) -> strictly straight line (y == 0)
    far_obs = [FieldObstacle(x=5.0, y=2.5, radius=0.12, quality=0.9)]
    p_far = plan_next_waypoint(
        (0.0, 0.0), (10.0, 0.0), far_obs, step_dist=1.0, robot_radius=0.45, adaptive_inflation=False
    )
    assert abs(p_far['next_xy'][1]) < 1e-6

    # Dead-ahead pole at (5, 0): simulate full transit (0,0) -> (10,0) and verify tight arc + safe clearance
    pos = (0.0, 0.0)
    goal = (10.0, 0.0)
    obs = [FieldObstacle(x=5.0, y=0.0, radius=0.12, quality=0.9)]
    path_len = 0.0
    max_lat = 0.0
    min_clr = float('inf')
    for _ in range(40):
        if math.hypot(goal[0] - pos[0], goal[1] - pos[1]) <= 0.4:
            break
        plan = plan_next_waypoint(
            pos, goal, obs, step_dist=0.5, robot_radius=0.45, adaptive_inflation=False,
            repulsion_power=4.0, repulsion_range_m=1.6,
        )
        nxt = plan['next_xy']
        path_len += math.hypot(nxt[0] - pos[0], nxt[1] - pos[1])
        pos = nxt
        max_lat = max(max_lat, abs(pos[1]))
        min_clr = min(min_clr, math.hypot(pos[0] - 5.0, pos[1]) - 0.12)
    assert math.hypot(goal[0] - pos[0], goal[1] - pos[1]) <= 0.5
    assert min_clr >= 0.40, f'Too close to pole: min_clr={min_clr:.3f}m'
    assert max_lat <= 1.35, f'Detour too wide: max_lat={max_lat:.3f}m'
    assert path_len <= 10.6, f'Path too bloated: len={path_len:.2f}m'


def test_departing_adjacent_obstacle_does_not_loop_backward():
    """Starting 0.25m from a pole must fly cleanly toward goal instead of curving 180 deg backward."""
    obs = [FieldObstacle(x=0.0, y=0.0, radius=0.12, quality=0.5)]
    plan = plan_next_waypoint(
        (0.25, 0.05),
        (-6.0, 3.0),
        obs,
        step_dist=1.0,
        robot_radius=0.50,
        adaptive_inflation=True,
        max_extra_inflate=0.45,
    )
    nx, ny = plan['next_xy']
    # Must make immediate forward progress toward (-6, 3), NOT get shoved right (+x)
    assert nx < 0.25, f'Expected immediate progress toward -x goal, got next=({nx:.2f}, {ny:.2f})'


def test_pool_walls_repel_inward_with_quartic_field():
    """AUV moving near a pool wall must be smoothly pushed inward away from the wall."""
    # Pool wall at y_min = 0.0; robot at y = 0.75 (clearance s_w = 0.75 - 0.45 = 0.30m < 1.4m)
    plan = plan_next_waypoint(
        (5.0, 0.75),
        (12.0, 0.75),
        [],
        step_dist=1.0,
        robot_radius=0.45,
        bounds_xy=(0.0, 25.0, 0.0, 20.0),
        planner_mode='quartic',
        wall_repulsion_range_m=1.4,
    )
    assert plan['next_xy'][1] > 0.85, f'Expected inward push off y=0 wall, got {plan["next_xy"]}'


def test_bumped_flares_in_mission_state_are_ignored():
    """ObstacleFieldTracker must automatically ignore flares recorded in mission_state['bumped_flare_cids']."""
    from uv_task.field_navigator import ObstacleFieldTracker

    subs = {}

    class _Node:
        mission_state = {'bumped_flare_cids': [1]}

        def create_subscription(self, _m, topic, cb, _q):
            subs[topic] = cb
            return topic

        def destroy_subscription(self, _s):
            pass

    node = _Node()
    tracker = ObstacleFieldTracker(node, {}, default_ignore_class_ids=(5,))
    subs['/basic_motion/pose_info'](SimpleNamespace(origin_x=0.0, origin_y=0.0, origin_yaw=0.0))
    subs['/perception/objects'](SimpleNamespace(objects=[
        SimpleNamespace(class_id=1, class_name='blue_stick', world_x=3.0, world_y=0.0, confidence=0.9, localization_quality=0.8, ray_residual_m=0.05),
        SimpleNamespace(class_id=7, class_name='yellow_stick', world_x=5.0, world_y=0.0, confidence=0.9, localization_quality=0.8, ray_residual_m=0.05),
    ]))
    obs = tracker.snapshot_obstacles((10.0, 0.0))
    cids = [o.class_id for o in obs]
    assert 1 not in cids, 'Already-bumped blue_stick (1) should be ignored'
    assert 7 in cids, 'Unbumped yellow_stick (7) must still be avoided'
    tracker.destroy()


def test_prior_obstacles_guard_zero_parallax_and_yield_to_visual_lock():
    """FieldNavigator must detour around prior_obstacles when visual track is absent/weak,
    and hand over seamlessly once visual localization reaches prior_override_quality."""
    import threading
    import time
    import pytest
    from uv_task.field_navigator import FieldNavigator

    class _FakeLogger:
        def info(self, msg): pass
        def warn(self, msg): pass
        def error(self, msg): pass

    node = SimpleNamespace(
        _tracked_objects_lock=threading.Lock(),
        _tracked_objects=None,
        _robot_pose=(0.0, 0.0, 0.85, 0.0, 0.0, 0.0),
        _cmd_x=0.0, _cmd_y=0.0, _cmd_z=0.85, _cmd_yaw=0.0,
        mission_state={},
        get_logger=lambda: _FakeLogger(),
        map_to_odom=lambda x, y: (x, y),
    )
    nav = FieldNavigator(
        node,
        {
            'target_x': 7.0,
            'target_y': 0.0,
            'prior_obstacles': [{'class_id': 6, 'x': 3.5, 'y': 0.0, 'radius': 1.35}],
            'prior_override_quality': 0.35,
        },
    )
    try:
        obs0 = nav._snapshot_obstacles()
        assert len(obs0) == 1 and obs0[0].class_id == 6 and obs0[0].x == pytest.approx(3.5)

        vis = SimpleNamespace(
            class_id=6, world_x=3.8, world_y=0.4, confidence=0.8,
            localization_quality=0.65, ray_residual_m=0.05, class_name='yellow_flag',
        )
        node._tracked_objects = (time.monotonic(), [vis])
        obs1 = nav._snapshot_obstacles()
        assert len(obs1) == 1 and obs1[0].x == pytest.approx(3.8) and obs1[0].y == pytest.approx(0.4)
    finally:
        nav.destroy()


def test_field_navigator_look_at_prefer_fast_dual_circle_and_inflated_radii():
    import threading
    import time
    import pytest
    from uv_task.field_navigator import FieldNavigator, _CLASS_RADIUS_M

    # Inflated obstacle radii (with r_robot=0.50m) must exceed physical object radius by >= 1.0m
    assert _CLASS_RADIUS_M[2] + 0.50 >= 1.15  # gate green stick
    assert _CLASS_RADIUS_M[3] + 0.50 >= 1.15  # gate red stick
    assert _CLASS_RADIUS_M[1] + 0.50 >= 1.15  # blue stick
    assert _CLASS_RADIUS_M[5] + 0.50 >= 1.15  # red stick
    assert _CLASS_RADIUS_M[7] + 0.50 >= 1.15  # yellow stick
    assert _CLASS_RADIUS_M[6] + 0.50 >= 1.50  # orange flag

    class _FakeLogger:
        def info(self, msg): pass
        def warn(self, msg): pass
        def error(self, msg): pass

    calls = []
    node = SimpleNamespace(
        _tracked_objects_lock=threading.Lock(),
        _tracked_objects=None,
        _robot_pose=(10.0, 0.0, 0.85, 0.0, 0.0, 0.0),
        _cmd_x=10.0, _cmd_y=0.0, _cmd_z=0.85, _cmd_yaw=0.0,
        stopped=False,
        mission_state={},
        get_logger=lambda: _FakeLogger(),
        map_to_odom=lambda x, y: (x, y),
        _send_action_goal=lambda _gt, tgt, ax, **_kw: (calls.append((list(tgt), str(ax))) or True, 'ok'),
    )

    # 1. keep_prior_with_visual=True retains BOTH prior and visually localized orange flag
    vis = SimpleNamespace(
        class_id=6, world_x=3.8, world_y=0.4, confidence=0.8,
        localization_quality=0.65, ray_residual_m=0.05, class_name='yellow_flag',
    )
    node._tracked_objects = (time.monotonic(), [vis])
    nav = FieldNavigator(
        node,
        {
            'target_x': 2.0,
            'target_y': 0.0,
            'yaw_mode': 'look_at',
            'look_at_xy': [0.0, 0.0],
            'keep_prior_with_visual': True,
            'prior_obstacles': [{'class_id': 6, 'x': 3.5, 'y': 0.0, 'radius': 2.25}],
            'arrive_tol_m': 0.5,
            'arrive_settle_s': 0.0,
        },
        early_stop_fn=lambda: len(calls) >= 1,
    )
    try:
        obs = nav._snapshot_obstacles()
        assert len(obs) == 2
        assert nav.execute() is True
        assert calls[0][1] == 'xyzrz'
        assert abs(calls[0][0][3]) == pytest.approx(180.0, abs=1.0)
    finally:
        nav.destroy()

    # 2. prefer_fast_yaw=True overrides look_at to tangent
    nav_fast = FieldNavigator(
        node,
        {
            'target_x': 2.0,
            'target_y': 0.0,
            'yaw_mode': 'look_at',
            'look_at_xy': [0.0, 0.0],
            'prefer_fast_yaw': True,
        },
    )
    try:
        assert nav_fast._yaw_mode == 'tangent'
    finally:
        nav_fast.destroy()


def test_obstacle_field_tracker_enforces_priors_when_empty_or_stale():
    """ObstacleFieldTracker must retain prior obstacles even if /perception/objects is empty or stale."""
    import threading
    import time
    from uv_task.field_navigator import ObstacleFieldTracker

    class _FakeLogger:
        def info(self, msg): pass
        def warn(self, msg): pass
        def error(self, msg): pass

    now = [100.0]
    node = SimpleNamespace(
        _tracked_objects_lock=threading.Lock(),
        _tracked_objects=None,
        mission_state={},
        get_logger=lambda: _FakeLogger(),
        map_to_odom=lambda x, y: (x, y),
    )
    tracker = ObstacleFieldTracker(
        node,
        {
            'field_obstacle_max_age_s': 10.0,
            'field_prior_obstacles': [
                {'class_id': 6, 'x': 5.5, 'y': -2.5, 'radius': 2.25, 'keep_with_visual': True},
            ],
        },
        clock=lambda: now[0],
    )
    try:
        # 1) Empty object snapshot -> prior still enforced
        obs = tracker.snapshot_obstacles((22.6, -8.8))
        assert any(o.class_id == 6 and math.isclose(o.x, 5.5) and math.isclose(o.y, -2.5) for o in obs)

        # 2) Stale object snapshot -> live objects dropped, prior still enforced
        stale_obj = SimpleNamespace(
            class_id=5, world_x=10.0, world_y=0.0, confidence=0.9,
            localization_quality=0.8, ray_residual_m=0.05, class_name='red_stick',
        )
        node._tracked_objects = (50.0, [stale_obj])
        obs_stale = tracker.snapshot_obstacles((22.6, -8.8))
        assert all(o.class_id != 5 for o in obs_stale)
        assert any(o.class_id == 6 and math.isclose(o.x, 5.5) for o in obs_stale)
    finally:
        tracker.destroy()


def test_obstacle_field_tracker_inherits_mission_state_orange_and_routes_clear():
    """default_inherit_orange=True inherits mission_state prior & visual orange circles."""
    import threading
    from uv_task.field_navigator import ObstacleFieldTracker

    class _FakeLogger:
        def info(self, msg): pass
        def warn(self, msg): pass
        def error(self, msg): pass

    node = SimpleNamespace(
        _tracked_objects_lock=threading.Lock(),
        _tracked_objects=None,
        _mission_state_lock=threading.Lock(),
        mission_state={
            'orange_obstacle_prior_odom': [5.5, -2.5, 2.25],
            'orange_obstacle_visual_odom': [5.7, -2.4, 0.55, 0.10],
        },
        get_logger=lambda: _FakeLogger(),
        map_to_odom=lambda x, y: (x, y),
    )
    tracker = ObstacleFieldTracker(
        node,
        {
            'field_robot_radius_m': 0.5,
            'field_planner_mode': 'tangent_graph',
            'field_replan_period_s': 0.0,
            'field_bounds_xy': [-1.0, 30.0, -12.0, 12.0],
        },
        default_inherit_orange=True,
    )
    try:
        obs = tracker.snapshot_obstacles((22.6, -8.8))
        labels = {o.label for o in obs if o.class_id == 6}
        assert 'mission_prior_6' in labels
        assert 'mission_mem_6' in labels

        pos = (1.6, 0.0)
        goal = (22.6, -8.8)
        min_orange_dist = float('inf')
        for _ in range(40):
            if math.hypot(goal[0] - pos[0], goal[1] - pos[1]) <= 0.6:
                break
            nx, ny, _yaw, _n = tracker.plan_step(pos, goal, 1.5)
            # Sample intermediate points along each step to catch grazing
            for frac in (0.25, 0.5, 0.75, 1.0):
                px = pos[0] + frac * (nx - pos[0])
                py = pos[1] + frac * (ny - pos[1])
                min_orange_dist = min(min_orange_dist, math.hypot(px - 5.5, py - (-2.5)))
            pos = (nx, ny)
        assert math.hypot(goal[0] - pos[0], goal[1] - pos[1]) <= 1.0
        assert min_orange_dist >= 2.0, f'DrumApproacher grazed orange obstacle: {min_orange_dist:.3f}m'
    finally:
        tracker.destroy()
