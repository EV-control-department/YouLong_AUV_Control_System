"""Triangulation inputs must stay in map across an odom START reset."""
import ast
from collections import deque
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest


def pose_callback():
    # Compile just the callback so no camera/ROS node is required.
    source = Path(__file__).parents[1] / 'uv_perception' / 'position.py'
    tree = ast.parse(source.read_text())
    method = next(n for c in tree.body if isinstance(c, ast.ClassDef)
                  for n in c.body if isinstance(n, ast.FunctionDef) and n.name == '_pose_cb')
    namespace = {'math': math, 'np': np, 'PoseInfo': object}
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(source), 'exec'), namespace)
    return namespace['_pose_cb']


def test_map_pose_unchanged_across_start():
    cb = pose_callback()
    node = SimpleNamespace(_pose_buffer=deque(), _pose_buffer_duration=10,
                           _pose_buffer_max=100, _pose_received=True)
    before = SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0),
                             robot_x=10, robot_y=20, robot_z=0.8,
                             robot_roll=0, robot_pitch=0, robot_yaw=90,
                             origin_x=0, origin_y=0, origin_z=0, origin_yaw=0)
    cb(node, before)
    previous = node.robot_pos.copy()
    after = SimpleNamespace(**vars(before))
    after.robot_x = after.robot_y = after.robot_z = after.robot_yaw = 0
    after.origin_x, after.origin_y, after.origin_z, after.origin_yaw = 10, 20, 0.8, 90
    cb(node, after)
    assert node.robot_pos == pytest.approx(previous)
    assert node.robot_yaw == 90
    # A further body-forward displacement at yaw 90 rotates into map +y.
    after.robot_x = 2
    cb(node, after)
    assert node.robot_pos == pytest.approx([10, 22, 0.8])
    assert node._pose_buffer[-1][4] == 90


def test_no_localization_rays_before_first_actual_pose():
    source=Path(__file__).parents[1]/'uv_perception'/'position.py'
    tree=ast.parse(source.read_text())
    method=next(n for c in tree.body if isinstance(c,ast.ClassDef)
                for n in c.body if isinstance(n,ast.FunctionDef) and n.name=='_process_detection')
    namespace={'DetectionArray':object}
    exec(compile(ast.Module(body=[method],type_ignores=[]),str(source),'exec'),namespace)
    # No camera parameters or ray buffers exist: the missing-pose guard must return first.
    node=SimpleNamespace(_pose_received=False)
    assert namespace['_process_detection'](node,SimpleNamespace(),'front_left') is None


def test_pre_gate_orange_alias_mirrors_warm_sticks_only_before_gate():
    source = Path(__file__).parents[1] / 'uv_perception' / 'position.py'
    tree = ast.parse(source.read_text())
    cls = next(c for c in tree.body if isinstance(c, ast.ClassDef) and c.name == 'PositionNode')
    methods = {n.name: n for n in cls.body if isinstance(n, ast.FunctionDef)}
    ns = {
        'math': math, 'np': np, 'time': __import__('time'),
        'DetectionArray': object,
        'MIN_BASELINE': 0.0, 'MIN_RAYS_FOR_INTERSECTION': 99, 'MAX_DISTANCE': 30.0,
        '_euler_to_rotation_matrix': lambda *_a: np.eye(3),
    }
    for name in ('_robot_odom_x', '_process_detection'):
        exec(compile(ast.Module(body=[methods[name]], type_ignores=[]), str(source), 'exec'), ns)

    def run_at_odom_x(rob_x, cid=7, cam='front_left'):
        seen = []
        node = SimpleNamespace(
            _pose_received=True,
            _origin_xyyaw=(0.0, 0.0, 0.0),
            _pre_gate_orange_alias_enabled=True,
            _pre_gate_orange_alias_max_odom_x=9.5,
            _cam_params={cam: {
                'fx': 500.0, 'fy': 500.0, 'cx': 320.0, 'cy': 240.0,
                'width': 640, 'height': 480,
                'offset': np.zeros(3), 'optical_to_body': np.eye(3),
            }},
            _lookup_pose=lambda _s: (np.array([rob_x, 0.0, 0.8]), 0.0, 0.0, 0.0),
            _robot_odom_x=lambda pos: ns['_robot_odom_x'](node, pos),
            _associate_ray=lambda c, *_a, **_kw: (seen.append(c) or 0),
            _cluster_last_seen={},
            ray_history={},
            _ray_added_total=0,
            _ray_skipped_baseline=0,
            _ray_dropped_unassociated=0,
            _max_history=60,
        )
        det = SimpleNamespace(class_id=cid, pixel_x=320.0, pixel_y=240.0, confidence=0.6)
        msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=1, nanosec=0)), detections=[det])
        ns['_process_detection'](node, msg, cam)
        return seen

    assert run_at_odom_x(2.0, cid=7) == [7, 6]
    assert run_at_odom_x(2.0, cid=5) == [5, 6]
    assert run_at_odom_x(2.0, cid=1) == [1]      # blue stick is never aliased
    assert run_at_odom_x(2.0, cid=7, cam='down_left') == [7]  # front cam only
    assert run_at_odom_x(12.0, cid=7) == [7]     # disabled past gate (odom_x >= 9.5)
