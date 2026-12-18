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
