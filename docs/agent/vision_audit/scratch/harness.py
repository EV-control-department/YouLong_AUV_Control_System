"""Import the REAL position.py with stub ROS modules, so the audit exercises the
shipped estimator code (not a re-implementation).

Only stubbing: rclpy / rclpy.* / uv_msgs.msg.  Node.__init__ is never called; we
build a bare PositionNode via __new__ and set the same attributes __init__ sets.
"""
from __future__ import annotations

import importlib.util
import math
import sys
import types

import numpy as np

REPO = '/home/origin/YouLong_AUV_Control_System'
POSITION_PY = REPO + '/workspace_auv/src/uv_perception/uv_perception/position.py'


def _install_stubs():
    def mod(name, **attrs):
        m = types.ModuleType(name)
        for k, v in attrs.items():
            setattr(m, k, v)
        sys.modules[name] = m
        return m

    class Node:
        def __init__(self, *a, **k):
            pass

    class ExternalShutdownException(Exception):
        pass

    class _Msg:
        def __init__(self, *a, **k):
            self.header = types.SimpleNamespace(frame_id='', stamp=None)
            self.detections = []
            self.objects = []
            self.class_id = 0
            self.instance_id = 0
            self.class_name = ''
            self.world_x = 0.0
            self.world_y = 0.0
            self.world_z = 0.0
            self.confidence = 0.0
            self.num_observations = 0

    class DetectionArray(_Msg):
        pass

    class ObjectPosition(_Msg):
        pass

    class ObjectPositionArray(_Msg):
        pass

    class PoseInfo(_Msg):
        pass

    rclpy = mod('rclpy')
    mod('rclpy.executors', ExternalShutdownException=ExternalShutdownException)
    mod('rclpy.node', Node=Node)
    rclpy.node = sys.modules['rclpy.node']
    rclpy.executors = sys.modules['rclpy.executors']
    mod('uv_msgs')
    mod('uv_msgs.msg', DetectionArray=DetectionArray,
        ObjectPosition=ObjectPosition, ObjectPositionArray=ObjectPositionArray,
        PoseInfo=PoseInfo)
    sys.modules['uv_msgs'].msg = sys.modules['uv_msgs.msg']


SCRATCH = REPO + '/docs/agent/vision_audit/scratch'
SHIPPED_SNAPSHOT = SCRATCH + '/position_shipped_snapshot.py'
PATCHED = SCRATCH + '/position_patched.py'


def load_position_module(path=POSITION_PY):
    path = path or POSITION_PY
    _install_stubs()
    spec = importlib.util.spec_from_file_location('position_audit', path)
    module = importlib.util.module_from_spec(spec)
    sys.modules['position_audit'] = module
    spec.loader.exec_module(module)
    return module


class FakeLogger:
    def __init__(self):
        self.lines = []

    def info(self, msg):
        self.lines.append(('info', msg))

    def warning(self, msg):
        self.lines.append(('warn', msg))

    def debug(self, msg):
        pass


class FakePublisher:
    def __init__(self):
        self.msgs = []

    def publish(self, msg):
        self.msgs.append(msg)


class FakeClock:
    def __init__(self, t=0.0):
        self.t = t

    def now(self):
        return self

    def to_msg(self):
        return types.SimpleNamespace(sec=int(self.t), nanosec=0)


class FakeDet:
    def __init__(self, class_id, pixel_x, pixel_y, confidence=0.95):
        self.class_id = class_id
        self.pixel_x = float(pixel_x)
        self.pixel_y = float(pixel_y)
        self.confidence = float(confidence)


class FakeDetectionArray:
    def __init__(self, dets, t=0.0):
        self.detections = dets
        self.header = types.SimpleNamespace(stamp=types.SimpleNamespace(sec=int(t), nanosec=0))


SAUVC_NAMES = {0: 'blue_drump', 1: 'blue_stick', 2: 'gate_green_stick',
               3: 'gate_red_stick', 4: 'red_drump', 5: 'red_stick',
               6: 'yellow_flag', 7: 'yellow_stick'}
WUURC_NAMES = {0: 'arrow', 1: 'basket', 2: 'green_sector', 3: 'pipe',
               4: 'red_sector', 5: 'square', 6: 'start', 7: 'triangle',
               8: 'yellow_sector'}


def make_node(module, class_names=SAUVC_NAMES):
    """A bare PositionNode with the __init__ state a SAUVC run would have.

    `_multi_instance_classes={4}` reproduces the SAUVC branch of __init__:
        if {'red_drump', 'gate_red_stick'} <= names: _multi_instance_classes = {4}
    """
    node = module.PositionNode.__new__(module.PositionNode)
    node._class_names = dict(class_names)
    node._multi_instance_classes = {4} if {'red_drump', 'gate_red_stick'} <= set(class_names.values()) else set(module.MULTI_INSTANCE_CLASSES)
    node._angle_match_threshold = 10.0 if getattr(module, 'PATCHED', False) else 50.0
    node._max_history = 30
    node._max_instances_per_class = {4: 3}
    node._min_parallax_deg = float(module.MIN_PARALLAX_DEG)
    node._pair_rejected_baseline = 0
    node._pair_rejected_parallax = 0
    node._camera_preference = {
        'gate_red_stick': 'front', 'gate_green_stick': 'front',
        'red_stick': 'front', 'blue_stick': 'front',
        'yellow_flag': 'front', 'yellow_stick': 'front',
        'red_drump': 'down', 'blue_drump': 'down',
    }
    node.robot_pos = np.array([0.0, 0.0, 0.0])
    node.robot_roll = 0.0
    node.robot_pitch = 0.0
    node.robot_yaw = 0.0
    node._pose_received = True
    node._pose_buffer = []
    node._pose_buffer_duration = 2.0
    node._pose_buffer_max = 150
    node.ray_history = {}
    node.object_memory = {}
    node._next_instance_id = {}
    node._det_msg_count = {}
    node._ray_skipped_baseline = 0
    node._ray_dropped_unassociated = 0
    node._ray_added_total = 0
    node._intersect_attempts = 0
    node._intersect_fails = 0
    node._debug_timer = None
    node._logger = FakeLogger()
    node.get_logger = lambda: node._logger
    node.pub_objects = FakePublisher()
    node._clock = FakeClock()
    node.get_clock = lambda: node._clock
    node._cam_params = {}
    for name, p in module.CAM_PARAMS.items():
        fx = p['width'] / (2.0 * math.tan(math.radians(p['hfov']) / 2.0))
        node._cam_params[name] = {
            'fx': fx, 'fy': fx,
            'cx': p['width'] / 2.0, 'cy': p['height'] / 2.0,
            'width': p['width'], 'height': p['height'],
            'offset': p['offset'],
            'optical_to_body': p['optical_to_body'],
        }
    # A simple pose history is not needed: we always stamp detections with the
    # latest pose time and set the buffer to exactly one entry.
    return node


def set_pose(node, t, pos, roll=0.0, pitch=0.0, yaw=0.0):
    node._pose_buffer = [(t, np.asarray(pos, dtype=float), roll, pitch, yaw)]
    node.robot_pos = np.asarray(pos, dtype=float)
    node.robot_roll, node.robot_pitch, node.robot_yaw = roll, pitch, yaw


def project(node, camera, origin, R_robot, world_point, jitter_px=0.0, rng=None,
            optical_to_body=None):
    """World point -> pixel using the code's own CAM_PARAMS (exact inverse of
    _process_detection's pixel->ray mapping), i.e. self-consistent with the
    estimator.  Returns (px, py) or None when outside a small margin.

    `optical_to_body` overrides the assumed render convention: pass the
    documented T_b_front_cam (harness.CORRECT_FRONT_OPTICAL) to emulate what the
    simulation actually rendered.
    """
    p = node._cam_params[camera]
    o2b = p['optical_to_body'] if optical_to_body is None else optical_to_body
    ray_o = origin + R_robot @ p['offset']
    d_world = world_point - ray_o
    d_world = d_world / np.linalg.norm(d_world)
    d_body = R_robot.T @ d_world
    v_cam = o2b.T @ d_body
    if v_cam[2] <= 1e-6:
        return None
    u = v_cam[0] / v_cam[2]
    v = v_cam[1] / v_cam[2]
    px = p['cx'] + u * p['fx']
    py = p['cy'] + v * p['fy']
    if not (5 < px < p['width'] - 5 and 5 < py < p['height'] - 5):
        return None
    if jitter_px and rng is not None:
        px += rng.uniform(-jitter_px, jitter_px)
        py += rng.uniform(-jitter_px, jitter_px)
    return px, py


def rot_body_to_world(roll_deg, pitch_deg, yaw_deg):
    """Same ZYX convention as position._euler_to_rotation_matrix (NED)."""
    rx, ry, rz = map(math.radians, (roll_deg, pitch_deg, yaw_deg))
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)
    return np.array([
        [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
        [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
        [-sy, cy * sx, cy * cx],
    ])


def pixels_to_ray(node, camera, px, py, origin, R_robot):
    """Exact copy of the pixel->ray lines of _process_detection (for MC work)."""
    p = node._cam_params[camera]
    v_cam = np.array([(px - p['cx']) / p['fx'], (py - p['cy']) / p['fy'], 1.0])
    v_cam = v_cam / np.linalg.norm(v_cam)
    v_body = p['optical_to_body'] @ v_cam
    v_world = R_robot @ v_body
    v_world = v_world / np.linalg.norm(v_world)
    ray_origin = origin + R_robot @ p['offset']
    return ray_origin, v_world
