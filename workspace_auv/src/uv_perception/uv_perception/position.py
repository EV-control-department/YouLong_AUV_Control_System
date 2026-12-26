"""Position node: monocular ray intersection for 3D object positioning.

Subscribes to YOLO detection results + robot pose.
Implements ray accumulation, median filtering, and pairwise intersection.
Tracks and remembers object world positions.
"""

from __future__ import annotations  # Python 3.10 的 `X | None` 注解，兼容机器人 3.8/3.9

import bisect
import json
import math
import os
import time
from collections import deque

import numpy as np

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64, String

from uv_msgs.msg import DetectionArray, ObjectPosition, ObjectPositionArray, PoseInfo
from uv_perception.localization_quality import localization_geometry


# Camera intrinsic + extrinsic parameters.
# 分辨率与仿真场景 xunyun_fixed.scn 一致，且已与实机实测录像对齐
# （2026-09-12 /home/origin/recordings: front 单目 1280x960、down 单目 1920x1080）。
# Each camera has its own body offset; optical_to_body is shared per pair.
# 注意：hfov 是场景里相机的水平视场角，fx 由 width/hfov 现算；
# 新摄像头重新标定后，实机应改读真实 K（尤其是 cx/cy 与实际分辨率）。
#
# optical_to_body = R_b_c（光学系向量 -> 机体系），**必须与场景 `<origin rpy>` 严格一致**：
#   Stonefish 的相机系就是光学系（+X 右 / +Y 下 / +Z 前）——
#   `Camera.cpp` 用传感器系第 2 列当视线、-第 1 列当 image up，
#   `OpenGLRealCamera.cpp` 取图前又做了 verticalFlip，所以发布出来的 ROS 图是
#   标准光学约定（u 增大向右、v 增大向下），没有额外翻转。
#   前视 rpy=(1.5708, 0, 1.5708) -> R_b_c = [[0,0,1],[1,0,0],[0,1,0]]
#   下视 rpy=(0, 0, 1.5708)      -> R_b_c = [[0,-1,0],[1,0,0],[0,0,1]]
#   2026-10-21 修：前视原值 [[0,0,1],[-1,0,0],[0,-1,0]] 相当于在上面再绕光轴转 180°
#   （把每个检测当成像素 (1-u, 1-v) 反投影），与场景和实拍都不符：前视目标被系统性
#   镜像（左右+上下），多帧交会因此产出近距/车后"鬼影"。证据与复现见
#   docs/agent/vision_audit/（cam_convention.md + README.md）。
#   workspace_sim/src/uv_sim/test/test_frames_geometry.py 现在从场景现算并与本表数值对拍。
#
# N1（2026-09-15 已决）：下面的 offset z（前视 0.076、下视 0.0645）是**权威值**——
#   任务对准使用 stereo_alignment.py 的下视相机偏移。
#   仿真场景 xunyun_fixed.scn 原先写 0.276/0.2645（多算 0.2 m），已改齐到这里。
#   offset 直接决定射线原点（见 _pose_cb / 多射线交会），改它必须同步改场景并重跑
#   `python3 workspace_sim/tools/derive_extrinsics.py --out` + pytest。
CAM_PARAMS = {
    'front_left': {
        'width': 1280, 'height': 960, 'hfov': 57.19,
        'offset': np.array([0.23, -0.05, 0.076]),
        'optical_to_body': np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]]),
    },
    'front_right': {
        'width': 1280, 'height': 960, 'hfov': 57.19,
        'offset': np.array([0.23, 0.05, 0.076]),
        'optical_to_body': np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]]),
    },
    'down_left': {
        'width': 1920, 'height': 1080, 'hfov': 87.19,
        'offset': np.array([-0.13, -0.05, 0.0645]),
        'optical_to_body': np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]]),
    },
    'down_right': {
        'width': 1920, 'height': 1080, 'hfov': 87.19,
        'offset': np.array([-0.13, 0.05, 0.0645]),
        'optical_to_body': np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]]),
    },
}

MIN_BASELINE = 0.1  # minimum baseline between ray origins (meters)
MIN_PAIR_BASELINE = 0.08  # minimum 3D baseline for a valid triangulation pair
MIN_PARALLAX_DEG = 5.0  # configurable minimum angular separation for depth recovery
# With a 0.1 m stereo baseline, 5 deg holds only within about 1.15 m.
# More distant targets still need translation to increase effective baseline;
# geometry quality, forward-ray and innovation checks remain independent.
MAX_DISTANCE = 50.0  # maximum object distance (meters)
MIN_RAYS_FOR_INTERSECTION = 3


def _euler_to_rotation_matrix(rx_deg: float, ry_deg: float, rz_deg: float) -> np.ndarray:
    """ZYX Euler angles (degrees) to rotation matrix."""
    rx, ry, rz = math.radians(rx_deg), math.radians(ry_deg), math.radians(rz_deg)
    cx, sx = math.cos(rx), math.sin(rx)
    cy, sy = math.cos(ry), math.sin(ry)
    cz, sz = math.cos(rz), math.sin(rz)

    R = np.array([
        [cz * cy, cz * sy * sx - sz * cx, cz * sy * cx + sz * sx],
        [sz * cy, sz * sy * sx + cz * cx, sz * sy * cx - cz * sx],
        [-sy,     cy * sx,                 cy * cx],
    ])
    return R


LABEL_ALIASES = {
    'red_drum': 'red_drump',
    'blue_drum': 'blue_drump',
}
RED_DRUM_NAMES = frozenset({'red_drump', 'red_drum'})
BLUE_DRUM_NAMES = frozenset({'blue_drump', 'blue_drum'})

# 默认与当前 SAUVC 模型 (SAUVC_2027_yolo11n.pt / SAUVC_sim52.pt / SAUVC_sim4302.pt)
# 的 model.names 严格一致；使用其它模型 (如 SAUVC_yolo11n_seg.pt 或 WUURC) 时
# 通过 ROS 参数 class_names_json 或环境变量 AUV_CLASS_NAMES_JSON 覆盖。
CLASS_NAMES = {
    0: "blue_drump",
    1: "blue_stick",
    2: "gate_green_stick",
    3: "gate_red_stick",
    4: "red_drump",
    5: "red_stick",
    6: "yellow_flag",
    7: "yellow_stick",
}

# Class IDs that may appear multiple times in the same scene.
# Only these use angle-based instance matching; all others always go to instance 0.
# SAUVC 2027 场景只有 red_drump (id=4) 有多个实例 (3 个红桶)。
MULTI_INSTANCE_CLASSES = {4}   # red_drump


class PositionNode(Node):
    """Position node: 3D object localization via monocular ray intersection."""

    def __init__(self):
        super().__init__('position')

        # Larger ray buffer per hypothesis so wide-baseline + close-range stereo
        # evidence can coexist while candidate clustering isolates misclassifications.
        self.declare_parameter('max_history', 60)
        # Keep multiple candidate hypotheses even for single-instance classes so
        # transient YOLO color misclassifications (e.g. red vs yellow flare) form
        # separate weak clusters instead of polluting the real object's ray bundle.
        self.declare_parameter('max_candidates_single', 3)
        self._max_candidates_single = max(
            1, int(self.get_parameter('max_candidates_single').get_parameter_value().integer_value))
        self.declare_parameter('max_candidates_multi', 6)
        self._max_candidates_multi = max(
            3, int(self.get_parameter('max_candidates_multi').get_parameter_value().integer_value))
        # Hardware/default extrinsics remain unchanged. The simulation's
        # underside-clearance camera variant supplies its actual lens depth.
        self.declare_parameter('down_camera_offset_z', 0.0645)
        self._max_history = self.get_parameter('max_history').get_parameter_value().integer_value

        # PATCH(1): 50 deg lets a ~0.5 m cone around the bearing match any of
        # the three red drums (they span 15-40 deg at 3-10 m), and a ghost that
        # happens to sit on the ray wins with cos=1.  10 deg is below the
        # drum-to-drum separation for ranges > 2.7 m and above bbox jitter.
        self.declare_parameter('angle_match_threshold', 10.0)
        self._angle_match_threshold = self.get_parameter(
            'angle_match_threshold').get_parameter_value().double_value

        # PATCH(2): bounded instance count per class (SAUVC: 3 red drums, one of
        # everything else).  Never create more instances than the scene has.
        self.declare_parameter('max_instances_json', '{"4": 3}')
        try:
            self._max_instances_per_class = {
                int(k): int(v) for k, v in json.loads(
                    self.get_parameter('max_instances_json')
                    .get_parameter_value().string_value).items()}
        except Exception:  # noqa: BLE001
            self._max_instances_per_class = {4: 3}

        # Depth from monocular/stereo rays is well conditioned only when the
        # two ray origins are separated enough (parallax).  Fixed stereo
        # baseline is 0.1 m; at 16 m that is < 0.4 deg, so distant objects
        # need AUV lateral motion to become localizable.  Reject pairs whose
        # parallax is below this threshold instead of emitting a near-biased
        # depth.
        self.declare_parameter('min_parallax_deg', MIN_PARALLAX_DEG)
        self._min_parallax_deg = float(
            self.get_parameter('min_parallax_deg').get_parameter_value().double_value)
        # Pool depth & XY sanity bounds (map NED meters): reject ghost
        # triangulations floating above water, buried below the pool floor, or
        # far outside the 50m x 25m arena walls.
        self.declare_parameter('min_world_z', -0.3)
        self.declare_parameter('max_world_z', 2.8)
        self.declare_parameter('min_world_x', -2.0)
        self.declare_parameter('max_world_x', 52.0)
        self.declare_parameter('min_world_y', -14.5)
        self.declare_parameter('max_world_y', 14.5)
        self._min_world_z = float(
            self.get_parameter('min_world_z').get_parameter_value().double_value)
        self._max_world_z = float(
            self.get_parameter('max_world_z').get_parameter_value().double_value)
        self._min_world_x = float(
            self.get_parameter('min_world_x').get_parameter_value().double_value)
        self._max_world_x = float(
            self.get_parameter('max_world_x').get_parameter_value().double_value)
        self._min_world_y = float(
            self.get_parameter('min_world_y').get_parameter_value().double_value)
        self._max_world_y = float(
            self.get_parameter('max_world_y').get_parameter_value().double_value)
        # Bayesian Gaussian prior multiplier on localization_quality:
        #   P_prior(d) = prior_min_factor + (1 - prior_min_factor) * exp(-d^2 / (2 * sigma^2))
        # Soft floor (>0) preserves visual-only discovery while strongly
        # suppressing cross-class misclassifications far from the prior region.
        self.declare_parameter('prior_min_factor', 0.08)
        self.declare_parameter('prior_default_sigma_m', 3.5)
        self._prior_min_factor = float(np.clip(
            self.get_parameter('prior_min_factor').get_parameter_value().double_value,
            0.01, 1.0,
        ))
        self._prior_default_sigma_m = max(
            0.5,
            float(self.get_parameter('prior_default_sigma_m').get_parameter_value().double_value),
        )
        # Per-class competition-rule odom_x bounds (meters along pool axis from
        # START origin). Rejects physically impossible cross-class hallucinations
        # (e.g. a blue drum triangulated next to the gate at odom_x=10.8m).
        self.declare_parameter(
            'class_odom_x_bounds_json',
            json.dumps({
                '0': [18.0, 26.0],   # blue_drump (rule: X > 18m)
                '4': [18.0, 26.0],   # red_drump (rule: X > 18m)
                '2': [10.0, 14.0],   # gate_green_stick (rule: ~12m ±2m)
                '3': [10.0, 14.0],   # gate_red_stick (rule: ~12m ±2m)
                '6': [3.5, 8.5],     # yellow_flag / orange obstacle (rule: 4~8m, ±0.5m margin)
                '1': [12.5, 22.0],   # blue_stick (past gate, excludes gate posts at 10.9~12.0m)
                '5': [12.5, 22.0],   # red_stick (past gate)
                '7': [12.5, 22.0],   # yellow_stick (past gate)
            }),
        )
        self.declare_parameter('pre_gate_orange_alias_enabled', True)
        self._pre_gate_orange_alias_enabled = bool(
            self.get_parameter('pre_gate_orange_alias_enabled').get_parameter_value().bool_value
        )
        self.declare_parameter('pre_gate_orange_alias_max_odom_x', 9.5)
        self._pre_gate_orange_alias_max_odom_x = float(
            self.get_parameter('pre_gate_orange_alias_max_odom_x').get_parameter_value().double_value
        )
        self._class_odom_x_bounds: dict[int, tuple[float, float]] = {}
        try:
            raw_bounds = json.loads(
                self.get_parameter('class_odom_x_bounds_json').get_parameter_value().string_value
            )
            for k, v in raw_bounds.items():
                if isinstance(v, (list, tuple)) and len(v) == 2:
                    lo, hi = float(v[0]), float(v[1])
                    if lo < hi:
                        self._class_odom_x_bounds[int(k)] = (lo, hi)
        except Exception as exc:
            self.get_logger().warning(f'Bad class_odom_x_bounds_json: {exc}')
        self._rejected_rule_bounds = 0
        self._class_priors_odom: dict[int, tuple[float, float, float]] = {}
        self._origin_xyyaw: tuple[float, float, float] | None = None
        # Recycle stale backup candidate hypotheses after this many seconds of
        # silence so early false positives (e.g. near start_frame) cannot
        # permanently fill all candidate slots and drop rays from real targets.
        self.declare_parameter('stale_evict_s', 12.0)
        self._stale_evict_s = max(
            1.0,
            float(self.get_parameter('stale_evict_s').get_parameter_value().double_value),
        )
        self._pair_rejected_parallax = 0
        self._pair_rejected_baseline = 0
        # For vertical poles/flares the front camera is the meaningful view;
        # the down camera mostly sees the pool bottom and produces false
        # pole detections.  Drums are bottom objects, so prefer down there.
        self._camera_preference = {
            'gate_red_stick': 'front', 'gate_green_stick': 'front',
            'red_stick': 'front', 'blue_stick': 'front',
            'yellow_flag': 'front', 'yellow_stick': 'front',
            'red_drump': 'down', 'red_drum': 'down',
            'blue_drump': 'down', 'blue_drum': 'down',
            'pinger': 'down',
        }

        # Robot pose (NED)
        self.robot_pos = np.array([0.0, 0.0, 0.0])
        self.robot_roll = 0.0   # degrees
        self.robot_pitch = 0.0  # degrees
        self.robot_yaw = 0.0    # degrees
        self._pose_received = False

        # Pose history ring buffer for time-aligned lookup
        # Each entry: (timestamp_sec, pos_xyz, roll, pitch, yaw)
        self._pose_buffer: deque = deque()
        self._pose_buffer_duration = 2.0  # keep 2 seconds of history
        self._pose_buffer_max = 150       # hard cap at 30Hz input rate

        # Ray history: (class_id, camera_pair, instance_id) -> list of rays
        self.ray_history: dict[tuple, list] = {}

        # Object memory: (class_id, camera_pair, instance_id) -> position info
        self.object_memory: dict[tuple, dict] = {}

        # Last-seen timestamp (seconds) per (class_id, camera_pair, instance_id)
        self._cluster_last_seen: dict[tuple, float] = {}

        # Instance ID counter per (class_id, camera_pair)
        self._next_instance_id: dict[tuple, int] = {}

        # Debug counters
        self._det_msg_count: dict[str, int] = {}
        self._ray_skipped_baseline: int = 0
        self._ray_dropped_unassociated: int = 0
        self._ray_added_total: int = 0
        self._intersect_attempts: int = 0
        self._intersect_fails: int = 0
        self._debug_timer = None  # set after first detection

        # Optional class-name mapping for non-WUURC models (e.g. SAUVC_sim52.pt).
        # The mapping must match the loaded YOLO model's names order exactly.
        self._class_names = dict(CLASS_NAMES)
        self.declare_parameter('class_names_json', '')
        raw_names = str(
            self.get_parameter('class_names_json').get_parameter_value().string_value
            or '').strip()
        if not raw_names:
            raw_names = os.environ.get('AUV_CLASS_NAMES_JSON', '').strip()
        if raw_names:
            try:
                parsed_names = json.loads(raw_names)
                self._class_names = {
                    int(k): str(v) for k, v in parsed_names.items()}
                self.get_logger().info(
                    f'position class mapping override: {self._class_names}')
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warning(
                    f'bad AUV_CLASS_NAMES_JSON, using defaults: {exc}')

        # Scene cardinality constraint: in SAUVC exactly one instance exists
        # for every class except red_drump (several red drums).  WUURC keeps
        # its historic multi-instance set.  Can be overridden for test scenes.
        self._multi_instance_classes = self._derive_multi_instance_classes(
            self._class_names, self._max_instances_per_class)
        raw_multi = os.environ.get('AUV_MULTI_INSTANCE_CLASSES_JSON', '').strip()
        if raw_multi:
            try:
                self._multi_instance_classes = {
                    int(v) for v in json.loads(raw_multi)}
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warning(
                    f'bad AUV_MULTI_INSTANCE_CLASSES_JSON, using defaults: {exc}')
        self.get_logger().info(
            f'position multi-instance classes: {sorted(self._multi_instance_classes)}')

        # Auto-sync class mapping from vision node (transient_local QoS).
        # Explicit class_names_json / AUV_CLASS_NAMES_JSON still wins if supplied.
        self._explicit_class_names = bool(raw_names)
        model_classes_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            String,
            '/perception/model_classes',
            self._model_classes_cb,
            model_classes_qos,
        )

        # Camera-to-pose timestamp offset calibration (t_pose = t_cam + offset).
        self.declare_parameter('camera_time_offset_s', 0.0)
        self._camera_time_offset_s = float(
            self.get_parameter('camera_time_offset_s').value)
        self.create_subscription(
            Float64,
            '/perception/camera_time_offset',
            self._time_offset_cb,
            model_classes_qos,
        )
        self.create_subscription(
            String,
            '/perception/class_priors',
            self._class_priors_cb,
            model_classes_qos,
        )

        # Precompute focal lengths and centers per camera
        self._cam_params = {}
        down_z = float(self.get_parameter('down_camera_offset_z').value)
        if not math.isfinite(down_z):
            raise ValueError('down_camera_offset_z must be finite')
        for name, p in CAM_PARAMS.items():
            fx = p['width'] / (2.0 * math.tan(math.radians(p['hfov']) / 2.0))
            offset = p['offset'].copy()
            if name.startswith('down'):
                offset[2] = down_z
            self._cam_params[name] = {
                'fx': fx, 'fy': fx,  # square pixels
                'cx': p['width'] / 2.0, 'cy': p['height'] / 2.0,
                'width': p['width'], 'height': p['height'],
                'offset': offset,
                'optical_to_body': p['optical_to_body'],
            }

        # Subscribers
        self.create_subscription(DetectionArray, '/perception/detection/front_left', self._front_left_cb, 10)
        self.create_subscription(DetectionArray, '/perception/detection/front_right', self._front_right_cb, 10)
        self.create_subscription(DetectionArray, '/perception/detection/down_left', self._down_left_cb, 10)
        self.create_subscription(DetectionArray, '/perception/detection/down_right', self._down_right_cb, 10)
        self.create_subscription(PoseInfo, '/basic_motion/pose_info', self._pose_cb, 10)

        # Publisher
        self.pub_objects = self.create_publisher(ObjectPositionArray, '/perception/objects', 10)

        # Broadcast timer
        self.create_timer(0.1, self._broadcast_objects)  # 10Hz

        self.get_logger().info('Position node started')

    @staticmethod
    def _derive_multi_instance_classes(
        class_names: dict[int, str],
        max_instances_per_class: dict[int, int],
    ) -> set[int]:
        """Compute multi-instance class IDs from a class-name mapping."""
        names = set(class_names.values())
        multi = set(MULTI_INSTANCE_CLASSES)
        red_drum_ids = {
            cid for cid, cname in class_names.items()
            if cname in RED_DRUM_NAMES
        }
        if red_drum_ids and 'gate_red_stick' in names:
            multi = set(red_drum_ids)
            for class_id, name in class_names.items():
                if name == 'golf_ball':
                    multi.add(class_id)
                    max_instances_per_class.setdefault(class_id, 3)
        return multi

    def _model_classes_cb(self, msg: String):
        """Sync class names from vision node unless explicitly overridden."""
        if self._explicit_class_names:
            return
        try:
            payload = json.loads(msg.data)
            raw_classes = payload.get('classes', {})
            parsed = {int(k): str(v) for k, v in raw_classes.items()}
            if not parsed:
                return
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                f'Ignored malformed /perception/model_classes payload: {exc}')
            return

        if parsed != self._class_names:
            self._class_names = parsed
            raw_multi = os.environ.get('AUV_MULTI_INSTANCE_CLASSES_JSON', '').strip()
            if not raw_multi:
                self._multi_instance_classes = self._derive_multi_instance_classes(
                    self._class_names, self._max_instances_per_class)
            self.get_logger().info(
                f"Synced model classes from vision ({payload.get('model', '?')}): "
                f"{self._class_names}; multi={sorted(self._multi_instance_classes)}")

    def _time_offset_cb(self, msg: Float64):
        val = float(msg.data)
        if math.isfinite(val) and -1.0 <= val <= 1.0:
            self._camera_time_offset_s = val
            self.get_logger().info(
                f'Updated camera_time_offset_s -> {val * 1000.0:+.1f} ms')

    def _class_priors_cb(self, msg: String):
        """Receive odom-frame class priors from task_runner (/perception/class_priors)."""
        raw = (msg.data or '').strip()
        if not raw:
            return
        try:
            parsed = json.loads(raw)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f'Bad /perception/class_priors JSON: {exc}')
            return
        priors: dict[int, tuple[float, float, float]] = {}
        for k, v in parsed.items():
            if not isinstance(v, dict):
                continue
            try:
                cid = int(k)
                ox = float(v['odom_x'])
                oy = float(v['odom_y'])
                sigma = max(0.5, float(v.get('sigma_m', self._prior_default_sigma_m)))
                if math.isfinite(ox) and math.isfinite(oy) and math.isfinite(sigma):
                    priors[cid] = (ox, oy, sigma)
            except (KeyError, TypeError, ValueError):
                continue
        if priors:
            self._class_priors_odom = priors
            self.get_logger().info(
                f'Loaded {len(priors)} class priors for Bayesian quality weighting: '
                f'{sorted(priors.keys())}'
            )

    def _prior_factor(self, class_id: int, world_pos) -> float:
        """Gaussian exponential prior multiplier P_prior(d) in [prior_min_factor, 1.0]."""
        prior = self._class_priors_odom.get(class_id)
        if prior is None or self._origin_xyyaw is None or world_pos is None:
            return 1.0
        ox, oy, sigma = prior
        orig_x, orig_y, orig_yaw_deg = self._origin_xyyaw
        rad = math.radians(orig_yaw_deg)
        cy, sy = math.cos(rad), math.sin(rad)
        prior_map_x = orig_x + cy * ox - sy * oy
        prior_map_y = orig_y + sy * ox + cy * oy
        d = math.hypot(float(world_pos[0]) - prior_map_x, float(world_pos[1]) - prior_map_y)
        return float(
            self._prior_min_factor
            + (1.0 - self._prior_min_factor) * math.exp(-0.5 * (d / sigma) ** 2)
        )

    def _robot_odom_x(self, det_pos):
        if self._origin_xyyaw is None or det_pos is None:
            return None
        orig_x, orig_y, orig_yaw_deg = self._origin_xyyaw
        rad = math.radians(orig_yaw_deg)
        return math.cos(rad) * (float(det_pos[0]) - orig_x) + math.sin(rad) * (float(det_pos[1]) - orig_y)

    def _within_class_odom_bounds(self, class_id: int, world_pos) -> bool:
        """Enforce competition-rule odom_x bounds per class when origin is known."""
        bounds = self._class_odom_x_bounds.get(int(class_id))
        if bounds is None or self._origin_xyyaw is None or world_pos is None:
            return True
        orig_x, orig_y, orig_yaw_deg = self._origin_xyyaw
        rad = math.radians(orig_yaw_deg)
        cy, sy = math.cos(rad), math.sin(rad)
        dx = float(world_pos[0]) - orig_x
        dy = float(world_pos[1]) - orig_y
        odom_x = cy * dx + sy * dy
        return bounds[0] <= odom_x <= bounds[1]

    def _effective_quality(self, class_id: int, data: dict) -> float:
        """Geometry quality multiplied by Bayesian spatial prior factor."""
        base_q = float(data.get('localization_quality', 0.0))
        return base_q * self._prior_factor(class_id, data.get('position'))

    def _pose_cb(self, msg: PoseInfo):
        # Append to time-aligned buffer
        t = msg.stamp.sec + msg.stamp.nanosec * 1e-9
        # PoseInfo.robot_* is odom; ObjectPosition.world_* is map.
        # Reconstruct map before triangulation so START cannot shift the rays.
        self._origin_xyyaw = (float(msg.origin_x), float(msg.origin_y), float(msg.origin_yaw))
        origin_yaw = math.radians(msg.origin_yaw)
        cy, sy = math.cos(origin_yaw), math.sin(origin_yaw)
        pos = np.array([
            msg.origin_x + cy * msg.robot_x - sy * msg.robot_y,
            msg.origin_y + sy * msg.robot_x + cy * msg.robot_y,
            msg.origin_z + msg.robot_z,
        ])
        map_yaw = (msg.origin_yaw + msg.robot_yaw + 180.0) % 360.0 - 180.0
        self._pose_buffer.append((t, pos, msg.robot_roll, msg.robot_pitch, map_yaw))

        # Prune entries older than buffer duration
        cutoff = t - self._pose_buffer_duration
        while self._pose_buffer and self._pose_buffer[0][0] < cutoff:
            self._pose_buffer.popleft()

        # Hard cap safety
        while len(self._pose_buffer) > self._pose_buffer_max:
            self._pose_buffer.popleft()

        # Still update latest pose (fallback and debug use)
        self.robot_pos = pos
        self.robot_roll = msg.robot_roll
        self.robot_pitch = msg.robot_pitch
        self.robot_yaw = map_yaw

        if not self._pose_received:
            self._pose_received = True
            self.get_logger().info(
                f'First pose received: robot=({msg.robot_x:.2f}, {msg.robot_y:.2f}, '
                f'{msg.robot_z:.2f}), roll={msg.robot_roll:.1f}°, pitch={msg.robot_pitch:.1f}°, yaw={msg.robot_yaw:.1f}°')

    def _front_left_cb(self, msg: DetectionArray):
        self._on_detection(msg, 'front_left')

    def _front_right_cb(self, msg: DetectionArray):
        self._on_detection(msg, 'front_right')

    def _down_left_cb(self, msg: DetectionArray):
        self._on_detection(msg, 'down_left')

    def _down_right_cb(self, msg: DetectionArray):
        self._on_detection(msg, 'down_right')

    def _on_detection(self, msg: DetectionArray, camera: str):
        # Track arrival count per camera
        n = self._det_msg_count.get(camera, 0)
        if n == 0:
            self.get_logger().info(
                f'First detection msg from {camera}: '
                f'{len(msg.detections)} detections')
            # Start debug summary timer on first detection
            if self._debug_timer is None:
                self._debug_timer = self.create_timer(3.0, self._debug_summary)
        self._det_msg_count[camera] = n + 1

        self._process_detection(msg, camera)

    @staticmethod
    def _lerp_angle_deg(a0: float, a1: float, frac: float) -> float:
        diff = (a1 - a0 + 180.0) % 360.0 - 180.0
        return (a0 + frac * diff + 180.0) % 360.0 - 180.0

    def _lookup_pose(self, stamp) -> tuple:
        """Find time-aligned pose via linear interpolation + camera_time_offset_s.

        Args:
            stamp: builtin_interfaces/Time with sec, nanosec fields.

        Returns:
            (pos_array, roll, pitch, yaw) — interpolated pose,
            or latest pose if buffer is empty.
        """
        if not self._pose_buffer:
            return self.robot_pos, self.robot_roll, self.robot_pitch, self.robot_yaw

        t_target = (
            stamp.sec + stamp.nanosec * 1e-9 + getattr(self, '_camera_time_offset_s', 0.0)
        )
        buf = self._pose_buffer
        n = len(buf)
        if n == 1 or t_target <= buf[0][0]:
            e = buf[0]
            return e[1], e[2], e[3], e[4]
        if t_target >= buf[-1][0]:
            e = buf[-1]
            return e[1], e[2], e[3], e[4]

        timestamps = [e[0] for e in buf]
        idx = bisect.bisect_left(timestamps, t_target)
        e0 = buf[idx - 1]
        e1 = buf[idx]
        dt = e1[0] - e0[0]
        if dt <= 1e-9:
            return e0[1], e0[2], e0[3], e0[4]
        frac = (t_target - e0[0]) / dt
        pos = e0[1] + frac * (e1[1] - e0[1])
        roll = self._lerp_angle_deg(e0[2], e1[2], frac)
        pitch = self._lerp_angle_deg(e0[3], e1[3], frac)
        yaw = self._lerp_angle_deg(e0[4], e1[4], frac)
        return pos, roll, pitch, yaw

    def _associate_ray(self, class_id: int, camera_pair: str,
                       ray_origin: np.ndarray, v_world: np.ndarray,
                       now_s: float | None = None) -> int | None:
        """Assign a ray to an existing instance or create a new one.

        Single-instance classes always use instance 0.
        Multi-instance classes use a cascaded strategy:
          1. Match against known 3D positions by angle.
          2. If no position match, try to fill incomplete instances
             (those with rays but no position yet) by comparing ray directions.
          3. If still no match, create a new instance — but never more than the
             scene cardinality (`max_instances_json`).

        2026-10-21: the old version created an unbounded number of instances
        (610 stored in one run) because the 50 deg angle gate could not tell the
        three red drums apart and a "fill the fewest-ray instance" fallback
        merged unrelated detections.  See docs/agent/vision_audit/estimator_bugs.md.

        Returns:
            instance_id (int): 0-based per (class_id, camera_pair).
            None: the class is at its cardinality cap and this ray matches no
            hypothesis — the caller must drop it (better no ray than a wrong
            bundle).
        """
        # Candidate-hypothesis association runs for ALL classes (not just
        # multi-instance classes) so transient YOLO misclassifications form
        # separate low-confidence clusters instead of corrupting the real one.
        # _publish_objects() then emits the top-1 (single) or top-3 (red_drump).
        pair_key = (class_id, camera_pair)
        threshold_rad = math.radians(self._angle_match_threshold)
        cos_threshold = math.cos(threshold_rad)

        # Gather all existing instance IDs for this class/camera pair
        all_instance_ids = set()
        positions: dict[int, np.ndarray] = {}  # iid -> position
        for (cid, cp, iid), data in self.object_memory.items():
            if cid == class_id and cp == camera_pair:
                all_instance_ids.add(iid)
                positions[iid] = data['position']
        for (cid, cp, iid) in self.ray_history:
            if cid == class_id and cp == camera_pair:
                all_instance_ids.add(iid)

        # Phase 1: no instances at all → start from 0 (and advance counter to 1)
        if not all_instance_ids:
            self._next_instance_id[pair_key] = 1
            return 0

        # Phase 2: match against known 3D positions
        best_pos_match = None
        best_pos_cos = -2.0  # cos(angle), higher is closer
        for iid, obj_pos in positions.items():
            dir_to_obj = obj_pos - ray_origin
            dist = float(np.linalg.norm(dir_to_obj))
            if dist < 1e-6:
                return iid
            cos_angle = float(np.dot(v_world, dir_to_obj / dist))
            if cos_angle > best_pos_cos:
                best_pos_cos = cos_angle
                best_pos_match = iid

        if best_pos_match is not None and best_pos_cos > cos_threshold:
            return best_pos_match

        # Phase 3: no position match — try to fill incomplete instances
        # (those with rays in ray_history but no 3D position yet)
        incomplete: dict[int, list] = {}
        for iid in all_instance_ids:
            if iid not in positions:
                key = (class_id, camera_pair, iid)
                if key in self.ray_history:
                    incomplete[iid] = self.ray_history[key]

        if incomplete:
            # Try to match by ray direction similarity
            best_ray_match = None
            best_ray_cos = -2.0
            for iid, rays in incomplete.items():
                for r in rays:
                    cos = float(np.dot(v_world, r['direction']))
                    if cos > best_ray_cos:
                        best_ray_cos = cos
                        best_ray_match = iid

            if best_ray_match is not None and best_ray_cos > cos_threshold:
                return best_ray_match

            # PATCH(3): do NOT unconditionally fill the fewest-ray instance.
            # A ray pointing somewhere else (another drum, a false positive)
            # must not be merged into an unrelated hypothesis: fall through so
            # the ray is either given a new instance (below the cap) or
            # dropped, instead of corrupting a bundle.
            # (fall through)

        # Phase 4: all existing candidates have positions but none matched.
        # Allow up to max_candidates_single (default 3) for single-instance classes
        # and max_candidates_multi (default 6) for multi-instance classes so a
        # misclassified flare spawns its own isolated hypothesis rather than
        # merging into the true flare's bundle.
        if class_id in self._multi_instance_classes:
            cap = max(self._max_candidates_multi,
                      int(self._max_instances_per_class.get(class_id, 3)))
        else:
            cap = self._max_candidates_single
        if len(all_instance_ids) < cap:
            new_id = max(all_instance_ids) + 1
            self._next_instance_id[pair_key] = max(
                self._next_instance_id.get(pair_key, 0), new_id + 1)
            return new_id

        # At candidate cap: recycle the weakest stale candidate slot rather than
        # letting early start-zone false positives permanently lock out real
        # targets later in the mission.
        if now_s is not None and cap >= 2:
            # Protect the highest-quality active track for single-instance
            # classes (or up to 1 active high-quality track) when other slots
            # are stale; if multiple slots are stale, evict the weakest one.
            scored_stale = []
            best_iid = None
            best_q = -1.0
            for iid in all_instance_ids:
                k = (class_id, camera_pair, iid)
                mem = self.object_memory.get(k)
                q = self._effective_quality(class_id, mem) if mem is not None else -1.0
                if q > best_q:
                    best_q = q
                    best_iid = iid
            for iid in all_instance_ids:
                k = (class_id, camera_pair, iid)
                last_t = self._cluster_last_seen.get(k, 0.0)
                age = now_s - last_t
                if age < self._stale_evict_s:
                    continue
                mem = self.object_memory.get(k)
                has_pos = 1 if mem is not None else 0
                q = self._effective_quality(class_id, mem) if mem is not None else 0.0
                n_rays = len(self.ray_history.get(k, []))
                # Never evict the sole top-ranked high-quality track if another
                # stale slot exists; even if it is the only stale slot, protect
                # it unless it is very old (> 2 * stale_evict_s) or weak.
                is_best = 1 if (iid == best_iid and has_pos and q >= 0.45) else 0
                if is_best and age < 2.0 * self._stale_evict_s:
                    continue
                # Sort key: prefer evicting non-best, incomplete (no 3D pos),
                # lowest quality, fewest rays, oldest.
                scored_stale.append((is_best, has_pos, q, n_rays, -age, iid))
            if scored_stale:
                scored_stale.sort()
                evict_iid = scored_stale[0][-1]
                evict_key = (class_id, camera_pair, evict_iid)
                self.ray_history.pop(evict_key, None)
                self.object_memory.pop(evict_key, None)
                self._cluster_last_seen.pop(evict_key, None)
                return evict_iid

        # All slots actively receiving rays: drop unmatched ray.
        return None

    def _process_detection(self, msg: DetectionArray, camera: str):
        """Process detection results: generate rays and intersect.

        camera: one of 'front_left', 'front_right', 'down_left', 'down_right'.
        Rays are grouped by (class_id, camera_pair) where camera_pair is 'front' or 'down'
        so left and right channels of the same stereo pair contribute to the same queue.
        """
        if not self._pose_received:
            return
        cp = self._cam_params[camera]
        fx, fy = cp['fx'], cp['fy']
        cx, cy = cp['cx'], cp['cy']
        offset = cp['offset']
        optical_to_body = cp['optical_to_body']

        # camera_pair for ray grouping: 'front' or 'down'
        camera_pair = 'front' if camera.startswith('front') else 'down'

        # Look up pose at detection time (time-aligned, not latest)
        det_pos, det_roll, det_pitch, det_yaw = self._lookup_pose(msg.header.stamp)
        det_t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if det_t <= 0.0:
            det_t = time.monotonic()

        # Robot rotation matrix (world NED) — full 6-DOF attitude
        R_robot = _euler_to_rotation_matrix(det_roll, det_pitch, det_yaw)

        # Precompute Gaussian decay sigma for pixel weighting
        R_max = math.hypot(cp['width'] / 2.0, cp['height'] / 2.0)
        sigma = R_max * 0.5
        rob_ox = self._robot_odom_x(det_pos)

        for det in msg.detections:
            # Pixel to camera ray
            px, py = det.pixel_x, det.pixel_y

            # Pixel weight: Gaussian decay from optical center (edge pixels less reliable)
            dist_to_center = math.hypot(px - cx, py - cy)
            weight = math.exp(-0.5 * (dist_to_center / sigma) ** 2)
            weight = max(0.1, weight)

            v_cam = np.array([(px - cx) / fx, (py - cy) / fy, 1.0])
            v_cam = v_cam / np.linalg.norm(v_cam)

            # Camera to body NED
            v_body = optical_to_body @ v_cam

            # Body to world NED
            v_world = R_robot @ v_body
            v_world = v_world / np.linalg.norm(v_world)

            # Ray origin: robot position + camera offset in world frame
            offset_world = R_robot @ offset
            ray_origin = det_pos + offset_world

            # Pre-gate orange obstacle alias: between 4~8m, YOLO often misclassifies the
            # orange flare as yellow_stick(7) or red_stick(5). Mirror those rays into
            # yellow_flag(6), whose [3.5, 8.5]m odom_x bound rejects distant gate/flare sticks.
            target_cids = [int(det.class_id)]
            if (
                getattr(self, '_pre_gate_orange_alias_enabled', False)
                and camera_pair == 'front'
                and int(det.class_id) in (5, 7)
                and rob_ox is not None
                and rob_ox < getattr(self, '_pre_gate_orange_alias_max_odom_x', 9.5)
            ):
                target_cids.append(6)

            for class_id in target_cids:
                instance_id = self._associate_ray(
                    class_id, camera_pair, ray_origin, v_world, now_s=det_t)
                # PATCH(4b): the association may refuse the ray (bounded instance
                # count).  Drop it rather than growing a new hypothesis.
                if instance_id is None:
                    self._ray_dropped_unassociated += 1
                    continue
                key = (class_id, camera_pair, instance_id)
                self._cluster_last_seen[key] = det_t
                history = self.ray_history.setdefault(key, [])

                # Check baseline distance
                if history:
                    last_origin = history[-1]['origin']
                    dist = np.linalg.norm(ray_origin - last_origin)
                    if dist < MIN_BASELINE:
                        self._ray_skipped_baseline += 1
                        continue  # Too close to last ray

                # Add ray (persist YOLO detection confidence alongside geometry)
                self._ray_added_total += 1
                history.append({
                    'origin': ray_origin,
                    'direction': v_world,
                    'weight': weight,
                    'det_conf': float(np.clip(det.confidence, 0.0, 1.0)),
                    'stamp': (int(msg.header.stamp.sec), int(msg.header.stamp.nanosec)),
                })

                # Prune if too many (pass current consensus position so outlier rays
                # are evicted first rather than poisoning the estimate indefinitely).
                if len(history) > self._max_history:
                    mem_entry = self.object_memory.get(key)
                    consensus_pt = (
                        np.asarray(mem_entry['position'], dtype=float)
                        if mem_entry is not None and mem_entry.get('position') is not None
                        else None
                    )
                    self._prune_rays(history, consensus_pt)

                # Try intersection
                if len(history) >= MIN_RAYS_FOR_INTERSECTION:
                    self._intersect_attempts += 1
                    position = self._intersect_rays_pairwise(history)
                    if position is None:
                        self._intersect_fails += 1
                    else:
                        # PATCH(5): MAX_DISTANCE must bound the range ALONG the
                        # ray, not the symmetric Euclidean distance to the vehicle:
                        # a solution behind the camera (t<0) is always an
                        # artefact.  The intersection functions already enforce
                        # t>0; this is the second, cheap belt.
                        t_fwd = float(np.dot(position - ray_origin, v_world))
                        if not (0.0 < t_fwd < MAX_DISTANCE):
                            self._intersect_fails += 1
                            continue
                        # Reject triangulations outside the pool arena or above/below
                        # water (e.g. near-parallel false positives outside pool walls).
                        if not (
                            self._min_world_x <= float(position[0]) <= self._max_world_x
                            and self._min_world_y <= float(position[1]) <= self._max_world_y
                            and self._min_world_z <= float(position[2]) <= self._max_world_z
                        ):
                            self._intersect_fails += 1
                            continue
                        # Enforce competition-rule per-class odom_x zones (use target class_id for aliases!).
                        if not self._within_class_odom_bounds(class_id, position):
                            self._rejected_rule_bounds += 1
                            self._intersect_fails += 1
                            continue
                        alpha = 0.3  # EMA smoothing factor
                        is_new = (key not in self.object_memory)
                        if is_new:
                            self.object_memory[key] = {
                                'position': position,
                                'confidence': det.confidence,
                                'observations': len(history),
                            }
                        else:
                            old_pos = self.object_memory[key]['position']
                            # PATCH(6): innovation gate.  A single degenerate
                            # intersection must not drag a good estimate by metres:
                            # reject updates that jump further than 1 m + 25 % of
                            # the current range.
                            old_range = float(np.linalg.norm(old_pos - det_pos))
                            jump = float(np.linalg.norm(position - old_pos))
                            # Close-range stereo override: if the old estimate was far
                            # (> 4 m) and we now have a fresh close-range fix (< 2.5 m)
                            # with solid geometry, do not let the innovation gate lock
                            # us onto the stale far-field estimate.
                            close_override = False
                            if jump > 1.0 + 0.25 * old_range:
                                if old_range > 4.0 and t_fwd < 2.5:
                                    cand_geom = localization_geometry(history, position)
                                    if (cand_geom['parallax_deg'] >= 10.0
                                            and cand_geom['support_ratio'] >= 0.5):
                                        close_override = True
                                if not close_override:
                                    continue
                            eff_alpha = 0.7 if close_override else alpha
                            smoothed_pos = old_pos * (1.0 - eff_alpha) + position * eff_alpha
                            self.object_memory[key] = {
                                'position': smoothed_pos,
                                'confidence': det.confidence,
                                'observations': len(history),
                            }
                        # Evaluate the point actually published (including EMA),
                        # not a candidate rejected by the innovation gate above.
                        geom = localization_geometry(
                            history, self.object_memory[key]['position'])
                        self.object_memory[key].update(geom)
                        self.object_memory[key]['confidence'] = float(
                            geom.get('det_confidence', det.confidence))
                        if is_new:
                            cls_name = self._class_names.get(class_id, str(class_id))
                            self.get_logger().info(
                                f'New object: {cls_name} (id={class_id}) '
                                f'via {camera_pair}, '
                                f'pos=({position[0]:.2f}, {position[1]:.2f}, {position[2]:.2f}), '
                                f'dist={t_fwd:.2f}m, rays={len(history)}, '
                                f'quality={self.object_memory[key]["localization_quality"]:.2f}, '
                                f'effective_baseline={self.object_memory[key]["effective_baseline_m"]:.2f}m')

    @staticmethod
    def _ray_point_residual(ray: dict, point: np.ndarray) -> float:
        """Perpendicular distance from a 3D point to a forward ray."""
        v = point - ray['origin']
        t = float(np.dot(v, ray['direction']))
        if t <= 0.0:
            return 1e6
        closest = ray['origin'] + t * ray['direction']
        return float(np.linalg.norm(point - closest))

    def _prune_rays(self, history: list, consensus_pt: np.ndarray | None = None,
                    outlier_thresh_m: float = 0.8):
        """Prune inconsistent outlier rays first, then geometrically redundant rays.

        1. When a consensus position exists (>= 6 rays), evict the highest-residual
           ray if it exceeds ``outlier_thresh_m`` so stale false-positive rays
           cannot poison the estimate indefinitely.
        2. Otherwise drop the most redundant ray WITHOUT dividing by pixel weight
           ``wi`` so wide-baseline edge rays that supply parallax are preserved.
        """
        if len(history) <= self._max_history:
            return

        if consensus_pt is not None and len(history) >= 6:
            resids = [self._ray_point_residual(r, consensus_pt) for r in history]
            worst_r = int(np.argmax(resids))
            if resids[worst_r] > outlier_thresh_m:
                history.pop(worst_r)
                return

        # Score each ray by redundancy with others
        scores = []
        for i, ri in enumerate(history):
            score = 0.0
            for j, rj in enumerate(history):
                if i == j:
                    continue
                cos_sim = abs(np.dot(ri['direction'], rj['direction']))
                dist = np.linalg.norm(ri['origin'] - rj['origin'])
                score += cos_sim / (dist + 1e-3)
            scores.append(score)

        # Remove highest redundancy ray
        worst_idx = int(np.argmax(scores))
        history.pop(worst_idx)

    def _intersect_rays_pairwise(self, rays: list) -> np.ndarray | None:
        """Weighted pairwise ray intersection with outlier rejection.

        Pair weight = w1 * w2.  Rough median filters outliers > 1.5m,
        then weighted average of inliers.
        """
        intersections = []
        pair_weights = []

        for i in range(len(rays)):
            for j in range(i + 1, len(rays)):
                p1, d1 = rays[i]['origin'], rays[i]['direction']
                p2, d2 = rays[j]['origin'], rays[j]['direction']

                # Check parallax / baseline conditioning.  Nearly parallel
                # rays (e.g. same camera before any lateral motion) cannot
                # recover depth; accepting them biases far objects to appear
                # close.  This is the key reason the agent is instructed to
                # translate sideways when it needs a depth estimate.
                baseline = float(np.linalg.norm(p1 - p2))
                if baseline < MIN_PAIR_BASELINE:
                    self._pair_rejected_baseline += 1
                    continue
                cos_angle = abs(np.dot(d1, d2))
                angle_deg = math.degrees(math.acos(max(-1.0, min(1.0, cos_angle))))
                if angle_deg < self._min_parallax_deg:
                    self._pair_rejected_parallax += 1
                    continue

                # Common perpendicular
                w = p1 - p2
                a = np.dot(d1, d1)
                b = np.dot(d1, d2)
                c = np.dot(d2, d2)
                d = np.dot(d1, w)
                e = np.dot(d2, w)

                denom = a * c - b * b
                if abs(denom) < 1e-10:
                    continue

                t1 = (b * e - c * d) / denom
                t2 = (a * e - b * d) / denom

                # Both must be forward
                if t1 <= 0 or t2 <= 0:
                    continue

                # Midpoint
                mid1 = p1 + t1 * d1
                mid2 = p2 + t2 * d2
                mid = (mid1 + mid2) / 2.0

                mean_t = 0.5 * (t1 + t2)
                # Check perpendicular distance (tighter at short range so skewed
                # near-field ray noise cannot produce bogus close crossings)
                perp_dist = np.linalg.norm(mid1 - mid2)
                if perp_dist > min(3.0, 0.35 * mean_t + 0.15):
                    continue

                w1 = rays[i].get('weight', 1.0)
                w2 = rays[j].get('weight', 1.0)
                c1 = max(0.05, float(rays[i].get('det_conf', 1.0)))
                c2 = max(0.05, float(rays[j].get('det_conf', 1.0)))
                conf_factor = math.sqrt(c1 * c2)
                # Gentle range preference (6 m half-weight) so close-range stereo
                # improves accuracy without letting noisy straight-line approach
                # crossings pull an established wide-baseline estimate backward.
                range_factor = 1.0 / (1.0 + (mean_t / 6.0) ** 2)
                # Weight by triangulation conditioning sin^2(theta) and ray agreement
                # so low-parallax head-on pairs cannot pull an established wide-baseline
                # estimate back along the approach trajectory.
                sin_sq = max(0.0, 1.0 - cos_angle * cos_angle)
                perp_factor = 1.0 / (1.0 + (perp_dist / 0.5) ** 2)

                intersections.append(mid)
                pair_weights.append(
                    w1 * w2 * sin_sq * perp_factor * conf_factor * range_factor)

        if len(intersections) == 0:
            return self._intersect_rays_3d(rays)

        intersections = np.array(intersections)
        pair_weights = np.array(pair_weights)

        # Rough median → reject outliers > 1.5m from median
        rough_median = np.median(intersections, axis=0)
        dists = np.linalg.norm(intersections - rough_median, axis=1)
        valid_mask = dists < 1.5

        if np.sum(valid_mask) == 0:
            return rough_median

        # Weighted average of inliers
        return np.average(intersections[valid_mask], axis=0,
                          weights=pair_weights[valid_mask])

    def _intersect_rays_3d(self, rays: list) -> np.ndarray | None:
        """Weighted least-squares 3D ray intersection fallback.

        PATCH(7): the shipped version accepted any bundle whose cond(A) < 1e5,
        i.e. an effective direction spread of only ~0.2-1 deg (a 0.1 m stereo
        baseline at 8-20 m is 0.3-0.7 deg -- *below* that), and never checked
        that the solution lies in front of the cameras.  Both make the depth a
        pure function of pixel/attitude jitter.  This version applies the same
        parallax rule as the pairwise branch plus a forward check.
        """
        if len(rays) < 2:
            return None

        # PATCH(7a): require a real angular spread between the ray directions.
        max_pair_deg = 0.0
        for i in range(len(rays)):
            for j in range(i + 1, len(rays)):
                c = float(np.clip(abs(np.dot(rays[i]['direction'],
                                             rays[j]['direction'])), -1.0, 1.0))
                max_pair_deg = max(max_pair_deg, math.degrees(math.acos(c)))
        if max_pair_deg < self._min_parallax_deg:
            return None

        # Build system: sum w_i * (I - d_i * d_i^T) * p = sum w_i * (I - d_i * d_i^T) * o_i
        A = np.zeros((3, 3))
        b = np.zeros(3)

        for ray in rays:
            o = ray['origin']
            d = ray['direction']
            w = ray.get('weight', 1.0)
            d = d / np.linalg.norm(d)
            P = np.eye(3) - np.outer(d, d)
            A += w * P
            b += w * (P @ o)

        try:
            cond = np.linalg.cond(A)
            if cond > 1e3:          # PATCH(7b): was 1e5  (1e3 <-> ~2 deg spread)
                return None
            position = np.linalg.solve(A, b)
        except np.linalg.LinAlgError:
            return None

        # PATCH(7c): every ray must have its foot point in front of the camera.
        for ray in rays:
            t = float(np.dot(position - ray['origin'], ray['direction']))
            if t <= 0.0 or t > MAX_DISTANCE:
                return None
        return position

    def _debug_summary(self):
        """Periodic debug: log detection rates, ray history, object count."""
        det_info = ', '.join(
            f'{cam}={n}' for cam, n in sorted(self._det_msg_count.items()))
        ray_info = ', '.join(
            f'{self._class_names.get(cid, cid)}({cid})#{iid}/{cp}={len(h)}'
            for (cid, cp, iid), h in sorted(self.ray_history.items()))
        total_rays = sum(len(h) for h in self.ray_history.values())
        self.get_logger().info(
            f'[DEBUG] pose_ok={self._pose_received}, '
            f'robot_pos=({self.robot_pos[0]:.1f}, {self.robot_pos[1]:.1f}, {self.robot_pos[2]:.1f}) '
            f'rpy=({self.robot_roll:.1f}°, {self.robot_pitch:.1f}°, {self.robot_yaw:.1f}°), '
            f'objects={len(self.object_memory)}, '
            f'total_rays={total_rays} '
            f'(added={self._ray_added_total}, '
            f'skipped_base={self._ray_skipped_baseline}, '
            f'dropped_unassoc={self._ray_dropped_unassociated}), '
            f'intersect: attempts={self._intersect_attempts} '
            f'fails={self._intersect_fails}, '
            f'rejected[b={self._pair_rejected_baseline},p={self._pair_rejected_parallax}], '
            f'history_keys={len(self.ray_history)}, '
            f'det_msgs=[{det_info}], '
            f'rays=[{ray_info or "(none)"}]')

    def _broadcast_objects(self):
        """Publish tracked object positions at 10Hz.

        Scene cardinality: SAUVC has exactly one object per class except
        red_drump.  Prefer the physically meaningful camera per class
        (front for vertical poles/flares, down for drums) and only fall back
        to the other camera if no instance exists.  Averaging front and down
        hypotheses was corrupting positions when one camera produced a false
        thin-pole detection.
        """
        msg = ObjectPositionArray()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        by_class: dict = {}
        for (class_id, camera_pair, instance_id), data in self.object_memory.items():
            by_class.setdefault(class_id, []).append((camera_pair, instance_id, data))

        for class_id, entries in by_class.items():
            name = self._class_names.get(class_id, str(class_id))
            preferred = self._camera_preference.get(name)
            if preferred:
                preferred_entries = [e for e in entries if e[0] == preferred]
                if preferred_entries:
                    best_pref_q = max(
                        self._effective_quality(class_id, e[2])
                        for e in preferred_entries
                    )
                    best_all_q = max(
                        self._effective_quality(class_id, e[2])
                        for e in entries
                    )
                    # Only enforce camera preference when the preferred camera has
                    # genuinely decent localization quality; otherwise don't let a
                    # low-quality false positive (e.g. down q=0.10) eclipse a
                    # high-quality track from the other camera.  Down-looking drum
                    # passes directly overhead have smaller travel baseline than
                    # long front-camera sweeps but much higher 2D (x, y) accuracy.
                    pref_q_floor = 0.22 if preferred == 'down' else 0.35
                    if best_pref_q >= pref_q_floor or best_pref_q >= 0.5 * best_all_q:
                        entries = preferred_entries
            if class_id in self._multi_instance_classes:
                # The physical scene has exactly three red drums.  Cap the
                # published instances even if the tracker accumulated more
                # hypotheses over time.
                if name in RED_DRUM_NAMES and len(entries) > 3:
                    entries = sorted(
                        entries,
                        key=lambda e: (self._effective_quality(class_id, e[2]),
                                       e[2].get('last_observed_stamp', (0, 0))),
                        reverse=True)[:3]
                for camera_pair, instance_id, data in entries:
                    obj = ObjectPosition()
                    obj.class_id = class_id
                    obj.instance_id = instance_id
                    obj.class_name = name
                    obj.world_x = float(data['position'][0])
                    obj.world_y = float(data['position'][1])
                    obj.world_z = float(data['position'][2])
                    obj.confidence = float(data['confidence'])
                    obj.num_observations = int(data['observations'])
                    self._fill_geometry_fields(obj, data)
                    obj.localization_quality = float(self._effective_quality(class_id, data))
                    msg.objects.append(obj)
            else:
                # Keep each estimate and its evidence together. An average of
                # unrelated front/down hypotheses has no matching geometry.
                _, _, data = max(entries, key=lambda e: (
                    self._effective_quality(class_id, e[2]),
                    e[2].get('last_observed_stamp', (0, 0))))
                obj = ObjectPosition()
                obj.class_id = class_id
                obj.instance_id = 0
                obj.class_name = name
                position = data['position']
                obj.world_x = float(position[0])
                obj.world_y = float(position[1])
                obj.world_z = float(position[2])
                obj.confidence = float(data['confidence'])
                obj.num_observations = int(data['observations'])
                self._fill_geometry_fields(obj, data)
                obj.localization_quality = float(self._effective_quality(class_id, data))
                msg.objects.append(obj)

        self.pub_objects.publish(msg)

    @staticmethod
    def _fill_geometry_fields(obj, data):
        """Copy cached evidence; publishing never refreshes observation age."""
        for name in ('localization_quality', 'baseline_m', 'effective_baseline_m',
                     'parallax_deg', 'ray_residual_m', 'support_ratio'):
            setattr(obj, name, float(data.get(name, 0.0)))
        for name in ('independent_views', 'observation_frames'):
            setattr(obj, name, int(data.get(name, 0)))
        sec, nanosec = data.get('last_observed_stamp', (0, 0))
        obj.last_observed.sec = int(sec)
        obj.last_observed.nanosec = int(nanosec)


def main(args=None):
    rclpy.init(args=args)
    node = PositionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # ExternalShutdownException: the signal handler already shut the context
        # down (Ctrl-C / SIGTERM via ros2 launch) — not an error.
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
