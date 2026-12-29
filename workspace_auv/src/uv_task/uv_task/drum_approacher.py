"""SAUVC 2027 蓝桶接近与航向对准任务（独立模块）。

所有可调参数集中在文件顶部并可通过 ``tasks.json`` 覆盖，便于池边/仿真快速调参。

执行流程（过门后接续）：
1. **下潜至搜索深度**：先将深度调至 ``search_depth``（默认 1.45 m，池底 2.0 m、
   桶高 0.30 m 顶面在 1.69 m，1.45 m 既保证船底距池底 ~0.28 m 安全余量，又让前视
   相机在 1.2~10 m 范围内清晰看到桶）；
2. **转向并朝预设蓝桶坐标前进**：先原地转向指向预设 ``(target_x, target_y)``，
   随后边前视监视蓝桶（默认 ``class_id=0``）边按步长非阻塞推进；
3. **分支 A — 前进中识别到蓝桶**（滑动窗口 ``filter_min_hits / filter_window`` 确认）：
   - 原地停止前进，执行 ``align_observations``（默认 60）次航向对准，每次间隔
     ``align_interval``（默认 0.05 s），优先用前视双目三角测距算方位角（单目回退用
     像素水平偏差角），以非阻塞 ``SET (axes='rz', update_only=True)`` 对准蓝桶；
   - 对准完成后**立刻抬升至 ``lift_depth``（默认 1.20 m）**防止撞桶；
   - 随后在 ``lift_depth`` 深度直行至三角测距估计的蓝桶中心（或预设距离）。
4. **分支 B — 全程未识别到蓝桶**：
   - 距离预设 ``(target_x, target_y)`` 剩余 ``<= lift_before_dist``（默认 2.0 m）时
     自动抬升至 ``lift_depth``（默认 1.20 m），随后安全驶抵预设坐标上方。
"""

from __future__ import annotations

from collections import deque
import math
import threading
import time
from typing import TYPE_CHECKING

from uv_msgs.action import BasicMotion
from uv_msgs.msg import DetectionArray, ObjectPosition, ObjectPositionArray

from .field_navigator import ObstacleFieldTracker
from .stereo_alignment import triangulate_front

if TYPE_CHECKING:
    from .task_runner import TaskRunnerNode


# ── 目标类别与前视相机几何默认参数（均可在 tasks.json 中覆盖）────────────────
_DRUM_CLASS_ID = 0              # 0: blue_drump (与 SAUVC_2027_yolo11n.pt / SAUVC_sim52.pt 一致)
_MIN_CONFIDENCE = 0.50          # 蓝桶最低置信度
_PERCEPTION_MAX_AGE = 0.8       # 前视检测缓存有效时长 (s)

_FRONT_IMAGE_WIDTH = 1280       # 前视单目宽 (px)
_FRONT_IMAGE_HEIGHT = 960       # 前视单目高 (px)
_FRONT_HFOV_DEG = 57.19         # 前视单目水平视场角 (deg)
_FRONT_OFFSET_X = 0.23          # 相机光心相对机体的 x 偏移 (m)
_FRONT_HALF_BASELINE = 0.05     # 前视双目半基线 (m)
_FRONT_OFFSET_Z = 0.076         # 相机光心相对机体的 z 偏移 (m)
_MIN_TRIANGULATE_DIST = 0.4     # 三角测距最小有效距离 (m)
_MAX_TRIANGULATE_DIST = 18.0    # 三角测距最大有效距离 (m)
_MAX_RAY_GAP = 0.60             # 双目射线最大允许间隙 (m)

# ── 预设目标与深度策略默认参数 ───────────────────────────────────────────────
_TARGET_X = 21.7                # 预设蓝桶 odom X (m) — Mac Blender 默认 (22,-10) 相对起点 (32,11.7)
_TARGET_Y = -10.0               # 预设蓝桶 odom Y (m)
_SEARCH_DEPTH = 0.85            # 搜桶巡航深度 (odom m)；map z≈1.14m, DVL alt≈0.72m (>0.4m安全区且越过桶沿)
_LIFT_DEPTH = 0.80              # 过桶抬升深度 (odom m)；map z≈1.09m, DVL alt≈0.77m
_LIFT_BEFORE_DIST = 2.0         # 未看到桶时，距预设目标多远开始抬升 (m)
_ALIGN_TRIGGER_DIST = 2.8       # 进入多近距离后停船做 60 次精密 Yaw 对准 (m)；远于此距离时边走边微调航向
_STOP_BEFORE_DRUM = 0.0         # 看到桶后，相对桶中心提前停下的距离 (m, 0=停在正上方)
_FORWARD_WATCH_DOWN = True      # Yaw 对准抬升后锁死航向正向直推，下视一看到蓝桶立刻刹车（不盲信远距双目测距）
_DOWN_CONFIRM_HITS = 2          # 下视连续命中蓝桶帧数阈值，达到即刻刹车交给 drop_beacon
_FORWARD_OVERSHOOT_M = 2.0      # 锁 Yaw 直推允许超出估计/先验距离的最大裕量 (m)，超出则判定越界并退回定位点
_FORWARD_MAX_DIST_M = 9.5       # 锁 Yaw 直推硬上限距离 (m)
_FORWARD_LOOKAHEAD_M = 0.85     # 锁 Yaw 直推前瞻步长 (m；约 0.2~0.3m/s 掠过蓝桶确保下视稳抓且不拖沓)
_CRUISE_YAW_EMA = 0.20          # 远距接近阶段边走边对准的 Yaw EMA 系数
_MAX_YAW_STEP_DEG = 8.0         # 单次精密对准观测允许的最大跳变角 (deg)，抑制偶发单目误跳
_MAX_DRUM_OFFSET_FROM_PRESET = 4.0  # 双目 3D 估计相对预设蓝桶坐标的最大允许偏差 (m)，过滤远距误匹配跳点

# ── position.py 高置信度定位覆盖先验门限默认参数 ─────────────────────────────
_POS_OVERRIDE_ENABLED = True        # 当 /perception/objects 给出高置信度蓝桶定位时，允许突破 max_drum_offset_from_preset
_POS_OVERRIDE_MIN_QUALITY = 0.45    # position.py 定位质量阈值 (localization_quality >= 此值才采信)
_POS_OVERRIDE_MIN_OBS = 6           # position.py 最少累积射线观测数 (num_observations >= 此值才采信)
_POS_OVERRIDE_MAX_OFFSET = 8.0      # 覆盖先验门限时的最大允许偏差安全上限 (m)，防止远端异常点劫持航线
_POS_OVERRIDE_MAX_AGE = 5.0         # /perception/objects 缓存最大有效时长 (s)
_POS_OVERRIDE_AGREE_RADIUS = 1.5    # 突破先验门限时，双目 3D 点需与 position.py 估计一致的最大半径 (m)

# ── 推进与滤波默认参数 ───────────────────────────────────────────────────────
_FILTER_WINDOW = 6              # 蓝桶确认滑动窗口帧数
_FILTER_MIN_HITS = 3            # 窗口内至少命中帧数才确认看到蓝桶
_ADVANCE_STEP = 0.60            # 非阻塞推进每步前瞻量 (m)
_STEP_PERIOD = 0.10             # 推进主循环周期 (s)
_ARRIVE_TOLERANCE = 0.25        # 到达预设点/抬升点判据容差 (m)
_APPROACH_TIMEOUT = 150.0       # 接近阶段总超时 (s)
_DEPTH_TIMEOUT = 30.0           # 调深/抬升超时 (s)
_YAW_TURN_TIMEOUT = 20.0        # 初始转向超时 (s)

# ── 60 次 Yaw 对准默认参数 ───────────────────────────────────────────────────
_ALIGN_PRE_SETTLE_S = 0.8       # 进入 60 次对准前先原地停稳等待时长 (s)，消除前冲速度与俯仰晃动
_ALIGN_OBSERVATIONS = 60        # 航向对准观测与非阻塞 wset 次数
_ALIGN_INTERVAL = 0.05          # 每次观测间隔 (s)
_ALIGN_EMA_ALPHA = 0.25         # 对准目标 yaw 的 EMA 平滑系数
_ALIGN_MAX_MISSING_S = 2.5      # 对准期间允许连续丢失蓝桶的最长时长 (s)
_ALIGN_TIMEOUT = 30.0           # 对准阶段超时 (s)
_FINAL_MOVE_TIMEOUT = 120.0     # 对准抬升后最后直行到桶上方超时 (s)

# ── 浑水/漏检近距左右张望兜底参数 ────────────────────────────────────────────
_YAW_SCAN_ENABLED = True        # 距预设蓝桶 <= scan_trigger_dist 仍未看到时是否左右张望
_SCAN_TRIGGER_DIST = 3.0        # 触发原地左右张望的距离阈值 (m，建议 >= lift_before_dist)
_YAW_SCAN_ANGLE_DEG = 40.0      # 左右张望偏航角幅度 (deg)
_YAW_SCAN_HOLD_S = 1.2          # 每个张望角度停留观察时长 (s)
_YAW_SCAN_MIN_HITS = 2          # 张望期确认看到蓝桶的最少命中次数
_YAW_SCAN_TIMEOUT = 10.0        # 单次张望转向超时 (s)
_USE_FIELD_NAV = False          # 长距趋近蓝桶阶段是否启用调和势场(HPF)绕开中途障碍/立标


def _wrap_deg(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


def _angle_diff_deg(target: float, current: float) -> float:
    return _wrap_deg(target - current)


class DrumApproacher:
    """SAUVC 2027 蓝桶接近子任务：预设引导 + 前视检测 + 60×0.05s Yaw 对准 + 防撞抬升。"""

    def __init__(
        self,
        node: 'TaskRunnerNode',
        params: dict,
        *,
        clock=time.monotonic,
        sleep=time.sleep,
    ):
        self._node = node
        self._params = params or {}
        self._logger = node.get_logger()
        self._clock = clock
        self._sleep = sleep
        self._stopped = False

        # ── 检测与相机参数 ─────────────────────────────────────────────────
        self._drum_cid = int(self._params.get('drum_class_id', _DRUM_CLASS_ID))
        self._min_confidence = float(self._params.get('min_confidence', _MIN_CONFIDENCE))
        self._perception_max_age = float(
            self._params.get('perception_max_age', _PERCEPTION_MAX_AGE)
        )
        self._front_size = (
            int(self._params.get('front_image_width', _FRONT_IMAGE_WIDTH)),
            int(self._params.get('front_image_height', _FRONT_IMAGE_HEIGHT)),
        )
        self._front_hfov = float(self._params.get('front_hfov_deg', _FRONT_HFOV_DEG))
        self._front_offset_x = float(self._params.get('front_offset_x', _FRONT_OFFSET_X))
        self._front_half_baseline = float(
            self._params.get('front_half_baseline', _FRONT_HALF_BASELINE)
        )
        self._front_offset_z = float(self._params.get('front_offset_z', _FRONT_OFFSET_Z))
        self._min_tri_dist = float(
            self._params.get('min_triangulate_distance', _MIN_TRIANGULATE_DIST)
        )
        self._max_tri_dist = float(
            self._params.get('max_triangulate_distance', _MAX_TRIANGULATE_DIST)
        )
        self._max_ray_gap = float(self._params.get('max_ray_gap', _MAX_RAY_GAP))

        # ── 预设目标与深度参数 ─────────────────────────────────────────────
        self._target_x = float(self._params.get('target_x', _TARGET_X))
        self._target_y = float(self._params.get('target_y', _TARGET_Y))
        self._search_depth = float(self._params.get('search_depth', _SEARCH_DEPTH))
        self._lift_depth = float(self._params.get('lift_depth', _LIFT_DEPTH))
        self._lift_before_dist = max(
            0.3, float(self._params.get('lift_before_dist', _LIFT_BEFORE_DIST))
        )
        self._align_trigger_dist = max(
            self._lift_before_dist,
            float(self._params.get('align_trigger_dist', _ALIGN_TRIGGER_DIST)),
        )
        self._stop_before_drum = max(
            0.0, float(self._params.get('stop_before_drum', _STOP_BEFORE_DRUM))
        )
        self._cruise_yaw_ema = max(
            0.02, min(1.0, float(self._params.get('cruise_yaw_ema', _CRUISE_YAW_EMA)))
        )
        self._max_yaw_step_deg = max(
            1.0, float(self._params.get('max_yaw_step_deg', _MAX_YAW_STEP_DEG))
        )
        self._max_drum_offset = max(
            1.0,
            float(
                self._params.get(
                    'max_drum_offset_from_preset', _MAX_DRUM_OFFSET_FROM_PRESET
                )
            ),
        )
        self._pos_override_enabled = bool(
            self._params.get('position_override_enabled', _POS_OVERRIDE_ENABLED)
        )
        self._pos_override_min_quality = float(
            self._params.get('position_override_min_quality', _POS_OVERRIDE_MIN_QUALITY)
        )
        self._pos_override_min_obs = max(
            1, int(self._params.get('position_override_min_obs', _POS_OVERRIDE_MIN_OBS))
        )
        self._pos_override_max_offset = max(
            self._max_drum_offset,
            float(self._params.get('position_override_max_offset', _POS_OVERRIDE_MAX_OFFSET)),
        )
        self._pos_override_max_age = max(
            0.5, float(self._params.get('position_override_max_age', _POS_OVERRIDE_MAX_AGE))
        )
        self._pos_override_agree_radius = max(
            0.3,
            float(
                self._params.get('position_override_agree_radius', _POS_OVERRIDE_AGREE_RADIUS)
            ),
        )

        # ── 推进与滤波参数 ─────────────────────────────────────────────────
        self._filter_window = max(1, int(self._params.get('filter_window', _FILTER_WINDOW)))
        self._filter_min_hits = max(
            1,
            min(
                self._filter_window,
                int(self._params.get('filter_min_hits', _FILTER_MIN_HITS)),
            ),
        )
        self._advance_step = max(0.05, float(self._params.get('advance_step', _ADVANCE_STEP)))
        self._step_period = max(0.02, float(self._params.get('step_period', _STEP_PERIOD)))
        self._arrive_tol = max(0.05, float(self._params.get('arrive_tolerance', _ARRIVE_TOLERANCE)))
        self._approach_timeout = float(self._params.get('approach_timeout', _APPROACH_TIMEOUT))
        self._depth_timeout = float(self._params.get('depth_timeout', _DEPTH_TIMEOUT))
        self._yaw_turn_timeout = float(self._params.get('yaw_turn_timeout', _YAW_TURN_TIMEOUT))
        self._yaw_scan_enabled = bool(self._params.get('yaw_scan_enabled', _YAW_SCAN_ENABLED))
        self._scan_trigger_dist = max(
            self._lift_before_dist,
            float(self._params.get('scan_trigger_dist', _SCAN_TRIGGER_DIST)),
        )
        self._yaw_scan_angle_deg = abs(float(
            self._params.get('yaw_scan_angle_deg', _YAW_SCAN_ANGLE_DEG)
        ))
        self._yaw_scan_hold_s = max(0.0, float(self._params.get('yaw_scan_hold_s', _YAW_SCAN_HOLD_S)))
        self._yaw_scan_min_hits = max(1, int(self._params.get('yaw_scan_min_hits', _YAW_SCAN_MIN_HITS)))
        self._yaw_scan_timeout = max(1.0, float(self._params.get('yaw_scan_timeout', _YAW_SCAN_TIMEOUT)))

        # ── 60 次 Yaw 对准参数 ─────────────────────────────────────────────
        self._align_pre_settle_s = max(
            0.0, float(self._params.get('align_pre_settle_s', _ALIGN_PRE_SETTLE_S))
        )
        self._align_observations = max(
            1, int(self._params.get('align_observations', _ALIGN_OBSERVATIONS))
        )
        self._align_interval = max(
            0.01, float(self._params.get('align_interval', _ALIGN_INTERVAL))
        )
        self._align_ema_alpha = max(
            0.01, min(1.0, float(self._params.get('align_ema_alpha', _ALIGN_EMA_ALPHA)))
        )
        self._align_max_missing_s = max(
            0.2, float(self._params.get('align_max_missing_s', _ALIGN_MAX_MISSING_S))
        )
        self._use_field_nav = bool(self._params.get('use_field_nav', _USE_FIELD_NAV))
        self._field_tracker = (
            ObstacleFieldTracker(
                node,
                self._params,
                default_ignore_class_ids=(self._drum_cid, 4),
                default_inherit_orange=True,
                clock=clock,
            )
            if self._use_field_nav
            else None
        )
        self._align_timeout = float(self._params.get('align_timeout', _ALIGN_TIMEOUT))
        self._final_move_timeout = float(
            self._params.get('final_move_timeout', _FINAL_MOVE_TIMEOUT)
        )
        self._forward_watch_down = bool(
            self._params.get('forward_watch_down', _FORWARD_WATCH_DOWN)
        )
        self._down_confirm_hits = max(
            1, int(self._params.get('down_confirm_hits', _DOWN_CONFIRM_HITS))
        )
        self._forward_overshoot_m = max(
            0.5, float(self._params.get('forward_overshoot_m', _FORWARD_OVERSHOOT_M))
        )
        self._forward_max_dist_m = max(
            2.0, float(self._params.get('forward_max_dist_m', _FORWARD_MAX_DIST_M))
        )
        self._forward_lookahead_m = max(
            0.4, float(self._params.get('forward_lookahead_m', _FORWARD_LOOKAHEAD_M))
        )

        # ── 感知订阅（任务开始建立，结束销毁）──────────────────────────────
        self._lock = threading.Lock()
        self._front_detections: dict[str, tuple[float, DetectionArray]] = {}
        self._down_detections: dict[str, tuple[float, DetectionArray]] = {}
        self._tracked_objects: tuple[float, list[ObjectPosition]] | None = None
        self._detect_windows: dict[str, deque] = {
            'front_left': deque(maxlen=self._filter_window),
            'front_right': deque(maxlen=self._filter_window),
        }
        self._subs = []
        for cam in ('front_left', 'front_right'):
            sub = node.create_subscription(
                DetectionArray,
                f'/perception/detection/{cam}',
                lambda msg, c=cam: self._det_cb(c, msg),
                10,
            )
            self._subs.append(sub)
        for cam in ('down_left', 'down_right'):
            sub = node.create_subscription(
                DetectionArray,
                f'/perception/detection/{cam}',
                lambda msg, c=cam: self._down_det_cb(c, msg),
                10,
            )
            self._subs.append(sub)
        if self._pos_override_enabled:
            obj_sub = node.create_subscription(
                ObjectPositionArray,
                '/perception/objects',
                self._obj_cb,
                10,
            )
            self._subs.append(obj_sub)

        self._logger.info(
            f'DrumApproacher created: class_id={self._drum_cid}, '
            f'preset=({self._target_x:.2f}, {self._target_y:.2f}), '
            f'search_z={self._search_depth:.2f}m -> lift_z={self._lift_depth:.2f}m '
            f'(lift_before={self._lift_before_dist:.2f}m), '
            f'align={self._align_observations}x{self._align_interval:.3f}s'
        )

    def _det_cb(self, camera_name: str, msg: DetectionArray) -> None:
        has_drum = self._best_in_frame(msg) is not None
        with self._lock:
            self._front_detections[camera_name] = (self._clock(), msg)
            if camera_name in self._detect_windows:
                self._detect_windows[camera_name].append(1 if has_drum else 0)

    def _down_det_cb(self, camera_name: str, msg: DetectionArray) -> None:
        with self._lock:
            self._down_detections[camera_name] = (self._clock(), msg)

    def _has_down_drum(self) -> bool:
        """任一下视摄像头在有效窗口内看到蓝桶则返回 True（下视要求略高置信度防蓝色瓷砖误刹）。"""
        now = self._clock()
        down_min_conf = max(0.42, self._min_confidence)
        with self._lock:
            snap = dict(self._down_detections)
        for cam in ('down_left', 'down_right'):
            entry = snap.get(cam)
            if entry is None:
                continue
            ts, msg = entry
            if (now - ts) > self._perception_max_age:
                continue
            det = self._best_in_frame(msg)
            if det is not None and det.confidence >= down_min_conf:
                return True
        return False

    def _obj_cb(self, msg: ObjectPositionArray) -> None:
        with self._lock:
            self._tracked_objects = (self._clock(), list(msg.objects))

    def _get_confident_drum_object(self) -> tuple[float, float, float, float, int] | None:
        """返回 /perception/objects 中最高质量的高置信度蓝桶估计 (x, y, z, quality, n_obs)。"""
        if not self._pos_override_enabled:
            return None
        now = self._clock()
        with self._lock:
            entry = self._tracked_objects
        if entry is None or (now - entry[0]) > self._pos_override_max_age:
            return None
        best = None
        map_to_odom = getattr(self._node, 'map_to_odom', None)
        for obj in entry[1]:
            if int(obj.class_id) != self._drum_cid:
                continue
            q = float(obj.localization_quality)
            n = int(obj.num_observations)
            if q < self._pos_override_min_quality or n < self._pos_override_min_obs:
                continue
            ox, oy, oz = float(obj.world_x), float(obj.world_y), float(obj.world_z)
            if callable(map_to_odom):
                ox, oy, oz = map_to_odom(ox, oy, oz)
            if math.hypot(ox - self._target_x, oy - self._target_y) > self._pos_override_max_offset:
                continue
            if best is None or (q, n) > (best[3], best[4]):
                best = (ox, oy, oz, q, n)
        return best

    def _is_cancelled(self) -> bool:
        return bool(self._stopped or getattr(self._node, 'stopped', False))

    def _reset_filter(self) -> None:
        with self._lock:
            for win in self._detect_windows.values():
                win.clear()

    def _best_in_frame(self, msg: DetectionArray):
        best = None
        for det in msg.detections:
            if det.class_id != self._drum_cid:
                continue
            if det.confidence < self._min_confidence:
                continue
            if best is None or det.confidence > best.confidence:
                best = det
        return best

    def _is_drum_confirmed(self) -> bool:
        with self._lock:
            return any(
                sum(win) >= self._filter_min_hits
                for win in self._detect_windows.values()
            )

    def _current_pose_xyzyaw(self) -> tuple[float, float, float, float]:
        pose = getattr(self._node, '_robot_pose', None)
        if pose is not None:
            return float(pose[0]), float(pose[1]), float(pose[2]), float(pose[5])
        return (
            float(self._node._cmd_x),
            float(self._node._cmd_y),
            float(self._node._cmd_z),
            float(self._node._cmd_yaw),
        )

    def _lookup_pose(self, msg: DetectionArray):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        lookup = getattr(self._node, '_lookup_pose', None)
        if callable(lookup):
            pose = lookup(stamp)
            if pose is not None:
                return pose
        return getattr(self._node, '_robot_pose', None)

    def _is_valid_drum_3d(
        self, pos3d: tuple[float, float, float], cur_x: float, cur_y: float
    ) -> bool:
        """校验双目三角测距 3D 点是否在预设蓝桶合理邻域内，过滤远距像素抖动导致的近场跳点。

        若超出 ``max_drum_offset_from_preset`` 但仍在 ``position_override_max_offset`` 内，
        且 ``/perception/objects`` 提供了高置信度蓝桶定位并与双目点一致，则放行覆盖先验门限。
        """
        dist_from_auv = math.hypot(pos3d[0] - cur_x, pos3d[1] - cur_y)
        if dist_from_auv < 0.25:
            return False
        rem_dist = math.hypot(self._target_x - cur_x, self._target_y - cur_y)
        if rem_dist > 4.0 and dist_from_auv < 1.5:
            conf_obj = self._get_confident_drum_object()
            if (
                conf_obj is None
                or math.hypot(pos3d[0] - conf_obj[0], pos3d[1] - conf_obj[1])
                > self._pos_override_agree_radius
            ):
                return False
        offset_from_preset = math.hypot(
            pos3d[0] - self._target_x, pos3d[1] - self._target_y
        )
        if offset_from_preset <= self._max_drum_offset:
            return True
        if offset_from_preset <= self._pos_override_max_offset:
            conf_obj = self._get_confident_drum_object()
            if conf_obj is not None:
                agree_dist = math.hypot(pos3d[0] - conf_obj[0], pos3d[1] - conf_obj[1])
                if agree_dist <= self._pos_override_agree_radius:
                    return True
        return False

    def _measure_drum_bearing_and_pos(
        self,
    ) -> tuple[float, tuple[float, float, float] | None] | None:
        """返回 (target_yaw_deg, optional_3d_pos_odom)。优先双目三角测距，单目自动回退。"""
        now = self._clock()
        with self._lock:
            left_entry = self._front_detections.get('front_left')
            right_entry = self._front_detections.get('front_right')

        lmsg = left_entry[1] if (left_entry and now - left_entry[0] <= self._perception_max_age) else None
        rmsg = right_entry[1] if (right_entry and now - right_entry[0] <= self._perception_max_age) else None
        ld = self._best_in_frame(lmsg) if lmsg is not None else None
        rd = self._best_in_frame(rmsg) if rmsg is not None else None

        cur_x, cur_y, _, cur_yaw = self._current_pose_xyzyaw()

        # 1) 优先前视双目三角测距（带预设邻域门控，剔除远距单帧近场误跳）
        if ld is not None and rd is not None:
            lpose = self._lookup_pose(lmsg)
            rpose = self._lookup_pose(rmsg)
            if lpose is not None and rpose is not None:
                tri = triangulate_front(
                    (ld.pixel_x, ld.pixel_y),
                    (rd.pixel_x, rd.pixel_y),
                    lpose,
                    rpose,
                    self._front_size,
                    hfov_deg=self._front_hfov,
                    offset_x=self._front_offset_x,
                    half_baseline=self._front_half_baseline,
                    offset_z=self._front_offset_z,
                    min_distance=self._min_tri_dist,
                    max_distance=self._max_tri_dist,
                    max_ray_gap=self._max_ray_gap,
                )
                if tri is not None:
                    pos3d = (float(tri[0]), float(tri[1]), float(tri[2]))
                    if self._is_valid_drum_3d(pos3d, cur_x, cur_y):
                        dx = pos3d[0] - cur_x
                        dy = pos3d[1] - cur_y
                        bearing = math.degrees(math.atan2(dy, dx))
                        return _wrap_deg(bearing), pos3d

        # 2) 单目像素方位角回退（仅一侧看到或距离较远视差小时依然能稳稳对准 Yaw）
        det = ld if (ld is not None and (rd is None or ld.confidence >= rd.confidence)) else rd
        if det is None:
            return None
        w = float(self._front_size[0])
        fx = w / (2.0 * math.tan(math.radians(self._front_hfov) / 2.0))
        delta_yaw = math.degrees(math.atan2(float(det.pixel_x) - w / 2.0, fx))
        return _wrap_deg(cur_yaw + delta_yaw), None

    def _set_depth(self, target_z: float, label: str) -> bool:
        cur_x, cur_y, _, cur_yaw = self._current_pose_xyzyaw()
        self._logger.info(f'DrumApproacher: {label} -> z={target_z:.2f}m')
        ok, msg = self._node._send_action_goal(
            BasicMotion.Goal.SET,
            [cur_x, cur_y, target_z, cur_yaw],
            'z',
            timeout=self._depth_timeout,
        )
        if not ok:
            self._logger.error(f'DrumApproacher: {label} failed: {msg}')
            return False
        self._node._cmd_z = target_z
        return True

    def _align_yaw_to_drum(
        self, fixed_x: float, fixed_y: float, fixed_z: float
    ) -> tuple[bool, float, tuple[float, float] | None]:
        """执行 align_observations (默认 60) 次 Yaw 非阻塞 wset 对准蓝桶。"""
        deadline = self._clock() + self._align_timeout
        obs_count = 0
        filtered_yaw = None
        missing_since = None
        tri_xs: list[float] = []
        tri_ys: list[float] = []

        self._logger.info(
            f'DrumApproacher: entering yaw alignment '
            f'(pre_settle={self._align_pre_settle_s:.2f}s, '
            f'observations={self._align_observations}, '
            f'interval={self._align_interval:.3f}s, fixed z={fixed_z:.2f}m)'
        )

        # 先原地停船稳态，消除前冲惯性与抬头晃动后再开始 60 次双目观测
        if self._align_pre_settle_s > 0.0:
            self._node._send_action_goal(
                BasicMotion.Goal.STAY,
                [0.0, 0.0, 0.0, 0.0],
                '',
                timeout=3.0,
                quiet=True,
            )
            settle_end = self._clock() + self._align_pre_settle_s
            while self._clock() < settle_end and not self._is_cancelled():
                self._sleep(min(0.1, max(0.01, settle_end - self._clock())))
            if self._is_cancelled():
                return False, self._node._cmd_yaw, None
            fixed_x, fixed_y, _, _ = self._current_pose_xyzyaw()

        while obs_count < self._align_observations:
            tick = self._clock()
            if self._is_cancelled():
                return False, self._node._cmd_yaw, None
            if tick >= deadline:
                self._logger.warn(
                    f'DrumApproacher: yaw align timeout ({obs_count}/{self._align_observations})'
                )
                break

            meas = self._measure_drum_bearing_and_pos()
            if meas is None:
                if missing_since is None:
                    missing_since = tick
                elif (tick - missing_since) >= self._align_max_missing_s:
                    self._logger.warn(
                        f'DrumApproacher: drum lost for {tick - missing_since:.2f}s '
                        f'(obs={obs_count}/{self._align_observations})'
                    )
                    break
                self._sleep(self._align_interval)
                continue

            missing_since = None
            raw_yaw, pos3d = meas
            if pos3d is not None:
                tri_xs.append(pos3d[0])
                tri_ys.append(pos3d[1])

            if filtered_yaw is None:
                filtered_yaw = raw_yaw
            else:
                delta = _angle_diff_deg(raw_yaw, filtered_yaw)
                # 抑制偶发单目跳变（限制单步创新量在 ±max_yaw_step_deg 内）
                delta = max(-self._max_yaw_step_deg, min(self._max_yaw_step_deg, delta))
                filtered_yaw = _wrap_deg(filtered_yaw + self._align_ema_alpha * delta)

            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [fixed_x, fixed_y, fixed_z, filtered_yaw],
                'rz',
                timeout=2.0,
                quiet=True,
                update_only=True,
            )
            if not ok:
                if 'waiting for valid odom' in str(msg).lower() and not self._is_cancelled():
                    self._logger.warn(f'DrumApproacher: transient align wset: {msg}, retrying')
                    self._sleep(self._align_interval)
                    continue
                self._logger.error(f'DrumApproacher: yaw align wset failed: {msg}')
                return False, self._node._cmd_yaw, None

            self._node._cmd_yaw = filtered_yaw
            obs_count += 1
            if obs_count == 1 or obs_count % 15 == 0 or obs_count == self._align_observations:
                self._logger.info(
                    f'DrumApproacher: align obs {obs_count}/{self._align_observations} '
                    f'raw_yaw={raw_yaw:.1f}° -> wset yaw={filtered_yaw:.1f}° '
                    f'(stereo_pts={len(tri_xs)})'
                )

            elapsed = self._clock() - tick
            if elapsed < self._align_interval:
                self._sleep(self._align_interval - elapsed)

        if obs_count == 0 or filtered_yaw is None:
            return False, self._node._cmd_yaw, None

        est_xy = None
        if tri_xs:
            tri_xs.sort()
            tri_ys.sort()
            mid = len(tri_xs) // 2
            est_xy = (tri_xs[mid], tri_ys[mid])
        return True, filtered_yaw, est_xy

    def _yaw_scan_for_drum(self, cur_x: float, cur_y: float, depth: float, base_yaw: float) -> float | None:
        """距预设蓝桶近距离仍未发现时，原地左右张望寻找；返回发现方向 yaw 或 None。"""
        if not self._yaw_scan_enabled or self._yaw_scan_angle_deg < 1.0:
            return None
        for offset, side_name in ((-self._yaw_scan_angle_deg, 'LEFT'), (self._yaw_scan_angle_deg, 'RIGHT')):
            if self._is_cancelled():
                return None
            scan_yaw = _wrap_deg(base_yaw + offset)
            self._logger.info(
                f'DrumApproacher: drum unseen at scan_trigger_dist, looking {side_name} -> '
                f'yaw={scan_yaw:.1f}° (hold={self._yaw_scan_hold_s:.2f}s)'
            )
            ok, _ = self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [cur_x, cur_y, depth, scan_yaw],
                'rz',
                timeout=self._yaw_scan_timeout,
                quiet=True,
            )
            if not ok:
                continue
            self._node._cmd_yaw = scan_yaw
            hits = 0
            hold_end = self._clock() + self._yaw_scan_hold_s
            while self._clock() < hold_end and not self._is_cancelled():
                if self._measure_drum_bearing_and_pos() is not None:
                    hits += 1
                    if hits >= self._yaw_scan_min_hits:
                        self._logger.info(
                            f'DrumApproacher: yaw scan spotted blue drum on {side_name} '
                            f'(yaw={scan_yaw:.1f}°, hits={hits})'
                        )
                        return scan_yaw
                self._sleep(min(0.10, max(0.0, hold_end - self._clock())))

        # 未发现则恢复原朝向
        self._node._send_action_goal(
            BasicMotion.Goal.SET,
            [cur_x, cur_y, depth, base_yaw],
            'rz',
            timeout=self._yaw_scan_timeout,
            quiet=True,
        )
        self._node._cmd_yaw = base_yaw
        return None

    def execute(self) -> bool:
        """执行完整蓝桶接近流程。"""
        # 0. 将带噪蓝桶先验钳制到池壁安全内边界，防止大先验噪声顶向南墙
        if self._field_tracker is not None:
            bounds = self._field_tracker._effective_bounds_xy()
            if bounds is not None:
                bxmin, bxmax, bymin, bymax = bounds
                margin = 0.85
                if bxmin + margin < bxmax - margin and bymin + margin < bymax - margin:
                    cx_tgt = max(bxmin + margin, min(bxmax - margin, self._target_x))
                    cy_tgt = max(bymin + margin, min(bymax - margin, self._target_y))
                    if cx_tgt != self._target_x or cy_tgt != self._target_y:
                        self._logger.warn(
                            f'DrumApproacher: clamped preset target '
                            f'({self._target_x:.2f},{self._target_y:.2f}) -> '
                            f'({cx_tgt:.2f},{cy_tgt:.2f}) inside pool bounds'
                        )
                        self._target_x, self._target_y = cx_tgt, cy_tgt

        # 1. 下潜至搜桶深度
        set_ind = getattr(self._node, 'set_indicator', None)
        if callable(set_ind):
            set_ind('transit')
        if not self._set_depth(self._search_depth, 'dive to search_depth'):
            return False

        # 2. 原地转向指向预设蓝桶坐标
        cur_x, cur_y, _, cur_yaw = self._current_pose_xyzyaw()
        dx0 = self._target_x - cur_x
        dy0 = self._target_y - cur_y
        dist0 = math.hypot(dx0, dy0)
        if dist0 > self._arrive_tol:
            heading = _wrap_deg(math.degrees(math.atan2(dy0, dx0)))
            self._logger.info(
                f'DrumApproacher: turning toward preset ({self._target_x:.2f}, {self._target_y:.2f}) '
                f'dist={dist0:.2f}m yaw={heading:.1f}°'
            )
            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [cur_x, cur_y, self._search_depth, heading],
                'rz',
                timeout=self._yaw_turn_timeout,
            )
            if not ok:
                self._logger.error(f'DrumApproacher: initial yaw turn failed: {msg}')
                return False
            self._node._cmd_yaw = heading
        else:
            heading = cur_yaw

        # 3. 多段连续对准推进：
        #    - 远距 (dist > align_trigger_dist)：边前视监视蓝桶边推进，看到蓝桶时实时微调航向
        #    - 近距 (dist <= align_trigger_dist)：看到蓝桶立刻停船做 60×0.05s 精密对准
        #    - 保底 (dist <= lift_before_dist)：始终未看到蓝桶则提前抬升防撞
        self._reset_filter()
        deadline = self._clock() + self._approach_timeout
        spotted = False
        ever_spotted = False
        scanned = False
        consecutive_set_failures = 0
        close_trigger_hits = 0

        while self._clock() < deadline and not self._is_cancelled():
            tick = self._clock()
            cur_x, cur_y, _, _ = self._current_pose_xyzyaw()
            rem_x = self._target_x - cur_x
            rem_y = self._target_y - cur_y
            rem_dist = math.hypot(rem_x, rem_y)

            meas_now = self._measure_drum_bearing_and_pos()
            drum_dist = rem_dist
            if meas_now is not None and meas_now[1] is not None:
                drum_dist = math.hypot(meas_now[1][0] - cur_x, meas_now[1][1] - cur_y)
            else:
                conf_obj = self._get_confident_drum_object()
                if conf_obj is not None:
                    drum_dist = math.hypot(conf_obj[0] - cur_x, conf_obj[1] - cur_y)

            if self._is_drum_confirmed():
                if not ever_spotted:
                    ever_spotted = True
                    ind_det = getattr(self._node, 'indicate_detect', None)
                    if callable(ind_det):
                        ind_det()
                    self._logger.info(
                        f'DrumApproacher: blue drum spotted at ({cur_x:.2f}, {cur_y:.2f}), '
                        f'est_dist={drum_dist:.2f}m (trigger={self._align_trigger_dist:.2f}m)'
                    )
                if drum_dist <= self._align_trigger_dist:
                    close_trigger_hits += 1
                else:
                    close_trigger_hits = 0
                if close_trigger_hits >= 3:
                    spotted = True
                    self._logger.info(
                        f'DrumApproacher: within align_trigger_dist ({drum_dist:.2f}m <= '
                        f'{self._align_trigger_dist:.2f}m, hits={close_trigger_hits}) -> starting 60x precision yaw align'
                    )
                    break
                # 远距阶段：边走边连续微调航向对准蓝桶
                if meas_now is not None:
                    delta = _angle_diff_deg(meas_now[0], heading)
                    delta = max(-self._max_yaw_step_deg, min(self._max_yaw_step_deg, delta))
                    heading = _wrap_deg(heading + self._cruise_yaw_ema * delta)

            # 浑水/漏检降级：距预设点 <= scan_trigger_dist 仍未看到蓝桶 -> 原地左右张望一次
            if (
                not ever_spotted
                and not scanned
                and self._yaw_scan_enabled
                and rem_dist <= self._scan_trigger_dist
            ):
                scanned = True
                found_yaw = self._yaw_scan_for_drum(cur_x, cur_y, self._search_depth, heading)
                if found_yaw is not None:
                    ever_spotted = True
                    spotted = True
                    heading = found_yaw
                    break

            # 未进入精密对准但已距预设点 <= lift_before_dist -> 立刻退出低空搜桶并抬升！
            if rem_dist <= self._lift_before_dist:
                self._logger.info(
                    f'DrumApproacher: within lift_before_dist ({rem_dist:.2f}m <= '
                    f'{self._lift_before_dist:.2f}m) -> lifting early'
                )
                break

            step = min(rem_dist - self._lift_before_dist + self._arrive_tol, self._advance_step)
            step = max(0.15, min(rem_dist, step))
            if self._field_tracker is not None and (not ever_spotted or rem_dist > self._align_trigger_dist):
                field_step = max(step, float(self._params.get('field_step_dist_m', 1.25)))
                tx, ty, tangent_yaw, n_obs = self._field_tracker.plan_step(
                    (cur_x, cur_y), (self._target_x, self._target_y), min(rem_dist, field_step)
                )
                delta = _angle_diff_deg(tangent_yaw, heading)
                delta = max(-self._max_yaw_step_deg, min(self._max_yaw_step_deg, delta))
                heading = _wrap_deg(heading + (0.45 if n_obs > 0 else 0.25) * delta)
            elif ever_spotted and meas_now is not None:
                # 远距已看到蓝桶：沿当前视觉修正后的 heading 向前推进
                rad = math.radians(heading)
                tx = cur_x + step * math.cos(rad)
                ty = cur_y + step * math.sin(rad)
            else:
                ux, uy = rem_x / rem_dist, rem_y / rem_dist
                tx = cur_x + ux * step
                ty = cur_y + uy * step

            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [tx, ty, self._search_depth, heading],
                'xyrz',
                timeout=2.0,
                quiet=True,
                update_only=True,
            )
            if not ok:
                consecutive_set_failures += 1
                if 'waiting for valid odom' in str(msg).lower() and consecutive_set_failures <= 5:
                    self._logger.warn(
                        f'DrumApproacher: transient SET ({consecutive_set_failures}/5): {msg}'
                    )
                    self._sleep(self._step_period)
                    continue
                self._logger.error(f'DrumApproacher: approach SET failed: {msg}')
                return False
            consecutive_set_failures = 0
            self._node._cmd_x, self._node._cmd_y, self._node._cmd_yaw = tx, ty, heading

            elapsed = self._clock() - tick
            if elapsed < self._step_period:
                self._sleep(self._step_period - elapsed)

        if self._is_cancelled():
            return False

        # 4A. 若识别到蓝桶 -> (HPF 绕障后先回正朝向) -> 60×0.05s Yaw 对准 -> 抬升 -> 直行至桶上方
        if spotted:
            if callable(set_ind):
                set_ind('aligning')
            cur_x, cur_y, _, cur_yaw = self._current_pose_xyzyaw()
            preset_yaw = _wrap_deg(
                math.degrees(math.atan2(self._target_y - cur_y, self._target_x - cur_x))
            ) if math.hypot(self._target_x - cur_x, self._target_y - cur_y) > 0.2 else heading
            if self._use_field_nav and abs(_angle_diff_deg(preset_yaw, cur_yaw)) > 8.0:
                if self._measure_drum_bearing_and_pos() is None:
                    self._logger.info(
                        f'DrumApproacher: re-centering yaw after HPF detour '
                        f'{cur_yaw:.1f}° -> {preset_yaw:.1f}° before visual align'
                    )
                    self._node._send_action_goal(
                        BasicMotion.Goal.SET,
                        [cur_x, cur_y, self._search_depth, preset_yaw],
                        'rz',
                        timeout=self._yaw_turn_timeout,
                    )
                    self._node._cmd_yaw = preset_yaw
                    heading = preset_yaw
            aligned_ok, aligned_yaw, est_xy = self._align_yaw_to_drum(
                cur_x, cur_y, self._search_depth
            )
            if callable(set_ind):
                set_ind('working')
            if not self._set_depth(self._lift_depth, 'lift to lift_depth after yaw align'):
                return False

            cur_x, cur_y, _, _ = self._current_pose_xyzyaw()
            # 构造最佳蓝桶定位点用于计算越界上限和越界回退锚点
            conf_obj = self._get_confident_drum_object() if aligned_ok else None
            best_xy: tuple[float, float] = (self._target_x, self._target_y)
            cand_dists: list[float] = [
                math.hypot(self._target_x - cur_x, self._target_y - cur_y)
            ]
            if est_xy is not None:
                best_xy = est_xy
                cand_dists.append(math.hypot(est_xy[0] - cur_x, est_xy[1] - cur_y))
            if conf_obj is not None:
                best_xy = (conf_obj[0], conf_obj[1])
                cand_dists.append(math.hypot(conf_obj[0] - cur_x, conf_obj[1] - cur_y))
                self._logger.info(
                    f'DrumApproacher: high-confidence position.py reference '
                    f'({conf_obj[0]:.2f}, {conf_obj[1]:.2f}, q={conf_obj[3]:.2f}, n={conf_obj[4]})'
                )

            if aligned_ok and self._forward_watch_down:
                # 锁 Yaw 正向直推 + 下视截停：和穿门一致，不依赖远距双目测距提前停车
                max_fwd = min(
                    self._forward_max_dist_m,
                    max(2.5, max(cand_dists) + self._forward_overshoot_m),
                )
                rad = math.radians(aligned_yaw)
                start_x, start_y = cur_x, cur_y
                deadline_fwd = self._clock() + self._final_move_timeout
                down_hits = 0
                found_down = False
                self._logger.info(
                    f'DrumApproacher: locked-yaw forward cruise yaw={aligned_yaw:.1f}° '
                    f'at z={self._lift_depth:.2f}m (watching down cam, max_dist={max_fwd:.2f}m)'
                )
                while self._clock() < deadline_fwd and not self._is_cancelled():
                    tick = self._clock()
                    rx, ry, _, _ = self._current_pose_xyzyaw()
                    if self._has_down_drum():
                        down_hits += 1
                        if down_hits >= self._down_confirm_hits:
                            found_down = True
                            self._node._send_action_goal(
                                BasicMotion.Goal.STAY,
                                [0.0, 0.0, 0.0, 0.0],
                                '',
                                timeout=2.0,
                                quiet=True,
                            )
                            self._node._cmd_x, self._node._cmd_y = rx, ry
                            self._node._cmd_z, self._node._cmd_yaw = self._lift_depth, aligned_yaw
                            self._logger.info(
                                f'DrumApproacher: down camera spotted blue drum at '
                                f'({rx:.2f}, {ry:.2f}, z={self._lift_depth:.2f}m, hits={down_hits}) -> braking!'
                            )
                            return True
                    else:
                        down_hits = 0

                    # 沿锁死航向的投影推进距离
                    proj = (rx - start_x) * math.cos(rad) + (ry - start_y) * math.sin(rad)
                    if proj >= max_fwd:
                        self._logger.warn(
                            f'DrumApproacher: exceeded forward bound ({proj:.2f}m >= {max_fwd:.2f}m) '
                            f'without down-cam hit -> falling back to best anchor ({best_xy[0]:.2f}, {best_xy[1]:.2f})'
                        )
                        break

                    rem_fwd = max(0.2, max_fwd - proj)
                    look = min(rem_fwd, self._forward_lookahead_m)
                    tx = start_x + (proj + look) * math.cos(rad)
                    ty = start_y + (proj + look) * math.sin(rad)
                    bounds = (
                        self._field_tracker._effective_bounds_xy()
                        if self._field_tracker is not None
                        else None
                    )
                    if bounds is not None:
                        bxmin, bxmax, bymin, bymax = bounds
                        margin = 0.65
                        cxmin, cxmax = bxmin + margin, bxmax - margin
                        cymin, cymax = bymin + margin, bymax - margin
                        if cxmin < cxmax and cymin < cymax:
                            clamped_tx = max(cxmin, min(cxmax, tx))
                            clamped_ty = max(cymin, min(cymax, ty))
                            if (
                                (clamped_tx != tx or clamped_ty != ty)
                                and math.hypot(clamped_tx - rx, clamped_ty - ry) < 0.30
                            ):
                                self._logger.warn(
                                    f'DrumApproacher: forward cruise reached pool wall safety boundary '
                                    f'at ({rx:.2f}, {ry:.2f}) -> breaking to fallback anchor'
                                )
                                break
                            tx, ty = clamped_tx, clamped_ty
                    self._node._send_action_goal(
                        BasicMotion.Goal.SET,
                        [tx, ty, self._lift_depth, aligned_yaw],
                        'xyzrz',
                        timeout=2.0,
                        quiet=True,
                        update_only=True,
                    )
                    self._node._cmd_x, self._node._cmd_y = tx, ty
                    self._node._cmd_z, self._node._cmd_yaw = self._lift_depth, aligned_yaw
                    dt = self._clock() - tick
                    if dt < self._step_period:
                        self._sleep(self._step_period - dt)

                if self._is_cancelled():
                    return False
                if not found_down:
                    # 越界降级：回到最佳定位锚点，交给 drop_beacon 升高并切向螺旋下视搜桶
                    back_yaw = _wrap_deg(math.degrees(math.atan2(best_xy[1] - cur_y, best_xy[0] - cur_x)))
                    rx, ry, _, _ = self._current_pose_xyzyaw()
                    back_yaw = _wrap_deg(math.degrees(math.atan2(best_xy[1] - ry, best_xy[0] - rx)))
                    self._logger.info(
                        f'DrumApproacher: returning to anchor ({best_xy[0]:.2f}, {best_xy[1]:.2f}) '
                        f'for elevated downward search (yaw={back_yaw:.1f}°)'
                    )
                    self._node._send_action_goal(
                        BasicMotion.Goal.WMOVE,
                        [best_xy[0], best_xy[1], self._lift_depth, back_yaw],
                        'xyzrz',
                        timeout=self._final_move_timeout,
                    )
                    self._node._cmd_x, self._node._cmd_y = best_xy[0], best_xy[1]
                    self._node._cmd_z, self._node._cmd_yaw = self._lift_depth, back_yaw
                    return True

            if aligned_ok and est_xy is not None:
                dx = est_xy[0] - cur_x
                dy = est_xy[1] - cur_y
                dist_to_drum = max(0.0, math.hypot(dx, dy) - self._stop_before_drum)
                rad = math.radians(aligned_yaw)
                final_x = cur_x + dist_to_drum * math.cos(rad)
                final_y = cur_y + dist_to_drum * math.sin(rad)
                self._logger.info(
                    f'DrumApproacher: moving to triangulated drum ({final_x:.2f}, {final_y:.2f}) '
                    f'dist={dist_to_drum:.2f}m at z={self._lift_depth:.2f}m yaw={aligned_yaw:.1f}°'
                )
            else:
                # 单目对准回退：沿已对准航向走预设剩余距离
                dist_to_preset = max(
                    0.0,
                    math.hypot(self._target_x - cur_x, self._target_y - cur_y)
                    - self._stop_before_drum,
                )
                rad = math.radians(aligned_yaw)
                final_x = cur_x + dist_to_preset * math.cos(rad)
                final_y = cur_y + dist_to_preset * math.sin(rad)
                self._logger.info(
                    f'DrumApproacher: moving along aligned yaw={aligned_yaw:.1f}° '
                    f'dist={dist_to_preset:.2f}m -> ({final_x:.2f}, {final_y:.2f}) '
                    f'at z={self._lift_depth:.2f}m'
                )

            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.WMOVE,
                [final_x, final_y, self._lift_depth, aligned_yaw],
                'xyzrz',
                timeout=self._final_move_timeout,
            )
            if not ok:
                self._logger.error(f'DrumApproacher: final WMOVE failed: {msg}')
                return False
            self._node._cmd_x, self._node._cmd_y = final_x, final_y
            self._node._cmd_z, self._node._cmd_yaw = self._lift_depth, aligned_yaw
            self._logger.info(
                f'DrumApproacher: arrived over blue drum at '
                f'({final_x:.2f}, {final_y:.2f}, z={self._lift_depth:.2f}m, yaw={aligned_yaw:.1f}°)'
            )
            return True

        # 4B. 若未识别到蓝桶 -> 已到距预设点 <= lift_before_dist -> 抬升后安全驶抵目标点
        if not self._set_depth(self._lift_depth, 'lift to lift_depth before preset target'):
            return False

        fallback_x, fallback_y = self._target_x, self._target_y
        conf_obj = self._get_confident_drum_object()
        if conf_obj is not None:
            fallback_x, fallback_y = conf_obj[0], conf_obj[1]
            self._logger.info(
                f'DrumApproacher: unseen by front stereo, redirecting to high-confidence '
                f'position.py drum ({fallback_x:.2f}, {fallback_y:.2f}, '
                f'q={conf_obj[3]:.2f}, n={conf_obj[4]})'
            )
        else:
            self._logger.info(
                f'DrumApproacher: finishing approach to preset '
                f'({fallback_x:.2f}, {fallback_y:.2f}, z={self._lift_depth:.2f}m)'
            )
        ok, msg = self._node._send_action_goal(
            BasicMotion.Goal.WMOVE,
            [fallback_x, fallback_y, self._lift_depth, heading],
            'xyzrz',
            timeout=self._final_move_timeout,
        )
        if not ok:
            self._logger.error(f'DrumApproacher: preset WMOVE failed: {msg}')
            return False
        self._node._cmd_x, self._node._cmd_y = fallback_x, fallback_y
        self._node._cmd_z, self._node._cmd_yaw = self._lift_depth, heading
        self._logger.info(
            f'DrumApproacher: arrived at fallback target '
            f'({fallback_x:.2f}, {fallback_y:.2f}, z={self._lift_depth:.2f}m)'
        )
        return True

    def stop(self) -> None:
        self._stopped = True

    def destroy(self) -> None:
        if self._field_tracker is not None:
            try:
                self._field_tracker.destroy()
            except Exception:
                pass
            self._field_tracker = None
        for sub in self._subs:
            try:
                self._node.destroy_subscription(sub)
            except Exception:
                pass
        self._subs.clear()
        self._logger.info('DrumApproacher destroyed')
