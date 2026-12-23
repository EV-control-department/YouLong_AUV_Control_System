"""SAUVC 2027 三色立标撞击任务（红/黄/蓝立标通用独立模块）。

所有可调参数集中在文件顶部并可通过 ``tasks.json`` 覆盖，便于池边/仿真快速调参。

执行流程（支持串联 3 个 ``bump_flare`` 任务，按规则/抽签顺序依次撞击红→黄→蓝）：
1. **调至撞标深度**：下潜/抬升至 ``bump_depth``（默认 1.45 m；立标在池底 2.0 m 向上
   高 0.80 m 即 ``z ∈ [1.20, 2.00]``，1.45 m 既正对立标中上部保证船体实撞，又距池底
   留足安全余量）；
2. **转向并朝预设立标坐标推进**：原地转向指向预设 ``(target_x, target_y)``，边前视监视
   目标立标类别（``red=5`` / ``yellow=7`` / ``blue=1``）边多段连续微调航向推进；
3. **可选原地左右扫视兜底**：若逼近至 ``scan_trigger_dist``（默认 3.5 m）仍未看到标杆，
   原地停船执行 ``±yaw_scan_angle_deg``（默认 45°）左右扫视，看到后立刻对准；
4. **停稳 + 60×0.05 s 精密 Yaw 对准与双目定距**：进入 ``align_trigger_dist``（默认 4.5 m）
   并确认看到目标立标后，先 ``STAY`` 停稳 ``align_pre_settle_s``（默认 0.8 s），再执行
   60 次非阻塞 ``SET (axes='rz', update_only=True)`` 对准标杆并采集中位数双目测距；
5. **直行撞标 + 后退脱离**：沿对准航向执行 ``BMOVE x = dist + bump_overshoot`` 实撞标杆，
   随后执行 ``BMOVE x = -retreat_distance``（默认 -1.2 m）安全倒车脱离，准备前往下一目标。
"""

from __future__ import annotations

from collections import deque
import math
import threading
import time
from typing import TYPE_CHECKING

from uv_msgs.action import BasicMotion
from uv_msgs.msg import DetectionArray

from .stereo_alignment import triangulate_front

if TYPE_CHECKING:
    from .task_runner import TaskRunnerNode


# ── 颜色到 YOLO 类别 ID 映射（与 SAUVC_2027_yolo11n.pt 一致）──────────────────
_COLOR_TO_CLASS_ID = {
    'blue': 1,    # 1: blue_stick
    'red': 5,     # 5: red_stick
    'yellow': 7,  # 7: yellow_stick
}

# ── 目标类别与前视相机几何默认参数（均可在 tasks.json 中覆盖）────────────────
_FLARE_COLOR = 'red'            # 默认撞击颜色：'red' / 'yellow' / 'blue'
_MIN_CONFIDENCE = 0.50          # 目标立标最低置信度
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

# ── 预设目标、深度与撞击默认参数 ─────────────────────────────────────────────
_TARGET_X = 16.7                # 预设立标 odom X (m) — 默认 flare_red (36,-5) 相对起点 (32,11.7)
_TARGET_Y = 4.0                 # 预设立标 odom Y (m)
_TRANSIT_DEPTH = 1.15           # 远距巡航深度 (m)：高于桶顶 1.69m，防止离开蓝桶区时刮挂桶沿
_BUMP_DEPTH = 1.45              # 撞标工作深度 (m)；立标顶 1.20m、底 2.00m，1.45m 稳撞中上部
_ALIGN_TRIGGER_DIST = 4.5       # 进入多近距离后停船下潜做 60 次精密 Yaw 对准 (m)
_SCAN_TRIGGER_DIST = 3.5        # 距预设点多近仍未见标杆时触发原地左右扫视 (m)
_MAX_FLARE_OFFSET_FROM_PRESET = 4.5  # 双目 3D 估计相对预设坐标的最大允许偏差 (m)
_CRUISE_YAW_EMA = 0.20          # 远距接近阶段边走边对准的 Yaw EMA 系数
_MAX_YAW_STEP_DEG = 8.0         # 单次观测允许的最大航向跳变角 (deg)
_BUMP_OVERSHOOT = 0.45          # 撞击穿透余量 (m)：在测距距离上多前冲该距离确保实撞
_MAX_BUMP_DISTANCE = 9.0        # 单次直撞允许的最大前冲距离安全上限 (m)
_CONTACT_DETECT_DIST = 0.90     # 距立标该距离内若船体受阻停滞，判定为物理撞击成功 (m)
_CONTACT_STALL_S = 1.2          # 受阻停滞确认时长 (s)
_CONTACT_STALL_MOVE = 0.05      # 停滞判据：该时长内位移小于此值 (m)
_RETREAT_DISTANCE = 1.2         # 撞完后倒车脱离距离 (m, >0 执行 bmovex -retreat_distance)

# ── 渐扩螺旋/画圈扫撞兜底默认参数（未检测到物理撞击停滞时才触发）──────────────
_SPIRAL_FALLBACK_ENABLED = True # 直线撞标未确认物理接触时，是否启用渐扩螺旋扫撞
_SPIRAL_START_RADIUS = 0.30     # 螺旋起始半径 (m)
_SPIRAL_MAX_RADIUS = 1.20       # 螺旋最大半径 (m)
_SPIRAL_RADIUS_STEP = 0.35      # 每转一圈增加的半径 (m)
_SPIRAL_ANGLE_STEP_DEG = 45.0   # 每个航点之间的圆心角步长 (deg)
_SPIRAL_TIMEOUT = 45.0          # 螺旋扫撞阶段超时 (s)
_SPIRAL_WAYPOINT_TIMEOUT = 8.0  # 单个螺旋航点 WMOVE 超时 (s)

# ── 推进、滤波与原地扫视默认参数 ─────────────────────────────────────────────
_FILTER_WINDOW = 6              # 立标确认滑动窗口帧数
_FILTER_MIN_HITS = 3            # 窗口内至少命中帧数才确认看到目标立标
_ADVANCE_STEP = 0.60            # 非阻塞推进每步前瞻量 (m)
_STEP_PERIOD = 0.10             # 推进主循环周期 (s)
_ARRIVE_TOLERANCE = 0.25        # 到达预设点判据容差 (m)
_APPROACH_TIMEOUT = 150.0       # 接近阶段总超时 (s)
_DEPTH_TIMEOUT = 45.0           # 调深超时 (s)
_YAW_TURN_TIMEOUT = 20.0        # 转向超时 (s)
_YAW_SCAN_ENABLED = True        # 接近预设点仍未看到时是否原地左右扫视找标
_YAW_SCAN_ANGLE_DEG = 45.0      # 原地左右扫视偏航角幅度 (deg)
_YAW_SCAN_HOLD_S = 1.5          # 每个扫视角度停留观察时长 (s)
_YAW_SCAN_MIN_HITS = 2          # 扫视期确认看到目标立标的最少命中次数

# ── 60 次 Yaw 对准与撞击超时默认参数 ─────────────────────────────────────────
_ALIGN_PRE_SETTLE_S = 0.8       # 进入 60 次对准前先 STAY 停稳时长 (s)
_ALIGN_OBSERVATIONS = 60        # 航向对准观测与非阻塞 wset 次数
_ALIGN_MIN_OBSERVATIONS = 10    # 攒够该次数观测后若丢标仍按已收敛航向撞击
_ALIGN_INTERVAL = 0.05          # 每次观测间隔 (s)
_ALIGN_EMA_ALPHA = 0.25         # 对准目标 yaw 的 EMA 平滑系数
_ALIGN_MAX_MISSING_S = 3.0      # 对准期间允许连续丢失标杆的最长时长 (s)
_ALIGN_TIMEOUT = 30.0           # 对准阶段超时 (s)
_BUMP_TIMEOUT = 45.0            # 直行撞击 bmovex 超时 (s)
_RETREAT_TIMEOUT = 25.0         # 倒车脱离 bmovex 超时 (s)


def _wrap_deg(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


def _angle_diff_deg(target: float, current: float) -> float:
    return _wrap_deg(target - current)


class FlareBumper:
    """SAUVC 2027 单色立标撞击子任务：预设引导 + 视觉对准 + 直行实撞 + 倒车脱离。"""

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

        # ── 目标颜色/类别与相机参数 ────────────────────────────────────────
        self._flare_color = str(
            self._params.get('flare_color', _FLARE_COLOR)
        ).strip().lower()
        default_cid = _COLOR_TO_CLASS_ID.get(self._flare_color, 5)
        self._flare_cid = int(self._params.get('flare_class_id', default_cid))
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

        # ── 预设目标、深度与撞击参数 ───────────────────────────────────────
        self._target_x = float(self._params.get('target_x', _TARGET_X))
        self._target_y = float(self._params.get('target_y', _TARGET_Y))
        self._transit_depth = float(self._params.get('transit_depth', _TRANSIT_DEPTH))
        self._bump_depth = float(self._params.get('bump_depth', _BUMP_DEPTH))
        self._align_trigger_dist = max(
            1.0, float(self._params.get('align_trigger_dist', _ALIGN_TRIGGER_DIST))
        )
        self._scan_trigger_dist = max(
            0.5, float(self._params.get('scan_trigger_dist', _SCAN_TRIGGER_DIST))
        )
        self._max_flare_offset = max(
            1.0,
            float(
                self._params.get(
                    'max_flare_offset_from_preset', _MAX_FLARE_OFFSET_FROM_PRESET
                )
            ),
        )
        self._cruise_yaw_ema = max(
            0.02, min(1.0, float(self._params.get('cruise_yaw_ema', _CRUISE_YAW_EMA)))
        )
        self._max_yaw_step_deg = max(
            1.0, float(self._params.get('max_yaw_step_deg', _MAX_YAW_STEP_DEG))
        )
        self._bump_overshoot = max(
            0.0, float(self._params.get('bump_overshoot', _BUMP_OVERSHOOT))
        )
        self._max_bump_dist = max(
            1.0, float(self._params.get('max_bump_distance', _MAX_BUMP_DISTANCE))
        )
        self._contact_detect_dist = max(
            0.3, float(self._params.get('contact_detect_dist', _CONTACT_DETECT_DIST))
        )
        self._contact_stall_s = max(
            0.3, float(self._params.get('contact_stall_s', _CONTACT_STALL_S))
        )
        self._contact_stall_move = max(
            0.01, float(self._params.get('contact_stall_move', _CONTACT_STALL_MOVE))
        )
        self._retreat_dist = max(
            0.0, float(self._params.get('retreat_distance', _RETREAT_DISTANCE))
        )
        self._spiral_enabled = bool(
            self._params.get('spiral_fallback_enabled', _SPIRAL_FALLBACK_ENABLED)
        )
        self._spiral_start_radius = max(
            0.1, float(self._params.get('spiral_start_radius', _SPIRAL_START_RADIUS))
        )
        self._spiral_max_radius = max(
            self._spiral_start_radius,
            float(self._params.get('spiral_max_radius', _SPIRAL_MAX_RADIUS)),
        )
        self._spiral_radius_step = max(
            0.05, float(self._params.get('spiral_radius_step', _SPIRAL_RADIUS_STEP))
        )
        self._spiral_angle_step_deg = max(
            10.0, min(90.0, float(self._params.get('spiral_angle_step_deg', _SPIRAL_ANGLE_STEP_DEG)))
        )
        self._spiral_timeout = max(
            5.0, float(self._params.get('spiral_timeout', _SPIRAL_TIMEOUT))
        )
        self._spiral_wp_timeout = max(
            1.0, float(self._params.get('spiral_waypoint_timeout', _SPIRAL_WAYPOINT_TIMEOUT))
        )

        # ── 推进、滤波与扫视参数 ───────────────────────────────────────────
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
        self._yaw_scan_angle_deg = abs(
            float(self._params.get('yaw_scan_angle_deg', _YAW_SCAN_ANGLE_DEG))
        )
        self._yaw_scan_hold_s = max(
            0.2, float(self._params.get('yaw_scan_hold_s', _YAW_SCAN_HOLD_S))
        )
        self._yaw_scan_min_hits = max(
            1, int(self._params.get('yaw_scan_min_hits', _YAW_SCAN_MIN_HITS))
        )

        # ── 60 次 Yaw 对准与撞击参数 ───────────────────────────────────────
        self._align_pre_settle_s = max(
            0.0, float(self._params.get('align_pre_settle_s', _ALIGN_PRE_SETTLE_S))
        )
        self._align_observations = max(
            1, int(self._params.get('align_observations', _ALIGN_OBSERVATIONS))
        )
        self._align_min_observations = max(
            1,
            min(
                self._align_observations,
                int(self._params.get('align_min_observations', _ALIGN_MIN_OBSERVATIONS)),
            ),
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
        self._align_timeout = float(self._params.get('align_timeout', _ALIGN_TIMEOUT))
        self._bump_timeout = float(self._params.get('bump_timeout', _BUMP_TIMEOUT))
        self._retreat_timeout = float(self._params.get('retreat_timeout', _RETREAT_TIMEOUT))

        # ── 感知订阅 ───────────────────────────────────────────────────────
        self._lock = threading.Lock()
        self._front_detections: dict[str, tuple[float, DetectionArray]] = {}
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

        self._logger.info(
            f'FlareBumper created: color={self._flare_color} (class_id={self._flare_cid}), '
            f'preset=({self._target_x:.2f}, {self._target_y:.2f}), z={self._bump_depth:.2f}m, '
            f'align={self._align_observations}x{self._align_interval:.3f}s, '
            f'overshoot={self._bump_overshoot:.2f}m, retreat={self._retreat_dist:.2f}m'
        )

    def _det_cb(self, camera_name: str, msg: DetectionArray) -> None:
        has_flare = self._best_in_frame(msg) is not None
        with self._lock:
            self._front_detections[camera_name] = (self._clock(), msg)
            if camera_name in self._detect_windows:
                self._detect_windows[camera_name].append(1 if has_flare else 0)

    def _is_cancelled(self) -> bool:
        return bool(self._stopped or getattr(self._node, 'stopped', False))

    def _reset_filter(self) -> None:
        with self._lock:
            for win in self._detect_windows.values():
                win.clear()

    def _best_in_frame(self, msg: DetectionArray):
        best = None
        for det in msg.detections:
            if det.class_id != self._flare_cid:
                continue
            if det.confidence < self._min_confidence:
                continue
            if best is None or det.confidence > best.confidence:
                best = det
        return best

    def _is_flare_confirmed(self) -> bool:
        with self._lock:
            return any(
                sum(win) >= self._filter_min_hits
                for win in self._detect_windows.values()
            )

    def _any_flare_visible(self) -> bool:
        now = self._clock()
        with self._lock:
            entries = list(self._front_detections.values())
        for ts, msg in entries:
            if (now - ts) <= self._perception_max_age and self._best_in_frame(msg) is not None:
                return True
        return False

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

    def _is_valid_flare_3d(
        self, pos3d: tuple[float, float, float], cur_x: float, cur_y: float
    ) -> bool:
        dist_from_auv = math.hypot(pos3d[0] - cur_x, pos3d[1] - cur_y)
        if dist_from_auv < 0.25:
            return False
        rem_dist = math.hypot(self._target_x - cur_x, self._target_y - cur_y)
        if rem_dist > 4.0 and dist_from_auv < 1.5:
            return False
        offset_from_preset = math.hypot(
            pos3d[0] - self._target_x, pos3d[1] - self._target_y
        )
        return offset_from_preset <= self._max_flare_offset

    def _measure_flare_bearing_and_pos(
        self,
    ) -> tuple[float, tuple[float, float, float] | None] | None:
        now = self._clock()
        with self._lock:
            left_entry = self._front_detections.get('front_left')
            right_entry = self._front_detections.get('front_right')

        lmsg = left_entry[1] if (left_entry and now - left_entry[0] <= self._perception_max_age) else None
        rmsg = right_entry[1] if (right_entry and now - right_entry[0] <= self._perception_max_age) else None
        ld = self._best_in_frame(lmsg) if lmsg is not None else None
        rd = self._best_in_frame(rmsg) if rmsg is not None else None

        cur_x, cur_y, _, cur_yaw = self._current_pose_xyzyaw()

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
                    if self._is_valid_flare_3d(pos3d, cur_x, cur_y):
                        dx = pos3d[0] - cur_x
                        dy = pos3d[1] - cur_y
                        return _wrap_deg(math.degrees(math.atan2(dy, dx))), pos3d

        det = ld if (ld is not None and (rd is None or ld.confidence >= rd.confidence)) else rd
        if det is None:
            return None
        w = float(self._front_size[0])
        fx = w / (2.0 * math.tan(math.radians(self._front_hfov) / 2.0))
        delta_yaw = math.degrees(math.atan2(float(det.pixel_x) - w / 2.0, fx))
        return _wrap_deg(cur_yaw + delta_yaw), None

    def _set_depth(self, target_z: float) -> bool:
        cur_x, cur_y, _, cur_yaw = self._current_pose_xyzyaw()
        self._logger.info(f'FlareBumper[{self._flare_color}]: setting bump_depth -> z={target_z:.2f}m')
        ok, msg = self._node._send_action_goal(
            BasicMotion.Goal.SET,
            [cur_x, cur_y, target_z, cur_yaw],
            'z',
            timeout=self._depth_timeout,
        )
        if not ok:
            self._logger.error(f'FlareBumper[{self._flare_color}]: set depth failed: {msg}')
            return False
        self._node._cmd_z = target_z
        return True

    def _yaw_scan_for_flare(self, base_yaw: float, deadline: float) -> float | None:
        """原地左右转头扫视立标，找到时返回当前朝向角，否则恢复原航向返回 None。"""
        if not self._yaw_scan_enabled or self._yaw_scan_angle_deg < 1.0:
            return None
        set_ind = getattr(self._node, 'set_indicator', None)
        if callable(set_ind):
            set_ind('searching')
        cur_x, cur_y, _, _ = self._current_pose_xyzyaw()
        found_yaw = None
        for direction, side in ((-1, 'LEFT'), (1, 'RIGHT')):
            if self._is_cancelled() or self._clock() >= deadline:
                break
            scan_yaw = _wrap_deg(base_yaw + direction * self._yaw_scan_angle_deg)
            self._logger.info(
                f'FlareBumper[{self._flare_color}]: yaw scan {side} -> {scan_yaw:.1f}°'
            )
            ok, _ = self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [cur_x, cur_y, self._bump_depth, scan_yaw],
                'rz',
                timeout=min(self._yaw_turn_timeout, max(2.0, deadline - self._clock())),
                quiet=True,
            )
            if not ok:
                continue
            self._node._cmd_yaw = scan_yaw
            hits = 0
            hold_until = min(deadline, self._clock() + self._yaw_scan_hold_s)
            while self._clock() < hold_until and not self._is_cancelled():
                if self._any_flare_visible():
                    hits += 1
                    if hits >= self._yaw_scan_min_hits:
                        found_yaw = scan_yaw
                        self._logger.info(
                            f'FlareBumper[{self._flare_color}]: yaw scan spotted flare on {side}!'
                        )
                        break
                self._sleep(min(0.05, max(0.01, hold_until - self._clock())))
            if found_yaw is not None:
                break
        if found_yaw is None and not self._is_cancelled():
            self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [cur_x, cur_y, self._bump_depth, base_yaw],
                'rz',
                timeout=min(self._yaw_turn_timeout, 10.0),
                quiet=True,
            )
            self._node._cmd_yaw = base_yaw
        return found_yaw

    def _align_yaw_to_flare(
        self, fixed_x: float, fixed_y: float, fixed_z: float
    ) -> tuple[bool, float, tuple[float, float] | None]:
        """停稳后执行 60×0.05s 非阻塞 Yaw 对准立标并采集中位数双目测距。"""
        deadline = self._clock() + self._align_timeout
        obs_count = 0
        filtered_yaw = None
        missing_since = None
        tri_xs: list[float] = []
        tri_ys: list[float] = []

        self._logger.info(
            f'FlareBumper[{self._flare_color}]: entering yaw alignment '
            f'(pre_settle={self._align_pre_settle_s:.2f}s, '
            f'observations={self._align_observations}, interval={self._align_interval:.3f}s)'
        )

        if self._align_pre_settle_s > 0.0:
            self._node._send_action_goal(
                BasicMotion.Goal.STAY, [0.0, 0.0, 0.0, 0.0], '', timeout=3.0, quiet=True
            )
            settle_end = self._clock() + self._align_pre_settle_s
            while self._clock() < settle_end and not self._is_cancelled():
                self._sleep(min(0.05, max(0.01, settle_end - self._clock())))
            if self._is_cancelled():
                return False, self._node._cmd_yaw, None
            fixed_x, fixed_y, _, _ = self._current_pose_xyzyaw()

        while obs_count < self._align_observations:
            tick = self._clock()
            if self._is_cancelled():
                return False, self._node._cmd_yaw, None
            if tick >= deadline:
                self._logger.warn(
                    f'FlareBumper[{self._flare_color}]: align timeout '
                    f'({obs_count}/{self._align_observations})'
                )
                break

            meas = self._measure_flare_bearing_and_pos()
            if meas is None:
                if missing_since is None:
                    missing_since = tick
                elif (tick - missing_since) >= self._align_max_missing_s:
                    if obs_count >= self._align_min_observations and filtered_yaw is not None:
                        self._logger.warn(
                            f'FlareBumper[{self._flare_color}]: flare lost after '
                            f'{obs_count}/{self._align_observations} converged obs -> proceeding'
                        )
                        break
                    self._logger.warn(
                        f'FlareBumper[{self._flare_color}]: flare lost for '
                        f'{tick - missing_since:.2f}s (obs={obs_count}/{self._align_observations})'
                    )
                    return False, self._node._cmd_yaw, None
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
                    self._sleep(self._align_interval)
                    continue
                self._logger.error(f'FlareBumper[{self._flare_color}]: align wset failed: {msg}')
                return False, self._node._cmd_yaw, None

            self._node._cmd_yaw = filtered_yaw
            obs_count += 1
            if obs_count == 1 or obs_count % 15 == 0 or obs_count == self._align_observations:
                self._logger.info(
                    f'FlareBumper[{self._flare_color}]: align obs {obs_count}/{self._align_observations} '
                    f'raw_yaw={raw_yaw:.1f}° -> wset yaw={filtered_yaw:.1f}° (stereo_pts={len(tri_xs)})'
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

    def execute(self) -> bool:
        """执行完整单色立标撞击流程。"""
        set_ind = getattr(self._node, 'set_indicator', None)
        if callable(set_ind):
            set_ind('transit')

        # 1. 先调至安全巡航深度 transit_depth（默认 1.15m，安全越过蓝/红桶顶 1.69m，防止刮挂桶沿）
        cur_x, cur_y, _, cur_yaw = self._current_pose_xyzyaw()
        dist_start = math.hypot(self._target_x - cur_x, self._target_y - cur_y)
        cruise_z = self._transit_depth if dist_start > self._align_trigger_dist else self._bump_depth
        if not self._set_depth(cruise_z):
            return False

        # 2. 原地转向朝向预设立标坐标
        cur_x, cur_y, _, cur_yaw = self._current_pose_xyzyaw()
        dx0 = self._target_x - cur_x
        dy0 = self._target_y - cur_y
        dist0 = math.hypot(dx0, dy0)
        if dist0 > self._arrive_tol:
            heading = _wrap_deg(math.degrees(math.atan2(dy0, dx0)))
            self._logger.info(
                f'FlareBumper[{self._flare_color}]: turning toward preset '
                f'({self._target_x:.2f}, {self._target_y:.2f}) dist={dist0:.2f}m yaw={heading:.1f}°'
            )
            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [cur_x, cur_y, cruise_z, heading],
                'rz',
                timeout=self._yaw_turn_timeout,
            )
            if not ok:
                self._logger.error(f'FlareBumper[{self._flare_color}]: initial yaw turn failed: {msg}')
                return False
            self._node._cmd_yaw = heading
        else:
            heading = cur_yaw

        # 3. 多段连续接近 + 视觉搜索（必要时原地左右扫视兜底）
        self._reset_filter()
        deadline = self._clock() + self._approach_timeout
        spotted = False
        ever_spotted = False
        did_yaw_scan = False
        consecutive_set_failures = 0

        while self._clock() < deadline and not self._is_cancelled():
            tick = self._clock()
            cur_x, cur_y, _, _ = self._current_pose_xyzyaw()
            rem_x = self._target_x - cur_x
            rem_y = self._target_y - cur_y
            rem_dist = math.hypot(rem_x, rem_y)

            meas_now = self._measure_flare_bearing_and_pos()
            flare_dist = rem_dist
            if meas_now is not None and meas_now[1] is not None:
                flare_dist = math.hypot(meas_now[1][0] - cur_x, meas_now[1][1] - cur_y)

            if self._is_flare_confirmed():
                if not ever_spotted:
                    ever_spotted = True
                    ind_det = getattr(self._node, 'indicate_detect', None)
                    if callable(ind_det):
                        ind_det()
                    self._logger.info(
                        f'FlareBumper[{self._flare_color}]: flare spotted at '
                        f'({cur_x:.2f}, {cur_y:.2f}), est_dist={flare_dist:.2f}m '
                        f'(trigger={self._align_trigger_dist:.2f}m)'
                    )
                if (
                    flare_dist <= self._align_trigger_dist
                    and rem_dist <= self._align_trigger_dist + 2.0
                ):
                    spotted = True
                    break
                if meas_now is not None:
                    delta = _angle_diff_deg(meas_now[0], heading)
                    delta = max(-self._max_yaw_step_deg, min(self._max_yaw_step_deg, delta))
                    heading = _wrap_deg(heading + self._cruise_yaw_ema * delta)

            # 逼近至 scan_trigger_dist 仍未看到 -> 原地左右扫视一次
            if not ever_spotted and not did_yaw_scan and rem_dist <= self._scan_trigger_dist:
                did_yaw_scan = True
                scan_res = self._yaw_scan_for_flare(heading, deadline)
                if scan_res is not None:
                    heading = scan_res
                    spotted = True
                    break
                if callable(set_ind):
                    set_ind('transit')

            if rem_dist <= self._arrive_tol:
                break

            step = max(0.15, min(rem_dist, self._advance_step))
            if ever_spotted and meas_now is not None:
                rad = math.radians(heading)
                tx = cur_x + step * math.cos(rad)
                ty = cur_y + step * math.sin(rad)
            else:
                tx = cur_x + (rem_x / rem_dist) * step
                ty = cur_y + (rem_y / rem_dist) * step

            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [tx, ty, cruise_z, heading],
                'xyrz',
                timeout=2.0,
                quiet=True,
                update_only=True,
            )
            if not ok:
                consecutive_set_failures += 1
                if 'waiting for valid odom' in str(msg).lower() and consecutive_set_failures <= 5:
                    self._sleep(self._step_period)
                    continue
                self._logger.error(f'FlareBumper[{self._flare_color}]: approach SET failed: {msg}')
                return False
            consecutive_set_failures = 0
            self._node._cmd_x, self._node._cmd_y, self._node._cmd_yaw = tx, ty, heading

            elapsed = self._clock() - tick
            if elapsed < self._step_period:
                self._sleep(self._step_period - elapsed)

        if self._is_cancelled():
            return False

        # 3.5 近距进入撞标区后下潜至撞标深度 bump_depth (1.45m)
        if abs(cruise_z - self._bump_depth) > 0.03:
            if not self._set_depth(self._bump_depth):
                return False

        # 4. 60×0.05s 精密 Yaw 对准与双目测距
        aligned_yaw = heading
        est_xy = None
        if spotted:
            if callable(set_ind):
                set_ind('aligning')
            cur_x, cur_y, _, _ = self._current_pose_xyzyaw()
            aligned_ok, aligned_yaw, est_xy = self._align_yaw_to_flare(
                cur_x, cur_y, self._bump_depth
            )
            if not aligned_ok:
                self._logger.warn(
                    f'FlareBumper[{self._flare_color}]: align incomplete, '
                    f'falling back to heading={heading:.1f}°'
                )
                aligned_yaw = heading
                est_xy = None

        # 5. 计算撞击终点并执行带接触检测的直行实撞（兼容刚性静态杆与水池柔性浮标）
        if callable(set_ind):
            set_ind('working')
        cur_x, cur_y, _, _ = self._current_pose_xyzyaw()
        if est_xy is not None:
            flare_xy = est_xy
            raw_dist = math.hypot(est_xy[0] - cur_x, est_xy[1] - cur_y)
        else:
            flare_xy = (self._target_x, self._target_y)
            raw_dist = math.hypot(self._target_x - cur_x, self._target_y - cur_y)
        bump_dist = min(self._max_bump_dist, max(0.3, raw_dist + self._bump_overshoot))
        rad = math.radians(aligned_yaw)
        bump_goal_x = cur_x + bump_dist * math.cos(rad)
        bump_goal_y = cur_y + bump_dist * math.sin(rad)

        self._logger.info(
            f'FlareBumper[{self._flare_color}]: bumping flare -> ({bump_goal_x:.2f}, {bump_goal_y:.2f}) '
            f'dist={bump_dist:.2f}m (raw={raw_dist:.2f}m + overshoot={self._bump_overshoot:.2f}m) '
            f'at z={self._bump_depth:.2f}m yaw={aligned_yaw:.1f}°'
        )
        bump_deadline = self._clock() + self._bump_timeout
        stall_anchor = None
        stall_since = None
        bumped_ok = False
        contact_confirmed = False
        while self._clock() < bump_deadline and not self._is_cancelled():
            tick = self._clock()
            cx, cy, _, _ = self._current_pose_xyzyaw()
            rem_goal = math.hypot(bump_goal_x - cx, bump_goal_y - cy)
            dist_flare = math.hypot(flare_xy[0] - cx, flare_xy[1] - cy)

            if rem_goal <= self._arrive_tol:
                bumped_ok = True
                self._logger.info(
                    f'FlareBumper[{self._flare_color}]: passed through flare target '
                    f'(dist_flare={dist_flare:.2f}m)'
                )
                break

            # 物理撞击停滞检测：贴近立标后若船体被刚性杆顶住不动，即确认实撞成功
            if dist_flare <= self._contact_detect_dist:
                if stall_anchor is None or math.hypot(cx - stall_anchor[0], cy - stall_anchor[1]) >= self._contact_stall_move:
                    stall_anchor = (cx, cy)
                    stall_since = tick
                elif (tick - stall_since) >= self._contact_stall_s:
                    bumped_ok = True
                    contact_confirmed = True
                    self._logger.info(
                        f'FlareBumper[{self._flare_color}]: physical contact confirmed! '
                        f'(dist_flare={dist_flare:.2f}m, stalled {tick - stall_since:.2f}s)'
                    )
                    break

            step = max(0.20, min(rem_goal, self._advance_step))
            tx = cx + step * math.cos(rad)
            ty = cy + step * math.sin(rad)
            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [tx, ty, self._bump_depth, aligned_yaw],
                'xyrz',
                timeout=2.0,
                quiet=True,
                update_only=True,
            )
            if ok:
                self._node._cmd_x, self._node._cmd_y, self._node._cmd_yaw = tx, ty, aligned_yaw
            elif 'waiting for valid odom' not in str(msg).lower():
                self._logger.error(f'FlareBumper[{self._flare_color}]: bump SET failed: {msg}')
                return False

            elapsed = self._clock() - tick
            if elapsed < self._step_period:
                self._sleep(self._step_period - elapsed)

        if self._is_cancelled():
            return False
        if not bumped_ok:
            self._logger.warn(f'FlareBumper[{self._flare_color}]: bump phase timed out')

        # 5.5 兜底：若直线撞击未确认物理接触（滑偏或浑水盲撞），绕目标点做渐扩螺旋画圈扫撞
        spiral_used = False
        if not contact_confirmed and self._spiral_enabled and not self._is_cancelled():
            spiral_used = True
            if self._spiral_sweep_bump(flare_xy[0], flare_xy[1], self._bump_depth):
                bumped_ok = True
                contact_confirmed = True

        # 6. 撞完安全脱离：螺旋触碰时沿径向外退并抬升越过杆顶，避免挂死在刚性杆上
        if self._retreat_dist > 0.0 and not self._is_cancelled():
            if spiral_used:
                cx, cy, _, cur_yaw = self._current_pose_xyzyaw()
                ox = cx - flare_xy[0]
                oy = cy - flare_xy[1]
                onorm = math.hypot(ox, oy)
                if onorm > 1e-3:
                    ux, uy = ox / onorm, oy / onorm
                else:
                    ux, uy = -math.cos(rad), -math.sin(rad)
                rx = cx + ux * self._retreat_dist
                ry = cy + uy * self._retreat_dist
                safe_z = min(self._bump_depth, self._transit_depth)
                self._logger.info(
                    f'FlareBumper[{self._flare_color}]: spiral radial retreat -> '
                    f'({rx:.2f}, {ry:.2f}, z={safe_z:.2f}m)'
                )
                ok, msg = self._node._send_action_goal(
                    BasicMotion.Goal.WMOVE,
                    [rx, ry, safe_z, cur_yaw],
                    'xyz',
                    timeout=self._retreat_timeout,
                )
                if ok:
                    self._node._cmd_x, self._node._cmd_y, self._node._cmd_z = rx, ry, safe_z
                else:
                    self._logger.warn(f'FlareBumper[{self._flare_color}]: spiral retreat failed: {msg}')
            else:
                self._logger.info(
                    f'FlareBumper[{self._flare_color}]: retreating bmovex dx={-self._retreat_dist:.2f}m'
                )
                ok, msg = self._node._send_action_goal(
                    BasicMotion.Goal.BMOVE,
                    [-self._retreat_dist, 0.0, 0.0, 0.0],
                    'x',
                    timeout=self._retreat_timeout,
                )
                if ok:
                    self._node._cmd_x -= self._retreat_dist * math.cos(rad)
                    self._node._cmd_y -= self._retreat_dist * math.sin(rad)
                else:
                    self._logger.warn(f'FlareBumper[{self._flare_color}]: retreat failed: {msg}')

        self._logger.info(f'FlareBumper[{self._flare_color}]: bump complete!')
        return bumped_ok

    def _spiral_sweep_bump(self, center_x: float, center_y: float, depth: float) -> bool:
        """未确认物理接触时的渐扩螺旋扫撞兜底，沿切线朝向推进，停滞即判实撞成功。"""
        self._logger.warn(
            f'FlareBumper[{self._flare_color}]: no physical contact confirmed -> '
            f'starting spiral sweep around ({center_x:.2f}, {center_y:.2f}) '
            f'r={self._spiral_start_radius:.2f}..{self._spiral_max_radius:.2f}m'
        )
        deadline = self._clock() + self._spiral_timeout
        angle_deg = 0.0
        radius = self._spiral_start_radius
        max_steps = int(
            ((self._spiral_max_radius - self._spiral_start_radius) / self._spiral_radius_step + 1.0)
            * (360.0 / self._spiral_angle_step_deg)
        )
        stall_anchor = None
        stall_since = None

        for _ in range(max(1, max_steps)):
            if self._is_cancelled() or self._clock() >= deadline:
                break
            rad = math.radians(angle_deg)
            wx = center_x + radius * math.cos(rad)
            wy = center_y + radius * math.sin(rad)
            # 朝向切线方向推进（船头向前，既提高撞击截面积也保持前视相机视野）
            tangent_yaw = _wrap_deg(angle_deg + 90.0)
            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.WMOVE,
                [wx, wy, depth, tangent_yaw],
                'xyrz',
                timeout=min(self._spiral_wp_timeout, max(1.0, deadline - self._clock())),
                quiet=True,
            )
            now = self._clock()
            cx, cy, _, _ = self._current_pose_xyzyaw()
            if not ok and 'waiting for valid odom' not in str(msg).lower():
                self._logger.info(
                    f'FlareBumper[{self._flare_color}]: spiral contact/blocked at '
                    f'({cx:.2f}, {cy:.2f}) r={radius:.2f}m ({msg})'
                )
                self._node._cmd_x, self._node._cmd_y, self._node._cmd_yaw = cx, cy, tangent_yaw
                return True

            self._node._cmd_x, self._node._cmd_y, self._node._cmd_yaw = wx, wy, tangent_yaw
            if stall_anchor is None or math.hypot(cx - stall_anchor[0], cy - stall_anchor[1]) >= self._contact_stall_move:
                stall_anchor = (cx, cy)
                stall_since = now
            elif (now - stall_since) >= self._contact_stall_s:
                self._logger.info(
                    f'FlareBumper[{self._flare_color}]: spiral physical contact confirmed! '
                    f'({cx:.2f}, {cy:.2f}) r={radius:.2f}m'
                )
                return True

            angle_deg += self._spiral_angle_step_deg
            radius += self._spiral_radius_step * (self._spiral_angle_step_deg / 360.0)
            if radius > self._spiral_max_radius:
                break

        self._logger.warn(f'FlareBumper[{self._flare_color}]: spiral sweep finished without stall')
        return False

    def stop(self) -> None:
        self._stopped = True

    def destroy(self) -> None:
        for sub in self._subs:
            try:
                self._node.destroy_subscription(sub)
            except Exception:
                pass
        self._subs.clear()
        self._logger.info(f'FlareBumper[{self._flare_color}] destroyed')
