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

from .field_navigator import ObstacleFieldTracker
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
_MIN_CONFIDENCE = 0.28          # 目标立标最低置信度（配合先验圆锥+3D围栏，容忍弱/零样本权重）
_FALLBACK_STICK_CIDS = (1, 5, 7, 2, 3, 6)  # 近距兜底接受的竖直立标类别（优先三杆，再门柱/旗）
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
_TRANSIT_DEPTH = 0.85           # 远距巡航深度 (odom m)：map z≈1.14m, DVL alt≈0.72m (>0.4m安全区且高于桶顶)
_BUMP_DEPTH = 1.15              # 撞标工作深度 (odom m)：map z≈1.44m, DVL alt≈0.42m (避开0.11m盲区且稳撞1.20~2.00m标杆上部)
_ALIGN_TRIGGER_DIST = 3.0       # 距目标立标多近时停船下潜，依次看向先验/预测坐标再搜索对准 (m)
_SCAN_TRIGGER_DIST = 3.0        # 与 align_trigger_dist 对齐的搜索触发距离 (m)
_LOOK_HOLD_S = 1.2              # 3m 停船后看向先验/预测坐标时的停留观察时长 (s)
_LOOK_MIN_HITS = 2              # 看向某方向时确认看到目标立标的最少命中帧数
_TRACKED_MIN_QUALITY = 0.15     # 从 /perception/objects 读取预测坐标时的最小定位质量
_TRACKED_MAX_AGE_S = 120.0      # /perception/objects 预测坐标最大有效时长 (s)
_TRACKED_YAW_MIN_DIFF_DEG = 8.0 # 预测坐标与当前/先验朝向夹角小于此值时跳过重复转向 (deg)
_MAX_FLARE_OFFSET_FROM_PRESET = 4.5  # 双目 3D 估计相对预设坐标的最大允许偏差 (m)
_CRUISE_YAW_EMA = 0.20          # 远距接近阶段边走边对准的 Yaw EMA 系数
_MAX_YAW_STEP_DEG = 8.0         # 单次观测允许的最大航向跳变角 (deg)
_BUMP_OVERSHOOT = 0.45          # 撞击穿透余量 (m)：在测距距离上多前冲该距离确保实撞
_UNSEEN_CONFIRM_ENABLED = True  # 实机撞杆判据：一直前进直至前视连续 unseen_confirm_dist_m 看不到该标杆
_UNSEEN_CONFIRM_DIST_M = 1.0    # 前视连续丢失标杆的前进确认距离 (m，实机杆会被撞倒)
_UNSEEN_CENTER_NORM_X = 0.35    # 消失时 |px-cx|/(w/2) <= 此值视为从正中消失（撞倒/正撞），否则疑似侧偏漏撞
_BUMP_SERVO_ENABLED = True      # 撞击途中保留弱闭环视觉锁中，减少侧偏擦过
_BUMP_SERVO_GAIN = 0.20         # 撞击途中微调 yaw 的 EMA 系数
_STALL_CONFIRM_ENABLED = True   # 仿真刚性杆兜底判据：贴近后受阻停滞即判定实撞成功
_STALL_MIN_ADVANCE_M = 0.40     # 起冲后至少推进该距离才允许判定物理停滞，避免起步惯性误触发
_JERK_CONFIRM_ENABLED = True    # 动力学撞击判据：前向速度导数 |dv/dt| 超过过去 1s 平均值 jerk_ratio_thresh 倍且速度骤降达标即判撞上
_JERK_RATIO_THRESH = 5.0        # |dv/dt| / mean_1s(|dv/dt|) 触发阈值
_JERK_WINDOW_S = 1.0            # 过去基线平均窗口时长 (s)
_JERK_MIN_DECEL = 0.18          # 最小负向减速度下限 (m/s^2)，过滤悬停/噪声抖动
_JERK_MIN_PREV_SPEED = 0.08     # 触发前须处于前进运动状态 (m/s)，避免原地转向误报
_JERK_MIN_SPEED_DROP = 0.09     # 最小真实速度骤降下限 (prev_vf - vf, m/s)，过滤开阔水域波动（Seed 11 0.13->0.07 误报）
_JERK_MIN_BASELINE = 0.02       # 基线平均值下限 (m/s^2)，防止除零
_JERK_CONFIRM_HOLD_S = 0.65     # 动力学撞击持续确认时长 (s)：大于 DVL 0.25~0.45s false-lock 尖峰，避免单帧误报
_JERK_MAX_REVERSE_MPS = 0.25    # 单帧原始速度反向跳变物理上限 (m/s)：过滤 0.14->-0.62m/s 类 DVL 伪锁定尖峰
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
_USE_FIELD_NAV = False          # 长距转场去撞标时是否启用调和势场(HPF)绕开中途障碍/其他立标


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
        self._allow_any_stick_fallback = bool(
            self._params.get('allow_any_stick_fallback', True)
        )
        raw_fb_cids = self._params.get('fallback_stick_class_ids', _FALLBACK_STICK_CIDS)
        self._fallback_stick_cids = tuple(
            int(c) for c in raw_fb_cids if int(c) != self._flare_cid
        )
        raw_min_x = self._params.get('min_flare_x', None)
        self._min_flare_x: float | None = float(raw_min_x) if raw_min_x is not None else None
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
        self._unseen_confirm_enabled = bool(
            self._params.get('unseen_confirm_enabled', _UNSEEN_CONFIRM_ENABLED)
        )
        self._unseen_confirm_dist_m = max(
            0.2, float(self._params.get('unseen_confirm_dist_m', _UNSEEN_CONFIRM_DIST_M))
        )
        self._unseen_center_norm_x = max(
            0.1, min(1.0, float(self._params.get('unseen_center_norm_x', _UNSEEN_CENTER_NORM_X)))
        )
        self._bump_servo_enabled = bool(
            self._params.get('bump_servo_enabled', _BUMP_SERVO_ENABLED)
        )
        self._bump_servo_gain = max(
            0.05, min(0.8, float(self._params.get('bump_servo_gain', _BUMP_SERVO_GAIN)))
        )
        self._align_while_moving = bool(self._params.get('align_while_moving', False))
        self._lift_clear_on_hit = bool(self._params.get('lift_clear_on_hit', False))
        self._stall_confirm_enabled = bool(
            self._params.get('stall_confirm_enabled', _STALL_CONFIRM_ENABLED)
        )
        self._stall_min_advance_m = max(
            0.1, float(self._params.get('stall_min_advance_m', _STALL_MIN_ADVANCE_M))
        )
        self._jerk_confirm_enabled = bool(
            self._params.get('jerk_confirm_enabled', _JERK_CONFIRM_ENABLED)
        )
        self._jerk_ratio_thresh = max(
            1.5, float(self._params.get('jerk_ratio_thresh', _JERK_RATIO_THRESH))
        )
        self._jerk_window_s = max(
            0.3, float(self._params.get('jerk_window_s', _JERK_WINDOW_S))
        )
        self._jerk_min_decel = max(
            0.05, float(self._params.get('jerk_min_decel', _JERK_MIN_DECEL))
        )
        self._jerk_min_prev_speed = max(
            0.0, float(self._params.get('jerk_min_prev_speed', _JERK_MIN_PREV_SPEED))
        )
        self._jerk_min_speed_drop = max(
            0.0, float(self._params.get('jerk_min_speed_drop', _JERK_MIN_SPEED_DROP))
        )
        self._jerk_confirm_hold_s = max(
            0.0, float(self._params.get('jerk_confirm_hold_s', _JERK_CONFIRM_HOLD_S))
        )
        self._jerk_max_reverse_mps = max(
            0.05, float(self._params.get('jerk_max_reverse_mps', _JERK_MAX_REVERSE_MPS))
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
        self._look_hold_s = max(0.2, float(self._params.get('look_hold_s', _LOOK_HOLD_S)))
        self._look_min_hits = max(1, int(self._params.get('look_min_hits', _LOOK_MIN_HITS)))
        self._tracked_min_quality = float(
            self._params.get('tracked_min_quality', _TRACKED_MIN_QUALITY)
        )
        self._tracked_max_age_s = max(
            0.0, float(self._params.get('tracked_max_age_s', _TRACKED_MAX_AGE_S))
        )
        self._tracked_yaw_min_diff_deg = max(
            1.0, float(self._params.get('tracked_yaw_min_diff_deg', _TRACKED_YAW_MIN_DIFF_DEG))
        )
        self._use_field_nav = bool(self._params.get('use_field_nav', _USE_FIELD_NAV))
        # Ignore target flare + floor drums (transit_depth=1.15m clears drum tops at 1.69m);
        # avoid all other flares, gate posts, and the orange obstacle flare!
        self._field_tracker = (
            ObstacleFieldTracker(
                node,
                self._params,
                default_ignore_class_ids=(self._flare_cid, 0, 4),
                clock=clock,
            )
            if self._use_field_nav
            else None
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

    def _best_in_frame(self, msg: DetectionArray, class_ids: tuple[int, ...] | None = None):
        allowed = (self._flare_cid,) if class_ids is None else class_ids
        best = None
        for det in msg.detections:
            if det.class_id not in allowed:
                continue
            if det.confidence < self._min_confidence:
                continue
            if best is None or det.confidence > best.confidence:
                best = det
        return best

    def _candidates_in_frame(
        self,
        msg: DetectionArray,
        class_ids: tuple[int, ...],
    ) -> list:
        """返回指定类别中置信度达标的检测框，按优先序+置信度降序排列。"""
        rank = {cid: idx for idx, cid in enumerate(class_ids)}
        cands = [
            det for det in msg.detections
            if det.class_id in rank and det.confidence >= self._min_confidence
        ]
        cands.sort(key=lambda d: (rank[d.class_id], -float(d.confidence)))
        return cands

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

    def _best_visible_norm_x(self) -> float | None:
        """Return normalized horizontal offset in [0, 1]; averages left/right when both see the flare to cancel stereo parallax."""
        now = self._clock()
        w = max(1.0, float(self._front_size[0]))
        cx = w / 2.0
        cur_x, cur_y, _, cur_yaw = self._current_pose_xyzyaw()
        rem_dist = math.hypot(self._target_x - cur_x, self._target_y - cur_y)
        fx = w / (2.0 * math.tan(math.radians(self._front_hfov) / 2.0))
        cam_dets = {}
        with self._lock:
            items = list(self._front_detections.items())
        for cam_name, (ts, msg) in items:
            if (now - ts) > self._perception_max_age:
                continue
            det = self._best_in_frame(msg)
            if det is None and self._allow_any_stick_fallback and rem_dist <= 4.5:
                cand = self._best_in_frame(msg, self._fallback_stick_cids)
                if cand is not None:
                    dyaw = math.degrees(math.atan2(float(cand.pixel_x) - cx, fx))
                    if self._is_valid_flare_bearing(_wrap_deg(cur_yaw + dyaw), cur_x, cur_y, tight=True):
                        det = cand
            if det is not None:
                cam_dets[cam_name] = det
        if not cam_dets:
            return None
        if 'front_left' in cam_dets and 'front_right' in cam_dets:
            snx_l = (float(cam_dets['front_left'].pixel_x) - cx) / cx
            snx_r = (float(cam_dets['front_right'].pixel_x) - cx) / cx
            return abs(0.5 * (snx_l + snx_r))
        best_det = max(cam_dets.values(), key=lambda d: float(d.confidence))
        return abs(float(best_det.pixel_x) - cx) / cx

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
        self,
        pos3d: tuple[float, float, float],
        cur_x: float,
        cur_y: float,
        *,
        max_offset: float | None = None,
    ) -> bool:
        if self._min_flare_x is not None and pos3d[0] < self._min_flare_x:
            return False
        dist_from_auv = math.hypot(pos3d[0] - cur_x, pos3d[1] - cur_y)
        if dist_from_auv < 0.25:
            return False
        rem_dist = math.hypot(self._target_x - cur_x, self._target_y - cur_y)
        if rem_dist > 4.0 and dist_from_auv < 1.5:
            return False
        offset_from_preset = math.hypot(
            pos3d[0] - self._target_x, pos3d[1] - self._target_y
        )
        limit = self._max_flare_offset if max_offset is None else float(max_offset)
        return offset_from_preset <= limit

    def _is_valid_flare_bearing(
        self,
        est_yaw: float,
        cur_x: float,
        cur_y: float,
        *,
        tight: bool = False,
    ) -> bool:
        """先验方位圆锥校验：防止弱模型在左/右扫视时误锁远处门柱或其它颜色立标。"""
        rem_dist = math.hypot(self._target_x - cur_x, self._target_y - cur_y)
        if rem_dist < 1.3:
            return True
        prior_yaw = _wrap_deg(math.degrees(math.atan2(self._target_y - cur_y, self._target_x - cur_x)))
        if tight:
            cone = min(35.0, max(18.0, math.degrees(math.atan2(1.4, max(0.5, rem_dist))) + 8.0))
        else:
            cone = min(55.0, max(24.0, math.degrees(math.atan2(1.9, max(0.5, rem_dist))) + 14.0))
        return abs(_angle_diff_deg(est_yaw, prior_yaw)) <= cone

    def _measure_for_classes(
        self,
        lmsg: DetectionArray | None,
        rmsg: DetectionArray | None,
        class_ids: tuple[int, ...],
        cur_x: float,
        cur_y: float,
        cur_yaw: float,
        *,
        strict_fallback: bool,
    ) -> tuple[float, tuple[float, float, float] | None] | None:
        lcands = self._candidates_in_frame(lmsg, class_ids) if lmsg is not None else []
        rcands = self._candidates_in_frame(rmsg, class_ids) if rmsg is not None else []
        if not lcands and not rcands:
            return None

        max_off = min(2.6, self._max_flare_offset) if strict_fallback else self._max_flare_offset
        lpose = self._lookup_pose(lmsg) if (lmsg is not None and lcands) else None
        rpose = self._lookup_pose(rmsg) if (rmsg is not None and rcands) else None

        stereo_rejected_any = False
        if lcands and rcands and lpose is not None and rpose is not None:
            for same_cls in (True, False):
                for ld in lcands:
                    for rd in rcands:
                        if same_cls and ld.class_id != rd.class_id:
                            continue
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
                        if tri is None:
                            continue
                        pos3d = (float(tri[0]), float(tri[1]), float(tri[2]))
                        if self._is_valid_flare_3d(pos3d, cur_x, cur_y, max_offset=max_off):
                            dx = pos3d[0] - cur_x
                            dy = pos3d[1] - cur_y
                            return _wrap_deg(math.degrees(math.atan2(dy, dx))), pos3d
                        # 双目已明确三角化出该目标落在合法区域外（如门柱），绝不可穿透到单目兜底！
                        stereo_rejected_any = True

        if stereo_rejected_any:
            return None

        # 单目方位兜底（受先验方位圆锥保护）
        w = float(self._front_size[0])
        fx = w / (2.0 * math.tan(math.radians(self._front_hfov) / 2.0))
        mono_pool = sorted(lcands + rcands, key=lambda d: -float(d.confidence))
        for det in mono_pool:
            delta_yaw = math.degrees(math.atan2(float(det.pixel_x) - w / 2.0, fx))
            est_yaw = _wrap_deg(cur_yaw + delta_yaw)
            if self._is_valid_flare_bearing(est_yaw, cur_x, cur_y, tight=strict_fallback):
                return est_yaw, None
        return None

    def _measure_flare_bearing_and_pos(
        self,
    ) -> tuple[float, tuple[float, float, float] | None] | None:
        now = self._clock()
        with self._lock:
            left_entry = self._front_detections.get('front_left')
            right_entry = self._front_detections.get('front_right')

        lmsg = left_entry[1] if (left_entry and now - left_entry[0] <= self._perception_max_age) else None
        rmsg = right_entry[1] if (right_entry and now - right_entry[0] <= self._perception_max_age) else None
        cur_x, cur_y, _, cur_yaw = self._current_pose_xyzyaw()

        # 1. 优先精确匹配目标颜色类别
        primary = self._measure_for_classes(
            lmsg, rmsg, (self._flare_cid,), cur_x, cur_y, cur_yaw, strict_fallback=False
        )
        if primary is not None:
            return primary

        # 2. 近距兜底（距目标先验 <= 4.5m，与其它两根杆间隔 > 8m）：
        #    若弱/零样本 YOLO 把眼前立标判错颜色，允许用先验圆锥+3D围栏锁定任意竖直立标框
        rem_dist = math.hypot(self._target_x - cur_x, self._target_y - cur_y)
        if self._allow_any_stick_fallback and self._fallback_stick_cids and rem_dist <= 4.5:
            return self._measure_for_classes(
                lmsg, rmsg, self._fallback_stick_cids, cur_x, cur_y, cur_yaw, strict_fallback=True
            )
        return None

    def _clamp_inside_pool(self, x: float, y: float, margin: float = 0.85) -> tuple[float, float]:
        bounds = (
            self._field_tracker._effective_bounds_xy()
            if self._field_tracker is not None
            else None
        )
        if bounds is not None:
            bxmin, bxmax, bymin, bymax = bounds
            if bxmin + margin < bxmax - margin and bymin + margin < bymax - margin:
                return (
                    max(bxmin + margin, min(bxmax - margin, x)),
                    max(bymin + margin, min(bymax - margin, y)),
                )
        return x, y

    def _set_depth(self, target_z: float) -> bool:
        cur_x, cur_y, _, cur_yaw = self._current_pose_xyzyaw()
        hold_x, hold_y = self._clamp_inside_pool(cur_x, cur_y, margin=0.95)
        axes = 'xyz' if (hold_x != cur_x or hold_y != cur_y) else 'z'
        if axes == 'xyz':
            self._logger.warn(
                f'FlareBumper[{self._flare_color}]: pulling off pool wall ({cur_x:.2f},{cur_y:.2f}) -> '
                f'({hold_x:.2f},{hold_y:.2f}) while setting depth z={target_z:.2f}m'
            )
        self._logger.info(f'FlareBumper[{self._flare_color}]: setting bump_depth -> z={target_z:.2f}m')
        eff_timeout = min(float(self._depth_timeout), 25.0)
        try:
            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [hold_x, hold_y, target_z, cur_yaw],
                axes,
                timeout=eff_timeout,
                tolerance=(0.45, 0.45, 0.12, 15.0),
            )
        except TypeError:
            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [hold_x, hold_y, target_z, cur_yaw],
                axes,
                timeout=eff_timeout,
            )
        if not ok:
            self._logger.error(f'FlareBumper[{self._flare_color}]: set depth failed: {msg}')
            return False
        self._node._cmd_z = target_z
        return True

    def _best_tracked_flare_odom(self) -> tuple[float, float] | None:
        """从 /perception/objects 获取当前目标颜色立标在 odom 系的预测坐标（受先验偏差门限保护）。"""
        getter = getattr(self._node, '_best_tracked_object_odom', None)
        if not callable(getter):
            return None
        res = getter(
            self._flare_cid,
            min_quality=self._tracked_min_quality,
            max_age_s=self._tracked_max_age_s,
        )
        if res is None:
            return None
        px, py = float(res[0]), float(res[1])
        if not (math.isfinite(px) and math.isfinite(py)):
            return None
        if math.hypot(px - self._target_x, py - self._target_y) > self._max_flare_offset:
            return None
        return (px, py)

    def _turn_and_observe(
        self,
        target_yaw: float,
        label: str,
        hold_s: float,
        min_hits: int,
        deadline: float,
    ) -> float | None:
        """原地锁定 (x, y, bump_depth) 转向 target_yaw，边转边检测目标立标，看到即停。"""
        cur_x, cur_y, _, cur_yaw = self._current_pose_xyzyaw()
        self._logger.info(
            f'FlareBumper[{self._flare_color}]: looking at {label} '
            f'yaw {cur_yaw:.1f}° -> {target_yaw:.1f}° (hold={hold_s:.1f}s)'
        )
        turn_deadline = min(deadline, self._clock() + self._yaw_turn_timeout)
        hits = 0
        arrived_t: float | None = None
        while self._clock() < turn_deadline and not self._is_cancelled():
            tick = self._clock()
            self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [cur_x, cur_y, self._bump_depth, target_yaw],
                'xyzrz',
                timeout=2.0,
                quiet=True,
                update_only=True,
            )
            self._node._cmd_x, self._node._cmd_y, self._node._cmd_yaw = (
                cur_x, cur_y, target_yaw
            )

            if self._measure_flare_bearing_and_pos() is not None:
                hits += 1
                if hits >= min_hits:
                    _, _, _, hit_yaw = self._current_pose_xyzyaw()
                    self._node._send_action_goal(
                        BasicMotion.Goal.SET,
                        [cur_x, cur_y, self._bump_depth, hit_yaw],
                        'xyzrz',
                        timeout=2.0,
                        quiet=True,
                        update_only=True,
                    )
                    self._node._cmd_yaw = hit_yaw
                    self._logger.info(
                        f'FlareBumper[{self._flare_color}]: spotted flare while looking at '
                        f'{label} (yaw={hit_yaw:.1f}°, hits={hits})!'
                    )
                    return hit_yaw

            _, _, _, yaw_now = self._current_pose_xyzyaw()
            if abs(_angle_diff_deg(yaw_now, target_yaw)) <= 6.0:
                if arrived_t is None:
                    arrived_t = tick
                if (tick - arrived_t) >= hold_s:
                    break

            elapsed = self._clock() - tick
            if elapsed < 0.08:
                self._sleep(0.08 - elapsed)
        return None

    def _yaw_scan_for_flare(self, base_yaw: float, deadline: float) -> float | None:
        """原地锁定 (x, y) 左右转头边转边扫视立标，找到即停返回当前朝向角，否则恢复原航向返回 None。"""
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
            found_yaw = self._turn_and_observe(
                scan_yaw,
                f'yaw scan {side}',
                self._yaw_scan_hold_s,
                self._yaw_scan_min_hits,
                deadline,
            )
            if found_yaw is not None:
                break
        if found_yaw is None and not self._is_cancelled():
            self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [cur_x, cur_y, self._bump_depth, base_yaw],
                'xyzrz',
                timeout=min(self._yaw_turn_timeout, 10.0),
                quiet=True,
            )
            self._node._cmd_x, self._node._cmd_y, self._node._cmd_yaw = cur_x, cur_y, base_yaw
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

    def _retreat_with_impact_detect(
        self, dist_m: float, yaw_deg: float, depth_m: float, timeout_s: float
    ) -> tuple[bool, bool]:
        """倒退指定距离并同步启用动力学速度突变检测（防倒车时误撞/擦撞立标漏判）。

        Returns:
            (completed_retreat, impact_detected)
        """
        start_x, start_y, _, _ = self._current_pose_xyzyaw()
        rad = math.radians(yaw_deg)
        goal_x = start_x - dist_m * math.cos(rad)
        goal_y = start_y - dist_m * math.sin(rad)
        deadline = self._clock() + max(5.0, float(timeout_s))

        prev_sample: tuple[float, float, float] | None = None
        vel_hist: deque[tuple[float, float]] = deque(maxlen=40)
        dvdt_hist: deque[tuple[float, float]] = deque(maxlen=60)
        jerk_pending: dict | None = None

        while self._clock() < deadline and not self._is_cancelled():
            tick = self._clock()
            cx, cy, _, _ = self._current_pose_xyzyaw()
            rem = math.hypot(goal_x - cx, goal_y - cy)
            traveled = math.hypot(cx - start_x, cy - start_y)
            if traveled >= dist_m - 0.15 or rem <= 0.15:
                self._node._cmd_x, self._node._cmd_y = cx, cy
                return True, False

            if self._jerk_confirm_enabled:
                if prev_sample is None:
                    prev_sample = (tick, cx, cy)
                else:
                    dt_s = tick - prev_sample[0]
                    if dt_s >= 0.08:
                        # 后退方向的速度分量 vb > 0（沿 -heading 方向）
                        vb_raw = -(
                            ((cx - prev_sample[1]) / dt_s) * math.cos(rad)
                            + ((cy - prev_sample[2]) / dt_s) * math.sin(rad)
                        )
                        prev_sample = (tick, cx, cy)
                        vb = 0.5 * (vb_raw + vel_hist[-1][1]) if vel_hist else vb_raw
                        if jerk_pending is not None:
                            recover_thresh = jerk_pending['prev_vb'] - 0.5 * self._jerk_min_speed_drop
                            if vb_raw > recover_thresh:
                                self._logger.warn(
                                    f'FlareBumper[{self._flare_color}]: RETREAT DYN IMPACT candidate '
                                    f'cancelled (vb_raw={vb_raw:.2f}>{recover_thresh:.2f}m/s -> likely DVL spike)'
                                )
                                jerk_pending = None
                            elif (tick - jerk_pending['t0']) >= self._jerk_confirm_hold_s:
                                self._node._send_action_goal(
                                    BasicMotion.Goal.STAY,
                                    [0.0, 0.0, 0.0, 0.0],
                                    timeout=2.0,
                                    quiet=True,
                                )
                                self._node._cmd_x, self._node._cmd_y = cx, cy
                                self._logger.info(
                                    f'FlareBumper[{self._flare_color}]: DYN IMPACT detected during RETREAT! '
                                    f'(dv/dt={jerk_pending["dvdt"]:+.3f}, avg1s={jerk_pending["avg_base"]:.3f}, '
                                    f'ratio={jerk_pending["ratio"]:.1f}x >= {self._jerk_ratio_thresh:.1f}x, '
                                    f'vb={jerk_pending["prev_vb"]:.2f}->{vb:.2f}m/s, '
                                    f'drop={jerk_pending["speed_drop"]:.2f}m/s>={self._jerk_min_speed_drop:.2f}m/s, '
                                    f'hold={tick - jerk_pending["t0"]:.2f}s, traveled={traveled:.2f}m)'
                                )
                                return False, True
                        if vel_hist:
                            dt_v = tick - vel_hist[-1][0]
                            if dt_v >= 0.05:
                                prev_vb = vel_hist[-1][1]
                                dvdt = (vb - prev_vb) / dt_v
                                base_vals = [
                                    abs(a) for (ta, a) in dvdt_hist
                                    if (tick - self._jerk_window_s - 0.15) <= ta <= (tick - 0.15)
                                ]
                                dvdt_hist.append((tick, dvdt))
                                speed_drop = prev_vb - vb
                                phys_ok = vb_raw >= -max(self._jerk_max_reverse_mps, 1.5 * prev_vb)
                                if (
                                    jerk_pending is None
                                    and phys_ok
                                    and traveled >= min(self._stall_min_advance_m, 0.35)
                                    and prev_vb >= self._jerk_min_prev_speed
                                    and speed_drop >= self._jerk_min_speed_drop
                                    and dvdt <= -self._jerk_min_decel
                                    and len(base_vals) >= 3
                                ):
                                    avg_base = max(_JERK_MIN_BASELINE, sum(base_vals) / len(base_vals))
                                    ratio = abs(dvdt) / avg_base
                                    if ratio >= self._jerk_ratio_thresh:
                                        if self._jerk_confirm_hold_s <= 0.0:
                                            self._node._send_action_goal(
                                                BasicMotion.Goal.STAY,
                                                [0.0, 0.0, 0.0, 0.0],
                                                timeout=2.0,
                                                quiet=True,
                                            )
                                            self._node._cmd_x, self._node._cmd_y = cx, cy
                                            self._logger.info(
                                                f'FlareBumper[{self._flare_color}]: DYN IMPACT detected during RETREAT! '
                                                f'(dv/dt={dvdt:+.3f}, avg1s={avg_base:.3f}, ratio={ratio:.1f}x >= '
                                                f'{self._jerk_ratio_thresh:.1f}x, vb={prev_vb:.2f}->{vb:.2f}m/s, '
                                                f'drop={speed_drop:.2f}m/s>={self._jerk_min_speed_drop:.2f}m/s, '
                                                f'traveled={traveled:.2f}m)'
                                            )
                                            return False, True
                                        jerk_pending = {
                                            't0': tick,
                                            'prev_vb': prev_vb,
                                            'dvdt': dvdt,
                                            'avg_base': avg_base,
                                            'ratio': ratio,
                                            'speed_drop': speed_drop,
                                        }
                        vel_hist.append((tick, vb))

            step = max(0.20, min(rem, self._advance_step))
            tx = cx - step * math.cos(rad)
            ty = cy - step * math.sin(rad)
            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [tx, ty, depth_m, yaw_deg],
                'xyzrz',
                timeout=2.0,
                quiet=True,
                update_only=True,
            )
            if ok:
                self._node._cmd_x, self._node._cmd_y, self._node._cmd_yaw = tx, ty, yaw_deg
            elif 'waiting for valid odom' not in str(msg).lower():
                self._logger.warn(f'FlareBumper[{self._flare_color}]: retreat SET failed: {msg}')
                return False, False

            elapsed = self._clock() - tick
            if elapsed < self._step_period:
                self._sleep(self._step_period - elapsed)

        cx, cy, _, _ = self._current_pose_xyzyaw()
        self._node._cmd_x, self._node._cmd_y = cx, cy
        self._logger.warn(f'FlareBumper[{self._flare_color}]: retreat timed out at traveled={math.hypot(cx - start_x, cy - start_y):.2f}m')
        return False, False

    def _advance_and_turn_for_retry(
        self, flare_xy: tuple[float, float], yaw_deg: float, depth_m: float, standoff_m: float = 2.2
    ) -> float:
        """未确认实撞时不再倒车，而是继续向前越过杆子到安全距离后刹车掉头 ~180° 正向重撞。"""
        rad = math.radians(yaw_deg)
        cx, cy, _, _ = self._current_pose_xyzyaw()
        past_proj = (cx - flare_xy[0]) * math.cos(rad) + (cy - flare_xy[1]) * math.sin(rad)
        extra_fwd = max(0.0, min(2.5, standoff_m - past_proj))
        goal_x = cx + extra_fwd * math.cos(rad)
        goal_y = cy + extra_fwd * math.sin(rad)

        bounds = (
            self._field_tracker._effective_bounds_xy()
            if self._field_tracker is not None
            else None
        )
        if bounds is not None:
            bxmin, bxmax, bymin, bymax = bounds
            margin = 0.85
            if bxmin + margin < bxmax - margin and bymin + margin < bymax - margin:
                goal_x = max(bxmin + margin, min(bxmax - margin, goal_x))
                goal_y = max(bymin + margin, min(bymax - margin, goal_y))

        if math.hypot(goal_x - cx, goal_y - cy) > 0.30:
            self._logger.info(
                f'FlareBumper[{self._flare_color}]: retry repositioning forward -> '
                f'({goal_x:.2f}, {goal_y:.2f}) past flare before 180° turn'
            )
            deadline = self._clock() + 18.0
            while self._clock() < deadline and not self._is_cancelled():
                tick = self._clock()
                cx, cy, _, _ = self._current_pose_xyzyaw()
                rem = math.hypot(goal_x - cx, goal_y - cy)
                proj_now = (cx - flare_xy[0]) * math.cos(rad) + (cy - flare_xy[1]) * math.sin(rad)
                if rem <= 0.25 or proj_now >= standoff_m - 0.15:
                    break
                step = max(0.35, min(rem, self._advance_step))
                ux = (goal_x - cx) / max(rem, 1e-6)
                uy = (goal_y - cy) / max(rem, 1e-6)
                tx = cx + ux * step
                ty = cy + uy * step
                ok, _ = self._node._send_action_goal(
                    BasicMotion.Goal.SET,
                    [tx, ty, depth_m, yaw_deg],
                    'xyzrz',
                    timeout=2.0,
                    quiet=True,
                    update_only=True,
                )
                if ok:
                    self._node._cmd_x, self._node._cmd_y, self._node._cmd_yaw = tx, ty, yaw_deg
                elapsed = self._clock() - tick
                if elapsed < self._step_period:
                    self._sleep(self._step_period - elapsed)

        if self._is_cancelled():
            return yaw_deg

        # 先 STAY 刹住前向惯性，再原地掉头 ~180° 对回杆子方向
        self._node._send_action_goal(
            BasicMotion.Goal.STAY, [0.0, 0.0, 0.0, 0.0], '', timeout=2.0, quiet=True
        )
        cx, cy, _, _ = self._current_pose_xyzyaw()
        if math.hypot(flare_xy[0] - cx, flare_xy[1] - cy) > 0.25:
            turn_back_yaw = _wrap_deg(math.degrees(math.atan2(flare_xy[1] - cy, flare_xy[0] - cx)))
        else:
            turn_back_yaw = _wrap_deg(yaw_deg + 180.0)
        self._logger.info(
            f'FlareBumper[{self._flare_color}]: turning ~180° to face flare from opposite side '
            f'(yaw {yaw_deg:.1f}° -> {turn_back_yaw:.1f}°)'
        )
        try:
            self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [cx, cy, depth_m, turn_back_yaw],
                'xyzrz',
                timeout=18.0,
                tolerance=(0.45, 0.45, 0.15, 12.0),
            )
        except TypeError:
            self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [cx, cy, depth_m, turn_back_yaw],
                'xyzrz',
                timeout=18.0,
            )
        self._node._cmd_x, self._node._cmd_y, self._node._cmd_z, self._node._cmd_yaw = (
            cx, cy, depth_m, turn_back_yaw
        )
        return turn_back_yaw

    def execute(self) -> bool:
        """执行完整单色立标撞击流程。"""
        set_ind = getattr(self._node, 'set_indicator', None)
        if callable(set_ind):
            set_ind('transit')

        # 0. 将先验目标钳制到池壁安全内边界，防止大先验噪声直接将机器人顶向池壁
        clamped_tx, clamped_ty = self._clamp_inside_pool(
            self._target_x, self._target_y, margin=0.85
        )
        if clamped_tx != self._target_x or clamped_ty != self._target_y:
            self._logger.warn(
                f'FlareBumper[{self._flare_color}]: clamped preset target '
                f'({self._target_x:.2f},{self._target_y:.2f}) -> '
                f'({clamped_tx:.2f},{clamped_ty:.2f}) inside pool bounds'
            )
            self._target_x, self._target_y = clamped_tx, clamped_ty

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

        # 3. 导航接近至距杆子 align_trigger_dist (默认 3.0m) 停下
        self._reset_filter()
        deadline = self._clock() + self._approach_timeout
        spotted = False
        ever_spotted = False
        consecutive_set_failures = 0
        init_cx, init_cy, _, _ = self._current_pose_xyzyaw()
        snag_anchor = (init_cx, init_cy)
        snag_since = self._clock()
        snag_escapes = 0
        max_snag_escapes = 2

        while self._clock() < deadline and not self._is_cancelled():
            tick = self._clock()
            cur_x, cur_y, _, _ = self._current_pose_xyzyaw()
            rem_x = self._target_x - cur_x
            rem_y = self._target_y - cur_y
            rem_dist = math.hypot(rem_x, rem_y)

            # 物理卡杆/顶墙脱困检测：远离 standoff 却连续 >=10s 无净位移时，先回退+横移+小幅上浮脱钩
            if math.hypot(cur_x - snag_anchor[0], cur_y - snag_anchor[1]) >= 0.25:
                snag_anchor = (cur_x, cur_y)
                snag_since = tick
            elif (
                rem_dist > self._align_trigger_dist
                and (tick - snag_since) >= 10.0
                and snag_escapes < max_snag_escapes
            ):
                snag_escapes += 1
                self._logger.warn(
                    f'FlareBumper[{self._flare_color}]: transit physically stalled >=10s at '
                    f'({cur_x:.2f},{cur_y:.2f}) -> executing unhook back-off + sidestep '
                    f'({snag_escapes}/{max_snag_escapes})'
                )
                h_rad = math.radians(heading)
                side_sign = 1.0 if (snag_escapes % 2 == 1) else -1.0
                ex_raw = cur_x - 0.9 * math.cos(h_rad) - side_sign * 1.2 * math.sin(h_rad)
                ey_raw = cur_y - 0.9 * math.sin(h_rad) + side_sign * 1.2 * math.cos(h_rad)
                ex, ey = self._clamp_inside_pool(ex_raw, ey_raw, margin=0.85)
                esc_z = min(cruise_z, 0.65)
                try:
                    ok_esc, _ = self._node._send_action_goal(
                        BasicMotion.Goal.SET,
                        [ex, ey, esc_z, heading],
                        'xyz',
                        timeout=10.0,
                        tolerance=(0.40, 0.40, 0.18, 25.0),
                    )
                except TypeError:
                    ok_esc, _ = self._node._send_action_goal(
                        BasicMotion.Goal.SET,
                        [ex, ey, esc_z, heading],
                        'xyz',
                        timeout=10.0,
                    )
                if ok_esc:
                    self._node._cmd_x, self._node._cmd_y, self._node._cmd_z = ex, ey, esc_z
                nx, ny, _, _ = self._current_pose_xyzyaw()
                snag_anchor = (nx, ny)
                snag_since = self._clock()
                continue

            tracked_xy = self._best_tracked_flare_odom()
            tracked_dist = (
                math.hypot(tracked_xy[0] - cur_x, tracked_xy[1] - cur_y)
                if tracked_xy is not None
                else float('inf')
            )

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
                    and rem_dist <= self._align_trigger_dist + 2.5
                ):
                    spotted = True
                    self._logger.info(
                        f'FlareBumper[{self._flare_color}]: stopping at standoff '
                        f'flare_dist={flare_dist:.2f}m <= {self._align_trigger_dist:.2f}m'
                    )
                    break
                if meas_now is not None:
                    delta = _angle_diff_deg(meas_now[0], heading)
                    delta = max(-self._max_yaw_step_deg, min(self._max_yaw_step_deg, delta))
                    heading = _wrap_deg(heading + self._cruise_yaw_ema * delta)

            # 到达距先验坐标或预测坐标 3.0m 处即停船，避免继续推进滑过杆子
            if rem_dist <= self._align_trigger_dist or tracked_dist <= self._align_trigger_dist:
                self._logger.info(
                    f'FlareBumper[{self._flare_color}]: reached standoff '
                    f'(prior_dist={rem_dist:.2f}m, pred_dist={tracked_dist:.2f}m, '
                    f'trigger={self._align_trigger_dist:.2f}m) -> stopping'
                )
                break

            if rem_dist <= self._arrive_tol:
                break

            # 不允许单步前瞻越过 3.0m 停船线
            rem_to_standoff = max(0.15, rem_dist - self._align_trigger_dist)
            step = max(0.15, min(rem_to_standoff, self._advance_step))
            if self._field_tracker is not None and rem_dist > self._align_trigger_dist:
                field_step = min(
                    rem_to_standoff,
                    max(step, float(self._params.get('field_step_dist_m', 1.25))),
                )
                tx, ty, tangent_yaw, n_obs = self._field_tracker.plan_step(
                    (cur_x, cur_y), (self._target_x, self._target_y), max(0.15, field_step)
                )
                delta = _angle_diff_deg(tangent_yaw, heading)
                delta = max(-self._max_yaw_step_deg, min(self._max_yaw_step_deg, delta))
                heading = _wrap_deg(heading + (0.45 if n_obs > 0 else 0.25) * delta)
            elif ever_spotted and meas_now is not None:
                rad = math.radians(heading)
                tx = cur_x + step * math.cos(rad)
                ty = cur_y + step * math.sin(rad)
            else:
                tx = cur_x + (rem_x / rem_dist) * step
                ty = cur_y + (rem_y / rem_dist) * step

            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [tx, ty, cruise_z, heading],
                'xyzrz',
                timeout=2.0,
                quiet=True,
                update_only=True,
            )
            if not ok:
                consecutive_set_failures += 1
                msg_low = str(msg).lower()
                if ('waiting for valid odom' in msg_low or 'result timeout' in msg_low) and consecutive_set_failures <= 3:
                    self._logger.warn(
                        f'FlareBumper[{self._flare_color}]: transient approach SET failure '
                        f'({msg}) retry {consecutive_set_failures}/3'
                    )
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

        # 3.4 立即 STAY 锁死当前位置，彻底清除流式接近残留前瞻点，避免下潜途中滑过杆子
        self._node._send_action_goal(
            BasicMotion.Goal.STAY, [0.0, 0.0, 0.0, 0.0], '', timeout=2.0, quiet=True
        )
        cur_x, cur_y, _, cur_yaw = self._current_pose_xyzyaw()
        self._node._cmd_x, self._node._cmd_y, self._node._cmd_yaw = cur_x, cur_y, cur_yaw

        # 3.5 在 3m 停船点原地垂直下潜至撞标深度 bump_depth
        if abs(cruise_z - self._bump_depth) > 0.03:
            if not self._set_depth(self._bump_depth):
                return False

        # 4. 停在 3m 处依次「看向先验坐标 → 看向预测坐标 → 左右搜索」+ 精密 Yaw 对准 + 直行实撞
        max_bump_attempts = max(1, int(self._params.get('max_bump_attempts', 2)))
        retry_retreat_dist = max(1.0, float(self._params.get('retry_retreat_dist', 2.5)))
        bumped_ok = False
        contact_confirmed = False
        retreat_impact_hit = False
        flare_xy = (self._target_x, self._target_y)
        rad = math.radians(heading)

        for attempt in range(1, max_bump_attempts + 1):
            if self._is_cancelled():
                return False
            found_yaw = None
            cur_x, cur_y, _, cur_yaw = self._current_pose_xyzyaw()
            preset_yaw = _wrap_deg(
                math.degrees(math.atan2(self._target_y - cur_y, self._target_x - cur_x))
            ) if math.hypot(self._target_x - cur_x, self._target_y - cur_y) > 0.2 else heading
            tracked_xy = self._best_tracked_flare_odom()
            pred_yaw = (
                _wrap_deg(math.degrees(math.atan2(tracked_xy[1] - cur_y, tracked_xy[0] - cur_x)))
                if (tracked_xy is not None and math.hypot(tracked_xy[0] - cur_x, tracked_xy[1] - cur_y) > 0.2)
                else None
            )

            # 若当前视野未直接锁定立标，按顺序：先看先验坐标 -> 再看预测坐标 -> 再左右扫视搜索
            did_look_search = False
            if self._measure_flare_bearing_and_pos() is None:
                did_look_search = True
                if callable(set_ind):
                    set_ind('searching')
                look_deadline = self._clock() + max(30.0, self._yaw_turn_timeout * 4.0)
                found_yaw = self._turn_and_observe(
                    preset_yaw,
                    f'prior ({self._target_x:.2f},{self._target_y:.2f})',
                    self._look_hold_s,
                    self._look_min_hits,
                    look_deadline,
                )
                if found_yaw is None and pred_yaw is not None and not self._is_cancelled():
                    if abs(_angle_diff_deg(pred_yaw, preset_yaw)) >= self._tracked_yaw_min_diff_deg:
                        found_yaw = self._turn_and_observe(
                            pred_yaw,
                            f'predicted ({tracked_xy[0]:.2f},{tracked_xy[1]:.2f})',
                            self._look_hold_s,
                            self._look_min_hits,
                            look_deadline,
                        )
                if found_yaw is None and self._yaw_scan_enabled and not self._is_cancelled():
                    scan_center = pred_yaw if pred_yaw is not None else preset_yaw
                    found_yaw = self._yaw_scan_for_flare(scan_center, look_deadline)
                if found_yaw is not None:
                    spotted = True
                    heading = found_yaw

            aligned_yaw = pred_yaw if pred_yaw is not None else preset_yaw
            aligned_ok = False
            est_xy = None
            if spotted or self._measure_flare_bearing_and_pos() is not None:
                if callable(set_ind):
                    set_ind('aligning')
                cur_x, cur_y, _, cur_yaw_now = self._current_pose_xyzyaw()
                fast_meas = (
                    self._measure_flare_bearing_and_pos()
                    if (self._align_while_moving and attempt == 1)
                    else None
                )
                if fast_meas is not None and abs(_angle_diff_deg(fast_meas[0], cur_yaw_now)) <= 6.0:
                    aligned_ok = True
                    aligned_yaw = fast_meas[0]
                    est_xy = fast_meas[1]
                    self._logger.info(
                        f'FlareBumper[{self._flare_color}]: MOVE-WHILE-ALIGN engaged! '
                        f'skipping stationary align (yaw={aligned_yaw:.1f}°, cur={cur_yaw_now:.1f}°)'
                    )
                else:
                    aligned_ok, aligned_yaw, est_xy = self._align_yaw_to_flare(
                        cur_x, cur_y, self._bump_depth
                    )
                if not aligned_ok and not did_look_search and not self._is_cancelled():
                    self._logger.warn(
                        f'FlareBumper[{self._flare_color}]: attempt {attempt} align lost target -> '
                        f'looking at prior -> predicted -> yaw scan'
                    )
                    look_deadline = self._clock() + max(30.0, self._yaw_turn_timeout * 4.0)
                    found_yaw = self._turn_and_observe(
                        preset_yaw,
                        f'prior ({self._target_x:.2f},{self._target_y:.2f})',
                        self._look_hold_s,
                        self._look_min_hits,
                        look_deadline,
                    )
                    if found_yaw is None and pred_yaw is not None and not self._is_cancelled():
                        if abs(_angle_diff_deg(pred_yaw, preset_yaw)) >= self._tracked_yaw_min_diff_deg:
                            found_yaw = self._turn_and_observe(
                                pred_yaw,
                                f'predicted ({tracked_xy[0]:.2f},{tracked_xy[1]:.2f})',
                                self._look_hold_s,
                                self._look_min_hits,
                                look_deadline,
                            )
                    if found_yaw is None and self._yaw_scan_enabled and not self._is_cancelled():
                        scan_center = pred_yaw if pred_yaw is not None else preset_yaw
                        found_yaw = self._yaw_scan_for_flare(scan_center, look_deadline)
                    if found_yaw is not None:
                        cur_x, cur_y, _, _ = self._current_pose_xyzyaw()
                        aligned_ok, aligned_yaw, est_xy = self._align_yaw_to_flare(
                            cur_x, cur_y, self._bump_depth
                        )
                if not aligned_ok:
                    if found_yaw is not None:
                        # 保留扫视/部分对准已捕获的实时航向，不再丢弃并退回误差较大的先验朝向
                        keep_yaw = aligned_yaw if est_xy is not None else found_yaw
                        aligned_yaw = keep_yaw
                        self._logger.warn(
                            f'FlareBumper[{self._flare_color}]: attempt {attempt} align incomplete, '
                            f'keeping spotted yaw={aligned_yaw:.1f}° (est_xy={est_xy})'
                        )
                    elif pred_yaw is not None and tracked_xy is not None:
                        aligned_yaw = pred_yaw
                        est_xy = tracked_xy
                        self._logger.warn(
                            f'FlareBumper[{self._flare_color}]: attempt {attempt} align incomplete, '
                            f'falling back to predicted ({tracked_xy[0]:.2f},{tracked_xy[1]:.2f}) yaw={aligned_yaw:.1f}°'
                        )
                    else:
                        aligned_yaw = preset_yaw if self._use_field_nav else heading
                        est_xy = None
                        self._logger.warn(
                            f'FlareBumper[{self._flare_color}]: attempt {attempt} align incomplete, '
                            f'falling back to prior heading={aligned_yaw:.1f}°'
                        )
            elif pred_yaw is not None and tracked_xy is not None:
                aligned_yaw = pred_yaw
                est_xy = tracked_xy
                self._logger.warn(
                    f'FlareBumper[{self._flare_color}]: attempt {attempt} not spotted after prior/predicted/scan, '
                    f'falling back to predicted ({tracked_xy[0]:.2f},{tracked_xy[1]:.2f}) yaw={aligned_yaw:.1f}°'
                )
            else:
                aligned_yaw = preset_yaw
                est_xy = None
                self._logger.warn(
                    f'FlareBumper[{self._flare_color}]: attempt {attempt} not spotted after prior/predicted/scan, '
                    f'falling back to prior yaw={aligned_yaw:.1f}°'
                )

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
            # 实机撞杆会被撞倒，开启 unseen_confirm 时预留足够前冲裕量以便完成连续 1m 无检确认
            eff_overshoot = (
                max(self._bump_overshoot, self._unseen_confirm_dist_m + 0.15)
                if self._unseen_confirm_enabled
                else self._bump_overshoot
            )
            bump_dist = min(self._max_bump_dist, max(0.3, raw_dist + eff_overshoot))
            rad = math.radians(aligned_yaw)
            bump_goal_x = cur_x + bump_dist * math.cos(rad)
            bump_goal_y = cur_y + bump_dist * math.sin(rad)
            clamped_gx, clamped_gy = self._clamp_inside_pool(bump_goal_x, bump_goal_y, margin=0.85)
            if clamped_gx != bump_goal_x or clamped_gy != bump_goal_y:
                self._logger.warn(
                    f'FlareBumper[{self._flare_color}]: clamped bump goal '
                    f'({bump_goal_x:.2f},{bump_goal_y:.2f}) -> ({clamped_gx:.2f},{clamped_gy:.2f}) '
                    f'inside pool wall margin=0.85m'
                )
                bump_goal_x, bump_goal_y = clamped_gx, clamped_gy
                bump_dist = math.hypot(bump_goal_x - cur_x, bump_goal_y - cur_y)

            # 3m 停船起冲时总路程可达 4.5m+，按实车巡航速度动态给足超时避免差 1 秒未撞完就超时倒车
            eff_bump_timeout = max(self._bump_timeout, bump_dist / 0.08 + 15.0)
            self._logger.info(
                f'FlareBumper[{self._flare_color}]: attempt {attempt}/{max_bump_attempts} '
                f'bumping flare -> ({bump_goal_x:.2f}, {bump_goal_y:.2f}) '
                f'dist={bump_dist:.2f}m (raw={raw_dist:.2f}m + overshoot={eff_overshoot:.2f}m, '
                f'unseen_confirm={self._unseen_confirm_dist_m:.2f}m, timeout={eff_bump_timeout:.0f}s) '
                f'at z={self._bump_depth:.2f}m yaw={aligned_yaw:.1f}°'
            )
            bump_deadline = self._clock() + eff_bump_timeout
            stall_anchor = None
            stall_since = None
            vel_hist: deque[tuple[float, float]] = deque(maxlen=40)
            dvdt_hist: deque[tuple[float, float]] = deque(maxlen=60)
            saw_flare_in_bump = bool(aligned_ok)
            last_seen_norm_x: float | None = 0.0 if aligned_ok else None
            unseen_anchor = None
            unseen_anchor_dist = None
            unseen_miss_logged = False
            bumped_ok = False
            contact_confirmed = False
            consecutive_bump_set_failures = 0
            start_bump_x, start_bump_y = cur_x, cur_y
            initial_bump_yaw = aligned_yaw
            prev_sample: tuple[float, float, float] | None = None
            jerk_pending: dict | None = None
            while self._clock() < bump_deadline and not self._is_cancelled():
                tick = self._clock()
                cx, cy, _, _ = self._current_pose_xyzyaw()
                rem_goal = math.hypot(bump_goal_x - cx, bump_goal_y - cy)
                dist_flare = math.hypot(flare_xy[0] - cx, flare_xy[1] - cy)
                # 带符号前向推进距离：倒车惯性后溜为负值，绝不计为有效前冲
                fwd_traveled = (
                    (cx - start_bump_x) * math.cos(rad)
                    + (cy - start_bump_y) * math.sin(rad)
                )

                # 动力学撞击检测：需同时满足 (1) 靠近立标 (2) 无违背物理的巨幅反向 DVL 跳变
                # (3) 持续确认 hold_s 内原始速度未恢复（过滤 0.25~0.45s DVL false-lock 尖峰）
                jerk_near_limit = (
                    max(1.20, self._contact_detect_dist + 0.30)
                    if est_xy is not None
                    else max(0.85, self._contact_detect_dist)
                )
                near_flare_jerk = dist_flare <= jerk_near_limit
                if self._jerk_confirm_enabled:
                    if prev_sample is None:
                        prev_sample = (tick, cx, cy)
                    else:
                        dt_s = tick - prev_sample[0]
                        if dt_s >= 0.08:
                            vf_raw = (
                                ((cx - prev_sample[1]) / dt_s) * math.cos(rad)
                                + ((cy - prev_sample[2]) / dt_s) * math.sin(rad)
                            )
                            prev_sample = (tick, cx, cy)
                            # 轻度 2 点平滑，降低 DVL 瞬时噪声
                            vf = 0.5 * (vf_raw + vel_hist[-1][1]) if vel_hist else vf_raw
                            if jerk_pending is not None:
                                recover_thresh = jerk_pending['prev_vf'] - 0.5 * self._jerk_min_speed_drop
                                if vf_raw > recover_thresh:
                                    self._logger.warn(
                                        f'FlareBumper[{self._flare_color}]: DYN IMPACT candidate cancelled '
                                        f'(vf_raw={vf_raw:.2f}>{recover_thresh:.2f}m/s after '
                                        f'{tick - jerk_pending["t0"]:.2f}s -> likely DVL spike)'
                                    )
                                    jerk_pending = None
                                elif (tick - jerk_pending['t0']) >= self._jerk_confirm_hold_s:
                                    bumped_ok = True
                                    contact_confirmed = True
                                    self._logger.info(
                                        f'FlareBumper[{self._flare_color}]: DYN IMPACT detected on attempt {attempt}! '
                                        f'(dv/dt={jerk_pending["dvdt"]:+.3f}, avg1s={jerk_pending["avg_base"]:.3f}, '
                                        f'ratio={jerk_pending["ratio"]:.1f}x >= {self._jerk_ratio_thresh:.1f}x, '
                                        f'vf={jerk_pending["prev_vf"]:.2f}->{vf:.2f}m/s, '
                                        f'drop={jerk_pending["speed_drop"]:.2f}m/s>={self._jerk_min_speed_drop:.2f}m/s, '
                                        f'hold={tick - jerk_pending["t0"]:.2f}s, dist_flare={dist_flare:.2f}m, '
                                        f'fwd={fwd_traveled:.2f}m)'
                                    )
                                    break
                            if vel_hist:
                                dt_v = tick - vel_hist[-1][0]
                                if dt_v >= 0.05:
                                    prev_vf = vel_hist[-1][1]
                                    dvdt = (vf - prev_vf) / dt_v
                                    # 取 [tick - window - 0.15, tick - 0.15] 作为撞前基线
                                    base_vals = [
                                        abs(a) for (ta, a) in dvdt_hist
                                        if (tick - self._jerk_window_s - 0.15) <= ta <= (tick - 0.15)
                                    ]
                                    dvdt_hist.append((tick, dvdt))
                                    speed_drop = prev_vf - vf
                                    phys_ok = vf_raw >= -max(self._jerk_max_reverse_mps, 1.5 * prev_vf)
                                    if (
                                        jerk_pending is None
                                        and near_flare_jerk
                                        and phys_ok
                                        and fwd_traveled >= self._stall_min_advance_m
                                        and prev_vf >= self._jerk_min_prev_speed
                                        and speed_drop >= self._jerk_min_speed_drop
                                        and dvdt <= -self._jerk_min_decel
                                        and len(base_vals) >= 3
                                    ):
                                        avg_base = max(_JERK_MIN_BASELINE, sum(base_vals) / len(base_vals))
                                        ratio = abs(dvdt) / avg_base
                                        if ratio >= self._jerk_ratio_thresh:
                                            if self._jerk_confirm_hold_s <= 0.0:
                                                bumped_ok = True
                                                contact_confirmed = True
                                                self._logger.info(
                                                    f'FlareBumper[{self._flare_color}]: DYN IMPACT detected on attempt {attempt}! '
                                                    f'(dv/dt={dvdt:+.3f}, avg1s={avg_base:.3f}, ratio={ratio:.1f}x >= '
                                                    f'{self._jerk_ratio_thresh:.1f}x, vf={prev_vf:.2f}->{vf:.2f}m/s, '
                                                    f'drop={speed_drop:.2f}m/s>={self._jerk_min_speed_drop:.2f}m/s, '
                                                    f'dist_flare={dist_flare:.2f}m, fwd={fwd_traveled:.2f}m)'
                                                )
                                                break
                                            jerk_pending = {
                                                't0': tick,
                                                'prev_vf': prev_vf,
                                                'dvdt': dvdt,
                                                'avg_base': avg_base,
                                                'ratio': ratio,
                                                'speed_drop': speed_drop,
                                            }
                            vel_hist.append((tick, vf))

                # 途中弱闭环锁中：仍能看到标杆时微调 yaw，避免死锁航向导致侧偏擦过
                vis_norm_x = self._best_visible_norm_x()
                if vis_norm_x is not None:
                    saw_flare_in_bump = True
                    last_seen_norm_x = vis_norm_x
                    unseen_anchor = None
                    unseen_anchor_dist = None
                    unseen_miss_logged = False
                    if self._bump_servo_enabled and rem_goal > 0.6:
                        meas_now = self._measure_flare_bearing_and_pos()
                        if meas_now is not None:
                            delta_y = _angle_diff_deg(meas_now[0], aligned_yaw)
                            delta_y = max(-self._max_yaw_step_deg, min(self._max_yaw_step_deg, delta_y))
                            cand_yaw = _wrap_deg(aligned_yaw + self._bump_servo_gain * delta_y)
                            # 限制途中伺服累计偏转 <= ±20°，防误锁隔壁立标/门杆把船拖离目标（如 004022 拖走 11.3m）
                            total_drift = _angle_diff_deg(cand_yaw, initial_bump_yaw)
                            if abs(total_drift) > 20.0:
                                cand_yaw = _wrap_deg(initial_bump_yaw + math.copysign(20.0, total_drift))
                            aligned_yaw = cand_yaw
                            rad = math.radians(aligned_yaw)
                elif self._unseen_confirm_enabled and saw_flare_in_bump:
                    if unseen_anchor is None:
                        unseen_anchor = (cx, cy)
                        unseen_anchor_dist = dist_flare
                    unseen_dist = (
                        (cx - unseen_anchor[0]) * math.cos(rad)
                        + (cy - unseen_anchor[1]) * math.sin(rad)
                    )
                    if unseen_dist >= self._unseen_confirm_dist_m:
                        # 区分正撞/撞倒 vs 盲撞迷雾丢失/侧偏滑出：
                        # 仅在 (1) 撞前已视觉对准 (2) 消失位置贴近立标 (3) 从画面中央消失 时才判命中
                        max_vanish_dist = max(1.10, self._contact_detect_dist + 0.20)
                        near_vanish = (
                            unseen_anchor_dist is not None
                            and unseen_anchor_dist <= max_vanish_dist
                        )
                        if not aligned_ok:
                            if not unseen_miss_logged:
                                unseen_miss_logged = True
                                self._logger.warn(
                                    f'FlareBumper[{self._flare_color}]: flare unseen for {unseen_dist:.2f}m '
                                    f'during BLIND bump (aligned_ok=False, norm_x={last_seen_norm_x}) -> '
                                    f'NOT confirming hit (keep going for stall/retry/spiral)!'
                                )
                        elif not near_vanish:
                            if not unseen_miss_logged:
                                unseen_miss_logged = True
                                self._logger.warn(
                                    f'FlareBumper[{self._flare_color}]: flare vanished TOO FAR from estimate '
                                    f'(anchor_dist={unseen_anchor_dist:.2f}m > {max_vanish_dist:.2f}m) -> '
                                    f'likely fog/occlusion, NOT confirming hit!'
                                )
                        elif last_seen_norm_x is not None and last_seen_norm_x <= self._unseen_center_norm_x:
                            bumped_ok = True
                            contact_confirmed = True
                            self._logger.info(
                                f'FlareBumper[{self._flare_color}]: flare vanished at CENTER '
                                f'(norm_x={last_seen_norm_x:.2f} <= {self._unseen_center_norm_x:.2f}, '
                                f'anchor_dist={unseen_anchor_dist:.2f}m) '
                                f'and unseen for {unseen_dist:.2f}m on attempt {attempt} -> confirmed hit/knockdown!'
                            )
                            break
                        elif not unseen_miss_logged:
                            unseen_miss_logged = True
                            self._logger.warn(
                                f'FlareBumper[{self._flare_color}]: flare exited OFF-CENTER '
                                f'(norm_x={last_seen_norm_x if last_seen_norm_x is not None else -1:.2f} > '
                                f'{self._unseen_center_norm_x:.2f}) after {unseen_dist:.2f}m -> likely MISSED, NOT confirming hit!'
                            )
                            bumped_ok = True
                            break

                # 若撞前已对准且仍能看到标杆，允许受限延长前推（禁止盲撞或误检拖船横穿 9m 泳池）
                # 用欧氏位移与投影距离最大值计数，防止 yaw 旋转导致 fwd_traveled 缩水或偏航绕过 bump_goal 无限前冲
                ext_traveled = max(fwd_traveled, math.hypot(cx - start_bump_x, cy - start_bump_y))
                max_ext_dist = min(self._max_bump_dist, max(bump_dist + 1.0, raw_dist + 2.5))
                if ext_traveled >= max_ext_dist:
                    bumped_ok = True
                    self._logger.info(
                        f'FlareBumper[{self._flare_color}]: attempt {attempt} reached max bump distance '
                        f'(traveled={ext_traveled:.2f}m >= {max_ext_dist:.2f}m, dist_flare={dist_flare:.2f}m)'
                    )
                    break
                if rem_goal <= self._arrive_tol:
                    if (
                        self._unseen_confirm_enabled
                        and aligned_ok
                        and vis_norm_x is not None
                        and ext_traveled < max_ext_dist
                    ):
                        ext = min(self._advance_step, max_ext_dist - max(0.0, ext_traveled))
                        bump_goal_x, bump_goal_y = self._clamp_inside_pool(
                            cx + ext * math.cos(rad), cy + ext * math.sin(rad), margin=0.85
                        )
                        rem_goal = math.hypot(bump_goal_x - cx, bump_goal_y - cy)
                    else:
                        bumped_ok = True
                        self._logger.info(
                            f'FlareBumper[{self._flare_color}]: attempt {attempt} passed through flare target '
                            f'(dist_flare={dist_flare:.2f}m, last_norm_x={last_seen_norm_x})'
                        )
                        break

                # 物理撞击停滞检测（仿真刚性杆兜底）：必须为正向有效推进且真正贴近目标立标，
                # 防止 (a) 3m 外倒车刹停拐点误判，或 (b) 盲撞冲过立标撞上泳池墙 (120351 dist_flare=1.86m) 误判！
                max_stall_dist = max(1.50, self._contact_detect_dist + 0.60)
                near_flare = dist_flare <= max_stall_dist
                if self._stall_confirm_enabled and fwd_traveled >= self._stall_min_advance_m and near_flare:
                    if stall_anchor is None or math.hypot(cx - stall_anchor[0], cy - stall_anchor[1]) >= self._contact_stall_move:
                        stall_anchor = (cx, cy)
                        stall_since = tick
                    elif (tick - stall_since) >= self._contact_stall_s:
                        bumped_ok = True
                        contact_confirmed = True
                        self._logger.info(
                            f'FlareBumper[{self._flare_color}]: physical contact confirmed on attempt {attempt}! '
                            f'(fwd={fwd_traveled:.2f}m, dist_flare={dist_flare:.2f}m, stalled {tick - stall_since:.2f}s)'
                        )
                        break
                else:
                    stall_anchor = None
                    stall_since = None

                step = max(0.35, min(rem_goal, self._advance_step))
                tx, ty = self._clamp_inside_pool(
                    cx + step * math.cos(rad), cy + step * math.sin(rad), margin=0.85
                )
                ok, msg = self._node._send_action_goal(
                    BasicMotion.Goal.SET,
                    [tx, ty, self._bump_depth, aligned_yaw],
                    'xyzrz',
                    timeout=2.0,
                    quiet=True,
                    update_only=True,
                )
                if ok:
                    consecutive_bump_set_failures = 0
                    self._node._cmd_x, self._node._cmd_y, self._node._cmd_yaw = tx, ty, aligned_yaw
                else:
                    consecutive_bump_set_failures += 1
                    msg_low = str(msg).lower()
                    if ('waiting for valid odom' in msg_low or 'result timeout' in msg_low) and consecutive_bump_set_failures <= 3:
                        self._logger.warn(
                            f'FlareBumper[{self._flare_color}]: transient bump SET failure '
                            f'({msg}) retry {consecutive_bump_set_failures}/3'
                        )
                    else:
                        self._logger.error(f'FlareBumper[{self._flare_color}]: bump SET failed: {msg}')
                        return False

                elapsed = self._clock() - tick
                if elapsed < self._step_period:
                    self._sleep(self._step_period - elapsed)

            if self._is_cancelled():
                return False
            if contact_confirmed:
                break
            if attempt < max_bump_attempts:
                retry_standoff = max(1.5, float(self._params.get('retry_turn_standoff_m', 2.2)))
                self._logger.warn(
                    f'FlareBumper[{self._flare_color}]: attempt {attempt}/{max_bump_attempts} '
                    f'did not confirm contact -> advancing past flare ({retry_standoff:.2f}m) and turning 180° for re-bump!'
                )
                heading = self._advance_and_turn_for_retry(
                    flare_xy, aligned_yaw, self._bump_depth, standoff_m=retry_standoff
                )
                self._reset_filter()

        if not bumped_ok:
            self._logger.warn(f'FlareBumper[{self._flare_color}]: bump phase timed out')

        # 5.5 兜底：若直线撞击未确认物理接触（滑偏或浑水盲撞），绕目标点做渐扩螺旋画圈扫撞
        spiral_used = False
        if not contact_confirmed and self._spiral_enabled and not self._is_cancelled():
            spiral_used = True
            if self._spiral_sweep_bump(flare_xy[0], flare_xy[1], self._bump_depth):
                bumped_ok = True
                contact_confirmed = True

        # 6. 撞完安全脱离：若倒退撞杆或开启 lift_clear_on_hit 且已确认撞击，
        # 先短距回退脱离杆体再上浮越过杆顶，防止船头卡死在立标上导致下一任务原地顶杆 150s。
        if (retreat_impact_hit or (self._lift_clear_on_hit and contact_confirmed)) and not self._is_cancelled():
            safe_z = min(self._bump_depth, self._transit_depth)
            backoff_m = max(0.0, float(self._params.get('lift_clear_backoff_m', 0.85)))
            if backoff_m > 0.0:
                cur_x, cur_y, _, cur_yaw = self._current_pose_xyzyaw()
                b_rad = math.radians(aligned_yaw)
                bx, by = self._clamp_inside_pool(
                    cur_x - backoff_m * math.cos(b_rad),
                    cur_y - backoff_m * math.sin(b_rad),
                    margin=0.85,
                )
                backoff_timeout = max(5.0, float(self._params.get('lift_clear_timeout_s', 16.0)))
                self._logger.info(
                    f'FlareBumper[{self._flare_color}]: backing off {backoff_m:.2f}m and lifting '
                    f'to safe depth z={safe_z:.2f}m -> ({bx:.2f}, {by:.2f}, z={safe_z:.2f}) '
                    f'(timeout={backoff_timeout:.0f}s)'
                )
                try:
                    ok_lc, msg_lc = self._node._send_action_goal(
                        BasicMotion.Goal.SET,
                        [bx, by, safe_z, cur_yaw],
                        'xyz',
                        timeout=backoff_timeout,
                        tolerance=(0.45, 0.45, 0.15, 30.0),
                    )
                except TypeError:
                    ok_lc, msg_lc = self._node._send_action_goal(
                        BasicMotion.Goal.SET,
                        [bx, by, safe_z, cur_yaw],
                        'xyz',
                        timeout=backoff_timeout,
                    )
                if ok_lc:
                    self._node._cmd_x, self._node._cmd_y, self._node._cmd_z = bx, by, safe_z
                else:
                    self._logger.warn(
                        f'FlareBumper[{self._flare_color}]: back-off + lift SET failed ({msg_lc}) -> depth only'
                    )
                    self._set_depth(safe_z)
            else:
                self._logger.info(
                    f'FlareBumper[{self._flare_color}]: lifting to safe depth z={safe_z:.2f}m '
                    f'to clear flare (skipping slow reverse retreat)'
                )
                self._set_depth(safe_z)
        elif self._retreat_dist > 0.0 and not self._is_cancelled():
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
                    self._logger.warn(f'FlareBumper[{self._flare_color}]: retreat failed: {msg} -> lifting to safe depth')
                    self._set_depth(min(self._bump_depth, self._transit_depth))

        self._logger.info(f'FlareBumper[{self._flare_color}]: bump complete!')
        return bumped_ok

    def _spiral_sweep_bump(self, center_x: float, center_y: float, depth: float) -> bool:
        """未确认物理接触时的渐扩螺旋扫撞兜底，沿切线朝向推进，停滞即判实撞成功。"""
        sx0, sy0, _, _ = self._current_pose_xyzyaw()
        init_dist = math.hypot(sx0 - center_x, sy0 - center_y)
        max_start_dist = max(4.0, self._spiral_max_radius + 2.8)
        if init_dist > max_start_dist:
            self._logger.warn(
                f'FlareBumper[{self._flare_color}]: too far from spiral center '
                f'({init_dist:.2f}m > {max_start_dist:.2f}m) -> skipping blind spiral sweep at z={depth:.2f}m'
            )
            return False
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

        # 先刹停前冲惯性，避免进入螺旋首段 170° 折返产生 U 型回摆，导致净位移误判为受阻撞击
        self._node._send_action_goal(
            BasicMotion.Goal.STAY,
            [0.0, 0.0, 0.0, 0.0],
            '',
            timeout=min(2.0, max(0.5, deadline - self._clock())),
            quiet=True,
        )

        for _ in range(max(1, max_steps)):
            rem_budget = deadline - self._clock()
            if self._is_cancelled() or rem_budget < 4.0:
                break
            rad = math.radians(angle_deg)
            wx, wy = self._clamp_inside_pool(
                center_x + radius * math.cos(rad),
                center_y + radius * math.sin(rad),
                margin=0.85,
            )
            sx, sy, _, _ = self._current_pose_xyzyaw()
            wp_dist = math.hypot(wx - sx, wy - sy)
            # 朝向切线方向推进（船头向前，既提高撞击截面积也保持前视相机视野）
            tangent_yaw = _wrap_deg(angle_deg + 90.0)
            wp_timeout = max(self._spiral_wp_timeout, min(28.0, wp_dist / 0.09 + 8.0))
            wp_budget = min(wp_timeout, rem_budget)
            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.WMOVE,
                [wx, wy, depth, tangent_yaw],
                'xyzrz',
                timeout=wp_budget,
                quiet=True,
            )
            now = self._clock()
            cx, cy, _, _ = self._current_pose_xyzyaw()
            moved = math.hypot(cx - sx, cy - sy)
            dist_center = math.hypot(cx - center_x, cy - center_y)
            if not ok and 'waiting for valid odom' not in str(msg).lower():
                min_progress = max(0.12, self._contact_stall_move * 2.4)
                # 若剩余全局预算不足以跑完本段航点，超时来自 deadline 截断而非物理阻挡（060140）
                if wp_budget >= 4.0 and moved < min_progress and dist_center <= max(1.50, self._spiral_max_radius + 0.30):
                    self._logger.info(
                        f'FlareBumper[{self._flare_color}]: spiral contact/blocked at '
                        f'({cx:.2f}, {cy:.2f}) r={radius:.2f}m moved={moved:.2f}m ({msg})'
                    )
                    self._node._cmd_x, self._node._cmd_y, self._node._cmd_yaw = cx, cy, tangent_yaw
                    return True
                self._logger.warn(
                    f'FlareBumper[{self._flare_color}]: spiral wp timed out in open water '
                    f'(moved={moved:.2f}m, dist_center={dist_center:.2f}m, r={radius:.2f}m, {msg}) -> continuing'
                )
                self._node._cmd_x, self._node._cmd_y, self._node._cmd_yaw = cx, cy, tangent_yaw
                angle_deg += self._spiral_angle_step_deg
                radius += self._spiral_radius_step * (self._spiral_angle_step_deg / 360.0)
                if radius > self._spiral_max_radius:
                    break
                continue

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
        self._logger.info(f'FlareBumper[{self._flare_color}] destroyed')
