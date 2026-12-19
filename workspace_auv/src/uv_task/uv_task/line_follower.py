"""管道巡线子任务 — 自包含感知订阅、PID 和搜索逻辑。

仅在 ``follow_line`` 任务执行期间存活。构造函数创建下视
LineState / DetectionArray 订阅，``destroy()`` 清理所有资源，
因此不会对其他任务产生副作用。
"""

import math
import threading
import time
from typing import TYPE_CHECKING

from uv_msgs.action import BasicMotion
from uv_msgs.msg import DetectionArray, LineState

if TYPE_CHECKING:
    from uv_task.task_runner import TaskRunnerNode


# ==========================================================================
# PID 及运动控制参数（可通过 tasks.json params 覆盖）
# ==========================================================================

# ── 横向 PID：center_error → dy（把 AUV 推回管道中心）─────────────
_LINE_PID_P = 0.00023            # 比例增益
_LINE_PID_I = 0.0                # 积分增益
_LINE_PID_D = 0.0                # 微分增益
_LINE_PID_OUTPUT_LIMIT = 0.5    # PID 输出限幅 (m)
_LINE_PID_RESET_DT = 1.0         # dt 超过此值 → 重置积分 (s)
_LINE_PID_INTEGRAL_LIMIT_PX = 1000.0  # 积分限幅 (像素·s)
_LINE_LATERAL_SIGN = -1.0        # 横向修正方向符号
_MAX_LATERAL_STEP = 0.1         # 单步最大横向移动 (m)

# ── 偏航 PID：heading_error_deg → dyaw（对齐管道方向）─────────────
_HEADING_PID_P = 0.4            # 比例增益
_HEADING_PID_I = 0.005           # 积分增益
_HEADING_PID_D = 0.02            # 微分增益
_HEADING_PID_OUTPUT_LIMIT = 12.0 # PID 输出限幅 (°)
_HEADING_PID_RESET_DT = 1.5      # dt 超过此值 → 重置积分 (s)
_HEADING_INTEGRAL_LIMIT = 60.0   # 积分限幅 (°·s)
_LINE_YAW_SIGN = 1.0             # 偏航修正方向符号
_MAX_YAW_STEP = 14.0             # 单步最大偏航 (°)

# ── 前向运动 ─────────────────────────────────────────────────────
_FORWARD_STEP = 0.06            # 基础前进步长 (m)
_MIN_FORWARD_STEP = 0.01         # 修正量大时的最小前进步长 (m)

# ── 盲跟 (coast) ─────────────────────────────────────────────────
_COAST_FORWARD_STEP = 0.05       # 盲跟前进步长 (m)
_COAST_LATERAL_GAIN = 0.15       # 盲跟横向比例增益

# ── 丢帧恢复 ─────────────────────────────────────────────────────
_LOST_TOLERANCE = 6           # 连续丢帧容忍帧数，超过则进入搜索

# ── 搜索阶段（左右横扫）──────────────────────────────────────────
_SEARCH_SWEEP = 0.50             # 左右扫描幅度 (m)
_SEARCH_MICRO_STEP = 0.01        # 搜索微步步长 (m)

# ── 感知 ─────────────────────────────────────────────────────────
_PERCEPTION_MAX_AGE = 0.60       # 感知数据最大有效期 (s)

# ── 标记处理 ─────────────────────────────────────────────────────
# 默认值为实机模型顺序: triangle=7, square=5
_TRIANGLE_CLASS_ID = 7
_SQUARE_CLASS_ID = 5
_TASK_TIMEOUT = 180.0            # 任务总超时 (s)

# 标记触发与抑制区域（bbox 中心 y / 图像高度 的比例）
_MARK_SUPPRESS_UPPER_FRAC = 1.0 / 5.0   # bbox 在上方此比例 → 解除抑制
_MARK_TRIGGER_LOWER_FRAC = 1.0 / 5.0    # bbox 在下方此比例 → 触发

# 三角形标记动作
_TRIANGLE_XY_ADJUST_DX = 0.16    # 对准后前移 (m)
_TRIANGLE_XY_ADJUST_DY = -0.13    # 对准后右移 (m)
_TRIANGLE_SINK_DEPTH = 0.72       # 下沉深度 (m)
_TRIANGLE_MIN_DIST = 0.3         # 解除抑制所需最小移动距离 (m)

# 正方形标记动作
_SQUARE_ROTATION_STEP = 36    # 单次 BMOVE rz 角度 (°)
_SQUARE_ROTATION_COUNT = 10       # 旋转次数 (3×120°=360°)
_SQUARE_MIN_DIST = 0.3           # 解除抑制所需最小移动距离 (m)


# ==========================================================================
# 模块级辅助函数
# ==========================================================================


def _clamp(value: float, low: float, high: float) -> float:
    """将控制量限制在指定上下限内。"""
    return max(low, min(high, value))


def _wrap_degrees(angle: float) -> float:
    """将角度归一化到 [-180, 180]。"""
    while angle > 180.0:
        angle -= 360.0
    while angle < -180.0:
        angle += 360.0
    return angle


def _apply_body_delta(cmd_x, cmd_y, cmd_z, cmd_yaw, dx, dy, dz, dyaw):
    """BMOVE 成功后更新命令跟踪值（FRD 增量 → NED 世界系）。"""
    yaw_rad = math.radians(cmd_yaw)
    return (
        cmd_x + math.cos(yaw_rad) * dx - math.sin(yaw_rad) * dy,
        cmd_y + math.sin(yaw_rad) * dx + math.cos(yaw_rad) * dy,
        cmd_z + dz,
        _wrap_degrees(cmd_yaw + dyaw),
    )


# ==========================================================================
# LineFollower
# ==========================================================================


class LineFollower:
    """管道巡线子任务 — 自包含感知订阅、PID 和搜索逻辑。"""

    def __init__(self, node: 'TaskRunnerNode', params: dict):
        self._node = node
        self._params = params
        self._logger = node.get_logger()
        self._stopped = False

        # ── 感知订阅（仅下视相机） ──
        self._lock = threading.RLock()
        self._line_states = {}       # camera_name → (monotonic, LineState)
        self._down_detections = {}   # camera_name → (monotonic, DetectionArray)
        self._subs = []
        for cam in ('down_left', 'down_right'):
            self._subs.append(node.create_subscription(
                LineState, f'/perception/line/{cam}',
                lambda msg, c=cam: self._line_cb(c, msg), 10))
            self._subs.append(node.create_subscription(
                DetectionArray, f'/perception/detection/{cam}',
                lambda msg, c=cam: self._det_cb(c, msg), 10))

        # ── PID 状态（横向和偏航独立控制）──
        self._lat_prev_err = None
        self._lat_integral = 0.0
        self._lat_last_t = None
        self._head_prev_err = None
        self._head_integral = 0.0
        self._head_last_t = None

        # ── 参数加载（tasks.json params 覆盖模块级默认值）────
        self._timeout = float(params.get('timeout', _TASK_TIMEOUT))
        self._perception_max_age = float(params.get('perception_max_age', _PERCEPTION_MAX_AGE))
        self._lost_max = int(params.get('lost_tolerance', _LOST_TOLERANCE))

        # 横向 PID
        self._line_pid_p = float(params.get('line_pid_p', _LINE_PID_P))
        self._line_pid_i = float(params.get('line_pid_i', _LINE_PID_I))
        self._line_pid_d = float(params.get('line_pid_d', _LINE_PID_D))
        self._line_pid_output_limit = float(params.get('line_pid_output_limit', _LINE_PID_OUTPUT_LIMIT))
        self._line_pid_reset_dt = float(params.get('line_pid_reset_dt', _LINE_PID_RESET_DT))
        self._line_pid_integral_limit_px = float(params.get('line_pid_integral_limit_px', _LINE_PID_INTEGRAL_LIMIT_PX))
        self._line_lateral_sign = float(params.get('line_lateral_sign', _LINE_LATERAL_SIGN))
        self._max_lateral_step = abs(float(params.get('max_lateral_step', _MAX_LATERAL_STEP)))

        # 偏航 PID
        self._heading_pid_p = float(params.get('heading_pid_p', _HEADING_PID_P))
        self._heading_pid_i = float(params.get('heading_pid_i', _HEADING_PID_I))
        self._heading_pid_d = float(params.get('heading_pid_d', _HEADING_PID_D))
        self._heading_pid_output_limit = float(params.get('heading_pid_output_limit', _HEADING_PID_OUTPUT_LIMIT))
        self._heading_pid_reset_dt = float(params.get('heading_pid_reset_dt', _HEADING_PID_RESET_DT))
        self._heading_integral_limit = float(params.get('heading_integral_limit', _HEADING_INTEGRAL_LIMIT))
        self._line_yaw_sign = float(params.get('line_yaw_sign', _LINE_YAW_SIGN))
        self._max_yaw_step = abs(float(params.get('max_yaw_step', _MAX_YAW_STEP)))

        # 前向运动
        self._forward_step = float(params.get('forward_step', _FORWARD_STEP))
        self._min_forward_step = max(0.0, float(params.get('min_forward_step', _MIN_FORWARD_STEP)))

        # 盲跟
        self._coast_forward_step = float(params.get('coast_forward_step', _COAST_FORWARD_STEP))
        self._coast_lateral_gain = float(params.get('coast_lateral_gain', _COAST_LATERAL_GAIN))

        # 搜索（左右横扫）
        self._search_sweep = float(params.get('search_sweep', _SEARCH_SWEEP))
        self._search_micro_step = float(params.get('search_micro_step', _SEARCH_MICRO_STEP))

        # 标记 class_id
        self._triangle_cid = int(params.get('triangle_class_id', _TRIANGLE_CLASS_ID))
        self._square_cid = int(params.get('square_class_id', _SQUARE_CLASS_ID))

        # 标记触发/抑制区域
        self._mark_suppress_upper_frac = float(params.get('mark_suppress_upper_frac', _MARK_SUPPRESS_UPPER_FRAC))
        self._mark_trigger_lower_frac = float(params.get('mark_trigger_lower_frac', _MARK_TRIGGER_LOWER_FRAC))

        # 三角形动作参数
        self._triangle_xy_adjust_dx = float(params.get('triangle_xy_adjust_dx', _TRIANGLE_XY_ADJUST_DX))
        self._triangle_xy_adjust_dy = float(params.get('triangle_xy_adjust_dy', _TRIANGLE_XY_ADJUST_DY))
        self._triangle_sink_depth = float(params.get('triangle_sink_depth', _TRIANGLE_SINK_DEPTH))
        self._triangle_min_dist = float(params.get('triangle_min_dist', _TRIANGLE_MIN_DIST))

        # 正方形动作参数
        self._square_rotation_step = float(params.get('square_rotation_step', _SQUARE_ROTATION_STEP))
        self._square_rotation_count = int(params.get('square_rotation_count', _SQUARE_ROTATION_COUNT))
        self._square_min_dist = float(params.get('square_min_dist', _SQUARE_MIN_DIST))

        # ── YOLO 丢帧恢复 ──
        self._lost_count = 0
        self._last_valid_line = None

        # ── 搜索状态 ──
        self._step_count = 0

        # ── 三角形/正方形标记抑制 + 任务计数 ──
        self._triangle_approached = False
        self._square_approached = False
        self._triangle_count = 0
        self._square_count = 0
        self._last_mark_x = 0.0
        self._last_mark_y = 0.0

        self._logger.info(
            f'LineFollower created: timeout={self._timeout}s')

    # ── 感知回调 ──────────────────────────────────────────────────────

    def _line_cb(self, camera_name: str, msg: LineState):
        with self._lock:
            self._line_states[camera_name] = (time.monotonic(), msg)

    def _det_cb(self, camera_name: str, msg: DetectionArray):
        with self._lock:
            self._down_detections[camera_name] = (time.monotonic(), msg)

    # ── 感知融合 ──────────────────────────────────────────────────────

    def _latest_line(self):
        """融合左右下视 LineState。

        center_error 使用普通平均；heading_error_deg 是 180° 周期量，
        使用双角度圆周平均，避免 +89° 和 -89° 被错误平均为 0°。
        返回 None 表示当前没有有效的管道检测。
        """
        max_age = self._perception_max_age
        now = time.monotonic()
        with self._lock:
            states = [
                self._line_states[name][1]
                for name in ('down_left', 'down_right')
                if name in self._line_states
                and now - self._line_states[name][0] <= max_age
                and self._line_states[name][1].detected
            ]

        if not states:
            return None
        if len(states) == 1:
            return states[0]

        state = LineState()
        state.detected = True
        state.center_error = sum(
            item.center_error for item in states) / len(states)
        doubled = [math.radians(2.0 * item.heading_error_deg)
                   for item in states]
        mean_x = sum(math.cos(a) for a in doubled)
        mean_y = sum(math.sin(a) for a in doubled)
        state.heading_error_deg = math.degrees(
            math.atan2(mean_y, mean_x) / 2.0)
        state.area_ratio = sum(
            item.area_ratio for item in states) / len(states)
        return state

    def _best_detection(self, class_ids=None):
        """返回置信度最高的 ``(Detection, camera_name)``。

        用于 ``stop_when_marker``：当检测到指定类别时以该点为终点。
        """
        wanted = None if class_ids is None else set(class_ids)
        candidates = []
        max_age = self._perception_max_age
        now = time.monotonic()
        with self._lock:
            arrays = list(self._down_detections.items())
        for camera_name, (received_at, array) in arrays:
            if now - received_at > max_age:
                continue
            for det in array.detections:
                if wanted is None or det.class_id in wanted:
                    candidates.append((det, camera_name))
        if not candidates:
            return None
        return max(candidates, key=lambda item: item[0].confidence)

    # ── 主循环 ────────────────────────────────────────────────────────

    def execute(self) -> bool:
        """搜索 → 跟踪主循环。返回 True=成功，False=超时或停止。

        YOLO 丢帧恢复：连续丢帧 ≤ lost_tolerance 时，用最后有效
        LineState 继续盲跟一小段；超过阈值后才进入搜索模式。
        """
        deadline = time.monotonic() + self._timeout
        stop_when_marker = self._params.get("stop_when_marker", False)
        self._logger.info(
            f'LineFollower start: timeout={self._timeout:.0f}s, '
            f'stop_when_marker={stop_when_marker}, '
            f'lost_tolerance={self._lost_max} frames')

        while time.monotonic() < deadline and not self._stopped:
            line = self._latest_line()
            if line is not None:
                # 有管道 → 正常跟踪
                self._lost_count = 0
                self._last_valid_line = line
                ok = self._follow_step(line)
                if not ok:
                    return False
                # ── 三角形标记处理 ──
                det = self._best_detection([self._triangle_cid])
                if det is not None:
                    bbox_center_y = (det[0].bbox_y1 + det[0].bbox_y2) / 2.0
                    height = float(self._params.get(
                        'image_height',
                        self._node.get_parameter('down_image_height').value))
                    if self._triangle_approached:
                        dist = math.sqrt(
                            (self._node._cmd_x - self._last_mark_x)**2 +
                            (self._node._cmd_y - self._last_mark_y)**2)
                        if (bbox_center_y < height * self._mark_suppress_upper_frac
                                and dist > self._triangle_min_dist):
                            self._triangle_approached = False
                            self._logger.info(
                                'LineFollower: triangle flag reset '
                                f'(in upper 1/{1.0/self._mark_suppress_upper_frac:.0f} '
                                f'and dist > {self._triangle_min_dist}m)')

                    if (not self._triangle_approached
                            and bbox_center_y > height * self._mark_trigger_lower_frac):
                        det = self._best_detection([self._triangle_cid])
                        if det is not None:
                            self._logger.info(
                                f'LineFollower: triangle (class={self._triangle_cid}) '
                                'detected, approaching')
                            # 1. 对准三角形
                            self._node._align_to_class(
                                self._triangle_cid, 'triangle')
                            # 亮红灯 — 识别到三角形
                            self._node.set_light(
                                self._node.LIGHT_RED, 'triangle marker detected')
                            self._logger.info(
                                '🚨 LineFollower: RED LIGHT — triangle marker!')
                            time.sleep(1)
                            # 关灯
                            self._node.light_off()
                            # 2. 前移 + 右移 (对齐后微调) → 下沉 → 上浮
                            self._node._send_action_goal(
                                BasicMotion.Goal.BMOVE,
                                [self._triangle_xy_adjust_dx,
                                 self._triangle_xy_adjust_dy, 0.0, 0.0],
                                'xy', timeout=15.0, quiet=True)
                            self._node._cmd_x += self._triangle_xy_adjust_dx
                            self._node._cmd_y += self._triangle_xy_adjust_dy


                            time.sleep(2)

                            self._node._send_action_goal(
                                BasicMotion.Goal.BMOVE,
                                [0.0, 0.0, self._triangle_sink_depth, 0.0],
                                'z', timeout=6.0, quiet=True)
                            self._node._cmd_z += self._triangle_sink_depth

                            time.sleep(1.0)
                            self._node._send_action_goal(
                                BasicMotion.Goal.BMOVE,
                                [0.0, 0.0, -self._triangle_sink_depth, 0.0],
                                'z', timeout=15, quiet=True)
                            self._node._cmd_z -= self._triangle_sink_depth
                            # 3. 标记已处理
                            self._triangle_approached = True
                            self._triangle_count += 1
                            self._last_mark_x = self._node._cmd_x
                            self._last_mark_y = self._node._cmd_y
                            total = self._triangle_count + self._square_count
                            self._logger.info(
                                f'LineFollower: triangle handled, '
                                f'task #{self._triangle_count} done, '
                                f'total={total}/4')

                # ── 正方形标记处理 ──
                det = self._best_detection([self._square_cid])
                if det is not None:
                    bbox_center_y = (det[0].bbox_y1 + det[0].bbox_y2) / 2.0
                    height = float(self._params.get(
                        'image_height',
                        self._node.get_parameter('down_image_height').value))
                    if self._square_approached:
                        dist = math.sqrt(
                            (self._node._cmd_x - self._last_mark_x)**2 +
                            (self._node._cmd_y - self._last_mark_y)**2)
                        if (bbox_center_y < height * self._mark_suppress_upper_frac
                                and dist > self._triangle_min_dist):
                            self._square_approached = False
                            self._logger.info(
                                'LineFollower: square flag reset '
                                f'(in upper 1/{1.0/self._mark_suppress_upper_frac:.0f} '
                                f'and dist > {self._triangle_min_dist}m)')

                    if (not self._square_approached
                            and bbox_center_y > height * self._mark_trigger_lower_frac):
                        det = self._best_detection([self._square_cid])
                        if det is not None:
                            self._logger.info(
                                f'LineFollower: square (class={self._square_cid}) '
                                'detected, approaching')
                            # 1. 对准正方形
                            self._node._align_to_class(
                                self._square_cid, 'square')
                            # 闪两次绿灯 — 识别到正方形
                            for flash in range(2):
                                self._node.set_light(
                                    self._node.LIGHT_GREEN,
                                    f'square marker — flash #{flash+1}')
                                self._logger.info(
                                    f'🟢 LineFollower: GREEN LIGHT #{flash+1} '
                                    f'— square marker!')
                                time.sleep(2)
                                # 关灯
                                self._node.light_off()
                                time.sleep(2)
                            # 2. 自转 N×M°（BMOVE rz）
                            total_deg = (self._square_rotation_count
                                         * self._square_rotation_step)
                            self._logger.info(
                                f'LineFollower: rotating {total_deg:.0f}° '
                                f'({self._square_rotation_count}×'
                                f'{self._square_rotation_step:.0f}°)')
                            for _ in range(self._square_rotation_count):
                                if self._stopped:
                                    return False
                                self._node._send_action_goal(
                                    BasicMotion.Goal.BMOVE,
                                    [0.0, 0.0, 0.0, self._square_rotation_step],
                                    'rz', timeout=15.0, quiet=True)
                                self._node._cmd_yaw += self._square_rotation_step
                            # 3. 标记已处理
                            self._square_approached = True
                            self._square_count += 1
                            self._last_mark_x = self._node._cmd_x
                            self._last_mark_y = self._node._cmd_y
                            total = self._triangle_count + self._square_count
                            self._logger.info(
                                f'LineFollower: square handled, '
                                f'task #{self._square_count} done, '
                                f'total={total}/4')
            elif self._lost_count < self._lost_max and self._last_valid_line is not None:
                # 短暂丢帧 → 用最后的有效方向盲跟一小步
                self._lost_count += 1
                self._logger.info(
                    f'LineFollower: lost frame #{self._lost_count}/'
                    f'{self._lost_max}, coasting with last heading')
                ok = self._follow_step(self._last_valid_line, coast_mode=True)
                if not ok:
                    return False
            else:
                # 持续丢帧 → 已完成 2 个任务则巡线成功，允许少做2个
                total = self._triangle_count + self._square_count
                if total >= 2:
                    self._logger.info(
                        f'LineFollower: {total} tasks completed, '
                        f'line lost → mission complete')
                    return True
                # 否则进入搜索模式
                self._lost_count = 0
                self._last_valid_line = None
                if not self._search_for_line():
                    self._logger.warn(
                        'LineFollower: line search failed, giving up task')
                    return False

        expired = time.monotonic() >= deadline
        self._logger.info(
            f'LineFollower: {"timeout" if expired else "stopped"}')
        return False

    # ── 搜索阶段 ──────────────────────────────────────────────────────

    def _search_for_line(self) -> bool:
        """左右横扫找线：向左 0.5m → 回中 → 向右 0.5m → 回中，只扫一次。

        非阻塞微步：每步 SET 0.01m + timeout 0.01s，步间检查线是否恢复。
        找到立即返回 True；全程未找到返回 False（放弃巡线任务，回到起点）。
        """
        sweep = self._search_sweep              # 左右扫描幅度 (m)
        micro_step = self._search_micro_step    # 每步 0.01m

        for label, dy_total in (('left', -sweep),
                                ('return', sweep),
                                ('right', sweep),
                                ('center', -sweep)):
            n_steps = max(1, round(abs(dy_total) / micro_step))
            step_dy = dy_total / n_steps
            for _ in range(n_steps):
                if self._stopped:
                    return False
                # 一步机体系横移 → 世界系绝对坐标
                tx, ty, tz, tyaw = _apply_body_delta(
                    self._node._cmd_x, self._node._cmd_y,
                    self._node._cmd_z, self._node._cmd_yaw,
                    0.0, step_dy, 0.0, 0.0)
                self._node._send_action_goal(
                    BasicMotion.Goal.SET,
                    [tx, ty, tz, tyaw], 'xy', timeout=0.01, quiet=True)
                self._node._cmd_x = tx
                self._node._cmd_y = ty
                if self._latest_line() is not None:
                    self._logger.info(
                        f'LineFollower: line recovered during {label} sweep')
                    return True

        self._logger.warn(
            'LineFollower: left-right sweep exhausted, line not found')
        return False

    # ── PID 巡线步 ────────────────────────────────────────────────────

    def _follow_step(self, line: LineState, coast_mode: bool = False) -> bool:
        """基于 LineState 执行一次 PID 闭环巡线。

        控制映射（双通道独立 PID）：
        - center_error → 横向 PID → dy（机体系横移，把 AUV 推回管道中心）
        - heading_error_deg → 偏航 PID → dyaw（旋转对齐管道方向）
        转向较大时自动降低前进步长。

        coast_mode: 丢帧盲跟模式 — 用最后有效数据前进，不更新 I/D 状态，
        前进量减半，dyaw 清零（不做无视觉反馈的旋转）。
        """
        if coast_mode:
            # 盲跟：只用最后有效 center_error 做比例修正，不更新 PID 状态
            dy = _clamp(
                self._line_lateral_sign * line.center_error * self._coast_lateral_gain,
                -self._max_lateral_step, self._max_lateral_step)
            dyaw = 0.0
            forward = self._coast_forward_step

            self._step_count += 1
            self._logger.info(
                f'Line follow #{self._step_count} [coast]: '
                f'fwd={forward:.3f} dy={dy:.3f} dyaw=0 '
                f'center={line.center_error:.3f}')

            success, _ = self._node._send_action_goal(
                BasicMotion.Goal.BMOVE,
                [forward, dy, 0.0, 0.0], 'xy', timeout=5.0,
                quiet=True)
            if success:
                self._node._cmd_x, self._node._cmd_y, \
                self._node._cmd_z, self._node._cmd_yaw = _apply_body_delta(
                    self._node._cmd_x, self._node._cmd_y,
                    self._node._cmd_z, self._node._cmd_yaw,
                    forward, dy, 0.0, 0.0)
            return success

        image_width = float(self._params.get(
            'image_width',
            self._node.get_parameter('down_image_width').value))

        # ── 横向 PID：center_error → dy ──────────────────────────────
        pixel_err = line.center_error * (image_width / 2.0)  # 归一化 → 像素
        now = time.monotonic()

        dy, lat_pid_out = self._pid_step(
            pixel_err, now,
            prev_err_attr='_lat_prev_err',
            integral_attr='_lat_integral',
            last_t_attr='_lat_last_t',
            pid_p=self._line_pid_p,
            pid_i=self._line_pid_i,
            pid_d=self._line_pid_d,
            output_limit=self._line_pid_output_limit,
            reset_dt=self._line_pid_reset_dt,
            integral_limit_px=self._line_pid_integral_limit_px,
        )
        dy = -_clamp(
            self._line_lateral_sign * dy,
            -self._max_lateral_step, self._max_lateral_step)

        # ── 偏航 PID：heading_error_deg → dyaw ────────────────────────
        heading_err = line.heading_error_deg  # 管道长轴与竖直方向的夹角

        dyaw, head_pid_out = self._pid_step(
            heading_err, now,
            prev_err_attr='_head_prev_err',
            integral_attr='_head_integral',
            last_t_attr='_head_last_t',
            pid_p=self._heading_pid_p,
            pid_i=self._heading_pid_i,
            pid_d=self._heading_pid_d,
            output_limit=self._heading_pid_output_limit,
            reset_dt=self._heading_pid_reset_dt,
            integral_limit_px=self._heading_integral_limit,
        )
        dyaw = _clamp(
            self._line_yaw_sign * dyaw,
            -self._max_yaw_step, self._max_yaw_step)

        # ── 前进步长：修正量越大越慢 ──────────────────────────────────
        total_correction = (abs(dy / max(self._max_lateral_step, 0.001))
                            + abs(dyaw / max(self._max_yaw_step, 0.001)))
        speed_ratio = max(0.25, 1.0 - 0.5 * total_correction)
        forward = max(self._min_forward_step, self._forward_step * speed_ratio)

        self._step_count += 1
        self._logger.debug(
            f'Line follow #{self._step_count}: '
            f'fwd={forward:.3f} dy={dy:.3f}(pid={lat_pid_out:.2f}) '
            f'dyaw={dyaw:.2f}°(pid={head_pid_out:.2f}) '
            f'center={line.center_error:.3f} head={line.heading_error_deg:.1f}°')
        if self._step_count % 20 == 1:
            self._logger.info(
                f'Line follow #{self._step_count}: '
                f'fwd={forward:.3f} dy={dy:.3f} dyaw={dyaw:.2f}° '
                f'center={line.center_error:.3f} head={line.heading_error_deg:.1f}°')

        # 发送 BMOVE xyrz（同步前向 + 横向 + 偏航）
        success, _ = self._node._send_action_goal(
            BasicMotion.Goal.BMOVE,
            [forward, dy, 0.0, dyaw], 'xyrz', timeout=8.0,
            quiet=True)
        if success:
            self._node._cmd_x, self._node._cmd_y, \
            self._node._cmd_z, self._node._cmd_yaw = _apply_body_delta(
                self._node._cmd_x, self._node._cmd_y,
                self._node._cmd_z, self._node._cmd_yaw,
                forward, dy, 0.0, dyaw)
        return success

    def _pid_step(self, error: float, now: float,
                  prev_err_attr: str, integral_attr: str, last_t_attr: str,
                  pid_p, pid_i, pid_d, output_limit, reset_dt,
                  integral_limit_px):
        """通用 PID 步进，通过属性名读写状态以支持多通道。

        Returns:
            (raw_output, clamped_pid_output) — 调用方自行限幅应用。
        """
        prev_err = getattr(self, prev_err_attr)
        integral = getattr(self, integral_attr)
        last_t = getattr(self, last_t_attr)

        dt = now - last_t if last_t is not None else 0.0
        reset_dt = float(reset_dt)

        if last_t is None or dt <= 0.0 or dt > reset_dt:
            integral = 0.0
            derivative = 0.0
        else:
            integral += error * dt
            limit = abs(float(integral_limit_px))
            integral = _clamp(integral, -limit, limit)
            if prev_err is not None:
                derivative = (error - prev_err) / dt
            else:
                derivative = 0.0

        setattr(self, prev_err_attr, error)
        setattr(self, integral_attr, integral)
        setattr(self, last_t_attr, now)

        output = (float(pid_p) * error
                  + float(pid_i) * integral
                  + float(pid_d) * derivative)
        pid_max = abs(float(output_limit))
        output = _clamp(output, -pid_max, pid_max)
        return output, output

    # ── 资源清理 ──────────────────────────────────────────────────────

    def destroy(self):
        """销毁所有感知订阅，释放资源。"""
        for sub in self._subs:
            self._node.destroy_subscription(sub)
        self._subs.clear()
        self._logger.info('LineFollower destroyed')
