"""SAUVC 2027 导航前置子任务 — 躲避橙色障碍杆（Orange Flare）。

对应 SAUVC 2027 规则书 §9.1 Navigation 中的 Orange Flare（位于门前 4–8 m 区域，
触碰即中止尝试）。架构与 WUURC 子任务（``line_follower.py`` / ``arrow_surfacer.py``）
一致：仅在 ``avoid_orange_flare`` 任务执行期间存活，构造函数创建前视检测订阅，
``destroy()`` 释放所有订阅，不对其他任务产生副作用。

执行流程：
1. 边向前看边向前走（保持深度与偏航不动）：若前视检测到橙色障碍杆则暂停前进并
   向左横移（机体系 ``-y``），离开视野后按安全余量继续左移再恢复前进；
2. 实际前向位移到达 ``reset_y_x``（默认 8.0 m，已在 4–8 m 障碍区之后）时，将
   世界系 ``y`` 调整到配置值 ``reset_y``（默认 0.0 m）；
3. 沿 ``y = reset_y`` 继续前进到 ``target_x``（默认 13.0 m），结束本任务。
"""

from __future__ import annotations

import threading
import time
from typing import TYPE_CHECKING

from uv_msgs.action import BasicMotion
from uv_msgs.msg import DetectionArray

from uv_task.line_follower import _apply_body_delta

if TYPE_CHECKING:
    from uv_task.task_runner import TaskRunnerNode


# ==========================================================================
# 默认参数（均可在 tasks.json 的 params 中覆盖）
# ==========================================================================

# ── 感知参数 ───────────────────────────────────────────────────────────────
# 当前 SAUVC 仿真模型（SAUVC_yolo11n_seg.pt / SAUVC_sim52.pt）中 6 对应障碍杆
# （yellow_flag）；新模型训练出独立 orange_flare 类别后直接改 JSON 中的 class_id 即可。
_ORANGE_FLARE_CLASS_ID = 6
_MIN_CONFIDENCE = 0.50
_PERCEPTION_MAX_AGE = 0.60
_FRONT_IMAGE_WIDTH = 1280.0
_FRONT_IMAGE_HEIGHT = 960.0
# 触发避障的图像水平区域 [min_frac, max_frac] 与最小框高占比（0..1）
_AVOID_X_MIN_FRAC = 0.0
_AVOID_X_MAX_FRAC = 1.0
_MIN_BBOX_HEIGHT_FRAC = 0.0
# 触发与解除避障的连续帧计数（默认 1 帧立即避障、连续 3 拍无检测才解除）
_DETECT_CONFIRM_FRAMES = 1
_CLEAR_CONFIRM_FRAMES = 3

# ── 航路与避障运动参数 ─────────────────────────────────────────────────────
_RESET_Y_X = 8.0             # 前进到此 x 坐标时把 y 调整到 reset_y (m)
_RESET_Y = 0.0               # 到达 reset_y_x 后调整的目标 y 值 (m)
_TARGET_X = 13.0             # 本任务最终前进到的 x 坐标 (m)
_FORWARD_STEP = 0.50         # 边走边看时的前向前瞻步进量 (m)
_LATERAL_STEP = 0.40         # 遇到橙色障碍杆时横移步进量 (m)
_AVOID_EXTRA_MARGIN = 0.50   # 障碍杆移出视野后额外继续横移的安全余量 (m，兼容旧参数 avoid_extra_left)
_AVOID_DIR_MODE = 'auto'     # 避障方向模式：'auto'=左见右移/右见左移，'left'=恒左，'right'=恒右
_AVOID_CENTER_DEADBAND = 0.08  # 'auto' 模式下判定“居中”的水平归一化死区半宽（0.5±deadband）
_AVOID_DEFAULT_DIR = 'left'  # 障碍杆居中时采用的默认避障方向：'left' 或 'right'
_MIN_Y = -6.0                # 向左横移的世界系 y 下限安全护栏 (m)
_MAX_Y = 6.0                 # 向右横移的世界系 y 上限安全护栏 (m)
_STEP_PERIOD = 0.10          # 控制循环周期 (s)
_ARRIVE_TOLERANCE = 0.15     # 判定到达里程碑 x / 余量 y 的容差 (m)
_MOVE_TIMEOUT = 60.0         # 单段 WMOVE 超时 (s)
_TASK_TIMEOUT = 180.0        # 任务总超时 (s)


class OrangeFlareAvoider:
    """躲避橙色障碍杆（Orange Flare）并推进至门前搜索区。"""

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

        # ── 感知参数 ───────────────────────────────────────────────────────
        self._flare_cid = int(
            self._params.get('orange_flare_class_id', _ORANGE_FLARE_CLASS_ID)
        )
        self._min_confidence = float(
            self._params.get('min_confidence', _MIN_CONFIDENCE)
        )
        self._perception_max_age = float(
            self._params.get('perception_max_age', _PERCEPTION_MAX_AGE)
        )
        self._front_width = float(
            self._params.get('front_image_width', _FRONT_IMAGE_WIDTH)
        )
        self._front_height = float(
            self._params.get('front_image_height', _FRONT_IMAGE_HEIGHT)
        )
        self._avoid_x_min_frac = float(
            self._params.get('avoid_x_min_frac', _AVOID_X_MIN_FRAC)
        )
        self._avoid_x_max_frac = float(
            self._params.get('avoid_x_max_frac', _AVOID_X_MAX_FRAC)
        )
        self._min_bbox_height_frac = float(
            self._params.get('min_bbox_height_frac', _MIN_BBOX_HEIGHT_FRAC)
        )
        self._detect_confirm = max(
            1, int(self._params.get('detect_confirm_frames', _DETECT_CONFIRM_FRAMES))
        )
        self._clear_confirm = max(
            1, int(self._params.get('clear_confirm_frames', _CLEAR_CONFIRM_FRAMES))
        )

        # ── 运动参数 ───────────────────────────────────────────────────────
        self._reset_y_x = float(self._params.get('reset_y_x', _RESET_Y_X))
        self._reset_y = float(self._params.get('reset_y', _RESET_Y))
        self._target_x = float(self._params.get('target_x', _TARGET_X))
        self._forward_step = max(
            0.05, float(self._params.get('forward_step', _FORWARD_STEP))
        )
        self._lateral_step = max(
            0.05, float(self._params.get('lateral_step', _LATERAL_STEP))
        )
        self._avoid_extra_margin = max(
            0.0,
            float(
                self._params.get(
                    'avoid_extra_margin',
                    self._params.get('avoid_extra_left', _AVOID_EXTRA_MARGIN),
                )
            ),
        )
        raw_mode = str(self._params.get('avoid_dir_mode', _AVOID_DIR_MODE)).strip().lower()
        self._avoid_dir_mode = raw_mode if raw_mode in ('auto', 'left', 'right') else 'auto'
        self._avoid_center_deadband = max(
            0.0, min(0.45, float(self._params.get('avoid_center_deadband', _AVOID_CENTER_DEADBAND)))
        )
        raw_def = str(self._params.get('avoid_default_dir', _AVOID_DEFAULT_DIR)).strip().lower()
        self._avoid_default_sign = 1.0 if raw_def == 'right' else -1.0
        self._min_y = float(self._params.get('min_y', _MIN_Y))
        self._max_y = float(self._params.get('max_y', _MAX_Y))
        self._step_period = max(
            0.01, float(self._params.get('step_period', _STEP_PERIOD))
        )
        self._arrive_tol = max(
            0.02, float(self._params.get('arrive_tolerance', _ARRIVE_TOLERANCE))
        )
        self._move_timeout = float(
            self._params.get('move_timeout', _MOVE_TIMEOUT)
        )
        self._timeout = float(self._params.get('timeout', _TASK_TIMEOUT))

        # ── 感知订阅（前视双目）────────────────────────────────────────────
        self._lock = threading.RLock()
        self._front_detections = {}   # camera_name -> (monotonic, DetectionArray)
        self._subs = []
        for cam in ('front_left', 'front_right'):
            self._subs.append(node.create_subscription(
                DetectionArray,
                f'/perception/detection/{cam}',
                lambda msg, c=cam: self._det_cb(c, msg),
                10,
            ))

        self._logger.info(
            f'OrangeFlareAvoider created: class_id={self._flare_cid}, '
            f'reset_y_x={self._reset_y_x:.2f}m -> reset_y={self._reset_y:.2f}m, '
            f'target_x={self._target_x:.2f}m'
        )

    # ── 感知回调与判定 ─────────────────────────────────────────────────────

    def _det_cb(self, camera_name: str, msg: DetectionArray) -> None:
        with self._lock:
            self._front_detections[camera_name] = (self._clock(), msg)

    def _is_cancelled(self) -> bool:
        return bool(self._stopped or getattr(self._node, 'stopped', False))

    def _current_xy(self) -> tuple[float, float]:
        """返回当前 odom (x, y)：优先用 PoseInfo，缺失时回退到 _cmd_x/_cmd_y。"""
        pose = getattr(self._node, '_robot_pose', None)
        if pose is not None and len(pose) >= 2:
            return float(pose[0]), float(pose[1])
        return float(self._node._cmd_x), float(self._node._cmd_y)

    def _detect_orange_flare(self):
        """检查前视双目当前是否检测到符合条件的橙色障碍杆。"""
        now = self._clock()
        candidates = []
        with self._lock:
            entries = list(self._front_detections.items())

        for camera_name, (received_at, array) in entries:
            if now - received_at > self._perception_max_age:
                continue
            for det in array.detections:
                if det.class_id != self._flare_cid:
                    continue
                if det.confidence < self._min_confidence:
                    continue
                if self._front_width > 0:
                    x_frac = float(det.pixel_x) / self._front_width
                    if not (self._avoid_x_min_frac <= x_frac <= self._avoid_x_max_frac):
                        continue
                if self._front_height > 0 and self._min_bbox_height_frac > 0:
                    h_frac = abs(float(det.bbox_y2) - float(det.bbox_y1)) / self._front_height
                    if h_frac < self._min_bbox_height_frac:
                        continue
                candidates.append((det, camera_name))

        if not candidates:
            return None
        return max(candidates, key=lambda item: item[0].confidence)

    def _choose_avoid_sign(self, det) -> float:
        """返回机体系横移方向符号：-1.0=向左(-y)，+1.0=向右(+y)。"""
        if self._avoid_dir_mode == 'left':
            return -1.0
        if self._avoid_dir_mode == 'right':
            return 1.0
        if self._front_width > 0.0:
            x_frac = float(det.pixel_x) / self._front_width
            if x_frac < 0.5 - self._avoid_center_deadband:
                return 1.0   # 障碍偏左 -> 向右避障
            if x_frac > 0.5 + self._avoid_center_deadband:
                return -1.0  # 障碍偏右 -> 向左避障
        return self._avoid_default_sign

    # ── 主执行流程 ─────────────────────────────────────────────────────────

    def execute(self) -> bool:
        """阶段 1 边看边走避开橙杆 → 阶段 2 8 m 处归位 y → 阶段 3 走到 13 m。"""
        deadline = self._clock() + self._timeout
        fixed_z = float(self._node._cmd_z)
        fixed_yaw = float(self._node._cmd_yaw)

        # ── 阶段 1：前进至 reset_y_x，期间遇橙色障碍杆向左横移 ────────────
        if not self._advance_avoiding_flare(fixed_z, fixed_yaw, deadline):
            return False

        if self._is_cancelled() or self._clock() >= deadline:
            return False

        # ── 阶段 2：到达 reset_y_x 后将 y 调整至 reset_y ──────────────────
        rem = max(1.0, min(self._move_timeout, deadline - self._clock()))
        self._logger.info(
            f'OrangeFlareAvoider: reached x={self._reset_y_x:.2f}m, '
            f'adjusting y -> {self._reset_y:.2f}m'
        )
        ok, msg = self._node._send_action_goal(
            BasicMotion.Goal.WMOVE,
            [self._reset_y_x, self._reset_y, fixed_z, fixed_yaw],
            'xy',
            timeout=rem,
        )
        if not ok:
            self._logger.error(f'OrangeFlareAvoider: adjust y failed: {msg}')
            return False
        self._node._cmd_x = self._reset_y_x
        self._node._cmd_y = self._reset_y

        if self._is_cancelled() or self._clock() >= deadline:
            return False

        # ── 阶段 3：沿 y = reset_y 前进至 target_x ────────────────────────
        if abs(self._target_x - self._reset_y_x) > 1e-3:
            rem = max(1.0, min(self._move_timeout, deadline - self._clock()))
            self._logger.info(
                f'OrangeFlareAvoider: moving forward x -> {self._target_x:.2f}m '
                f'(y={self._reset_y:.2f}m)'
            )
            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.WMOVE,
                [self._target_x, self._reset_y, fixed_z, fixed_yaw],
                'xy',
                timeout=rem,
            )
            if not ok:
                self._logger.error(f'OrangeFlareAvoider: move to target_x failed: {msg}')
                return False
            self._node._cmd_x = self._target_x
            self._node._cmd_y = self._reset_y

        self._logger.info(
            f'OrangeFlareAvoider: complete at '
            f'({self._node._cmd_x:.2f}, {self._node._cmd_y:.2f}, '
            f'{fixed_z:.2f}, yaw={fixed_yaw:.1f}°)'
        )
        return True

    def _advance_avoiding_flare(
        self, fixed_z: float, fixed_yaw: float, deadline: float
    ) -> bool:
        """阶段 1：非阻塞步进前进至 reset_y_x，检测到橙色障碍杆即向左横移。"""
        cur_x, cur_y = self._current_xy()
        hold_x = cur_x
        hold_y = cur_y
        avoiding = False
        avoid_sign = self._avoid_default_sign
        detect_streak = 0
        clear_streak = 0
        extra_target_y = None
        extra_sign = self._avoid_default_sign

        self._logger.info(
            f'OrangeFlareAvoider: phase 1 start at ({cur_x:.2f}, {cur_y:.2f}), '
            f'advancing to x={self._reset_y_x:.2f}m '
            f'(dir_mode={self._avoid_dir_mode}, extra_margin={self._avoid_extra_margin:.2f}m)'
        )
        set_ind = getattr(self._node, 'set_indicator', None)
        if callable(set_ind):
            set_ind('transit')

        consecutive_set_failures = 0
        while self._clock() < deadline and not self._is_cancelled():
            tick = self._clock()
            cur_x, cur_y = self._current_xy()

            if cur_x >= self._reset_y_x - self._arrive_tol:
                self._logger.info(
                    f'OrangeFlareAvoider: phase 1 reached x={cur_x:.2f}m '
                    f'(target {self._reset_y_x:.2f}m)'
                )
                return True

            flare = self._detect_orange_flare()
            if flare is not None:
                detect_streak += 1
                clear_streak = 0
                if detect_streak >= self._detect_confirm:
                    if not avoiding:
                        hold_x = cur_x
                        avoid_sign = self._choose_avoid_sign(flare[0])
                        side_word = 'right' if avoid_sign > 0 else 'left'
                        self._logger.info(
                            f'OrangeFlareAvoider: orange flare detected on '
                            f'{flare[1]} (conf={flare[0].confidence:.2f}, '
                            f'px={flare[0].pixel_x:.0f}), '
                            f'strafing {side_word} at x={hold_x:.2f}m'
                        )
                        ind_det = getattr(self._node, 'indicate_detect', None)
                        if callable(ind_det):
                            ind_det()
                    avoiding = True
                    extra_target_y = None
            else:
                detect_streak = 0
                if avoiding:
                    clear_streak += 1
                    if clear_streak >= self._clear_confirm:
                        avoiding = False
                        clear_streak = 0
                        extra_sign = avoid_sign
                        if self._avoid_extra_margin > 0.0:
                            raw_y = cur_y + extra_sign * self._avoid_extra_margin
                            extra_target_y = max(self._min_y, min(self._max_y, raw_y))
                            hold_y = extra_target_y
                        else:
                            hold_y = cur_y
                        self._logger.info(
                            f'OrangeFlareAvoider: orange flare cleared, '
                            f'holding y={hold_y:.2f}m'
                        )

            if avoiding:
                # 按锁定方向横移（-1=向左/-y，+1=向右/+y），保持当前 x 不前冲
                tx, ty, _, _ = _apply_body_delta(
                    hold_x, cur_y, fixed_z, fixed_yaw,
                    0.0, avoid_sign * self._lateral_step, 0.0, 0.0,
                )
                ty = max(self._min_y, min(self._max_y, ty))
                hold_y = ty
            elif extra_target_y is not None:
                reached = (
                    cur_y <= extra_target_y + self._arrive_tol
                    if extra_sign < 0
                    else cur_y >= extra_target_y - self._arrive_tol
                )
                if reached:
                    hold_y = extra_target_y
                    extra_target_y = None
                    tx = min(self._reset_y_x, cur_x + self._forward_step)
                    ty = hold_y
                else:
                    tx = hold_x
                    if extra_sign < 0:
                        ty = max(extra_target_y, cur_y - self._lateral_step)
                    else:
                        ty = min(extra_target_y, cur_y + self._lateral_step)
            else:
                tx = min(self._reset_y_x, cur_x + self._forward_step)
                ty = hold_y

            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [tx, ty, fixed_z, fixed_yaw],
                'xy',
                timeout=2.0,
                quiet=True,
                update_only=True,
            )
            if not ok:
                consecutive_set_failures += 1
                is_transient = 'waiting for valid odom' in str(msg).lower()
                if is_transient and consecutive_set_failures <= 5 and not self._is_cancelled():
                    self._logger.warn(
                        f'OrangeFlareAvoider: transient SET failure '
                        f'({consecutive_set_failures}/5): {msg}, retrying')
                    self._sleep(self._step_period)
                    continue
                self._logger.error(f'OrangeFlareAvoider: SET update failed: {msg}')
                return False
            consecutive_set_failures = 0
            self._node._cmd_x = tx
            self._node._cmd_y = ty

            elapsed = self._clock() - tick
            if elapsed < self._step_period:
                self._sleep(self._step_period - elapsed)

        self._logger.warn(
            f'OrangeFlareAvoider: phase 1 {"stopped" if self._is_cancelled() else "timeout"}'
        )
        return False

    # ── 资源清理 ───────────────────────────────────────────────────────────

    def destroy(self) -> None:
        """销毁前视检测订阅，释放资源。"""
        for sub in self._subs:
            self._node.destroy_subscription(sub)
        self._subs.clear()
        self._logger.info('OrangeFlareAvoider destroyed')
