"""SAUVC 2027 资格赛穿门与掉头返穿任务（独立模块）。

所有可调参数集中在文件顶部并可通过 ``tasks_qualification.json`` / ``tasks.json`` 覆盖。

规则摘要（SAUVC 2027 Rulebook §7 & §8.1）：
- 资格赛门距起始池壁约 10 m，宽 150 cm、深约 100 cm（悬挂于水面 z=0~1.0m），左右两侧带橙色标记；
- 全程不得上浮、不得触碰池底/池壁/门框任意边框；
- 正向完全穿过资格赛门得 1 分 → 完成 180° U 型掉头 → 反向再次完全穿过资格赛门得满分 2 分。

执行流程：
1. 下潜至 ``pass_depth``（默认 0.55 m，距水面 ~0.30 m、距 1.0 m 下横杆 ~0.20 m）；
2. 正向穿门：朝预设门中心推进，若前视双目 HSV 检测到左右双橙柱，则平滑微调横向 Y 对中（带幅度限幅防误检）；
3. 门后 U 型掉头：完全越过门线后原地稳态转向 180°（分两段 90°→180° 避免大角度超调）；
4. 反向穿门：保持 ``pass_depth`` 与 180° 航向反向穿回门前并留足安全余量，同样启用双橙柱横向视觉对中。
"""

from __future__ import annotations

import math
import threading
import time
from typing import TYPE_CHECKING, Optional

import cv2
import numpy as np
from sensor_msgs.msg import Image
from uv_msgs.action import BasicMotion

if TYPE_CHECKING:
    from .task_runner import TaskRunnerNode


# ── 资格赛门几何与航迹默认参数（均可在 JSON 中覆盖）──────────────────────────
_GATE_X = 9.5                   # 资格赛门相对起点的 odom X 坐标 (m)；起始墙 x=0.5m, 门在 x=10.0m
_GATE_Y = 0.0                   # 资格赛门相对起点的 odom Y 坐标 (m)
_PASS_DEPTH = 0.55              # 穿门深度 (m)；门高 0~1.0m，0.55m 既不上浮又不碰下横杆
_FORWARD_YAW = 0.0              # 正向穿门航向 (deg)
_RETURN_YAW = 180.0             # 反向穿门航向 (deg)
_FORWARD_MARGIN = 2.5           # 正向穿门后继续前行余量 (m)，确保船尾完全越过门线
_RETURN_MARGIN = 3.0            # 反向穿门后继续前行余量 (m)，确保船尾完全越回门前
_STEP_DIST = 0.65               # 非阻塞步进前瞻步长 (m)
_STEP_PERIOD = 0.12             # 主循环周期 (s)
_ARRIVE_TOL = 0.25              # 到达门前/门后航点判据容差 (m)
_DEPTH_TIMEOUT = 25.0           # 调深超时 (s)
_TURN_TIMEOUT = 20.0            # 单段转向超时 (s)
_PASS_TIMEOUT = 90.0            # 单趟穿门超时 (s)
_UTURN_SETTLE_S = 0.8           # U 型掉头完成后的稳态等待时长 (s)

# ── 前视橙色双柱视觉对中默认参数 ─────────────────────────────────────────────
_VISUAL_ALIGN_ENABLED = True    # 是否启用前视图像 HSV 橙色双柱横向对中
_IMAGE_MAX_AGE = 1.0            # 图像缓存最大有效时长 (s)
_VISUAL_STOP_DIST = 1.6         # 距门小于此距离 (m) 时停止视觉修正，防止柱子出视野引起抖动
_VISUAL_START_DIST = 8.0        # 距门小于此距离 (m) 才开始启用视觉修正
_VISUAL_Y_GAIN = 0.45           # 归一化像素偏差 -> 横向 Y 修正比例 (m / 半幅宽)
_VISUAL_Y_EMA = 0.25            # 横向修正 EMA 平滑系数
_MAX_LATERAL_CORR = 0.65        # 相对预设 gate_y 允许的最大横向修正幅度 (m)
_ORANGE_H_LOW = 5               # 橙色 HSV H 下界 (OpenCV 0..179)
_ORANGE_H_HIGH = 25             # 橙色 HSV H 上界
_ORANGE_S_MIN = 80              # 橙色 HSV S 下界（放宽以兼容水下吸收导致的饱和度下降）
_ORANGE_V_MIN = 60              # 橙色 HSV V 下界
_MIN_POST_HEIGHT_FRAC = 0.08    # 单根橙柱最小垂直占比
_MIN_GATE_SPAN_FRAC = 0.12      # 左右双橙柱最小水平间距占比
_MAX_GATE_SPAN_FRAC = 0.88      # 左右双橙柱最大水平间距占比


def _wrap_deg(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


def detect_orange_gate_center_norm(
    bgr: np.ndarray,
    *,
    h_low: int = _ORANGE_H_LOW,
    h_high: int = _ORANGE_H_HIGH,
    s_min: int = _ORANGE_S_MIN,
    v_min: int = _ORANGE_V_MIN,
    min_post_h_frac: float = _MIN_POST_HEIGHT_FRAC,
    min_span_frac: float = _MIN_GATE_SPAN_FRAC,
    max_span_frac: float = _MAX_GATE_SPAN_FRAC,
) -> Optional[float]:
    """在单目 BGR 图像中检测资格赛门左右两条橙色立柱，返回门中心相对图心的归一化偏移 [-1, 1]。

    正值表示门中心在画面右侧（机体右侧 / +Y），负值表示在画面左侧（-Y）；未检出双柱返回 None。
    """
    if bgr is None or bgr.size == 0:
        return None
    h, w = bgr.shape[:2]
    if h < 40 or w < 40:
        return None
    # 降采样加速（保持 640px 宽，避免 4cm 细橙柱在 6~8m 远处宽度不足 1px 被过滤）
    scale = min(1.0, 640.0 / float(w))
    small = cv2.resize(bgr, (int(w * scale), int(h * scale))) if scale < 1.0 else bgr
    sh, sw = small.shape[:2]
    hsv = cv2.cvtColor(small, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(
        hsv,
        np.array([h_low, s_min, v_min], dtype=np.uint8),
        np.array([h_high, 255, 255], dtype=np.uint8),
    )
    # 按列统计橙色像素垂直覆盖率，识别明显的竖向柱子区间
    col_frac = (mask > 0).sum(axis=0).astype(np.float32) / float(sh)
    active = col_frac >= min_post_h_frac
    runs: list[tuple[int, int, float]] = []
    start = None
    for x in range(sw):
        if active[x] and start is None:
            start = x
        elif not active[x] and start is not None:
            if x - start >= 1:
                runs.append((start, x - 1, float(col_frac[start:x].sum())))
            start = None
    if start is not None and (sw - start) >= 1:
        runs.append((start, sw - 1, float(col_frac[start:sw].sum())))

    if len(runs) < 2:
        return None

    # 选面积最大的两根且水平间距合理的柱子
    runs.sort(key=lambda r: r[2], reverse=True)
    top = runs[:4]
    best_pair = None
    best_score = -1.0
    for i in range(len(top)):
        for j in range(i + 1, len(top)):
            c1 = 0.5 * (top[i][0] + top[i][1])
            c2 = 0.5 * (top[j][0] + top[j][1])
            span_frac = abs(c2 - c1) / float(sw)
            if min_span_frac <= span_frac <= max_span_frac:
                score = top[i][2] + top[j][2]
                if score > best_score:
                    best_score = score
                    best_pair = (c1, c2)
    if best_pair is None:
        return None
    center_x = 0.5 * (best_pair[0] + best_pair[1])
    return (center_x - 0.5 * sw) / (0.5 * sw)


class QualificationGatePasser:
    """SAUVC 2027 资格赛任务执行器：下潜 -> 正向穿门 -> 180° U 型掉头 -> 反向穿门。"""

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

        # ── 几何与运动参数 ─────────────────────────────────────────────────
        self._gate_x = float(self._params.get('gate_x', _GATE_X))
        self._gate_y = float(self._params.get('gate_y', _GATE_Y))
        self._pass_depth = float(self._params.get('pass_depth', _PASS_DEPTH))
        self._forward_yaw = _wrap_deg(float(self._params.get('forward_yaw', _FORWARD_YAW)))
        self._return_yaw = _wrap_deg(float(self._params.get('return_yaw', _RETURN_YAW)))
        self._forward_margin = max(1.0, float(self._params.get('forward_margin', _FORWARD_MARGIN)))
        self._return_margin = max(1.0, float(self._params.get('return_margin', _RETURN_MARGIN)))
        self._step_dist = max(0.2, float(self._params.get('step_dist', _STEP_DIST)))
        self._step_period = max(0.05, float(self._params.get('step_period', _STEP_PERIOD)))
        self._arrive_tol = max(0.1, float(self._params.get('arrive_tol', _ARRIVE_TOL)))
        self._depth_timeout = float(self._params.get('depth_timeout', _DEPTH_TIMEOUT))
        self._turn_timeout = float(self._params.get('turn_timeout', _TURN_TIMEOUT))
        self._pass_timeout = float(self._params.get('pass_timeout', _PASS_TIMEOUT))
        self._uturn_settle_s = max(0.0, float(self._params.get('uturn_settle_s', _UTURN_SETTLE_S)))

        # ── 前视橙柱视觉对中参数 ───────────────────────────────────────────
        self._visual_enabled = bool(
            self._params.get('visual_align_enabled', _VISUAL_ALIGN_ENABLED)
        )
        self._image_max_age = float(self._params.get('image_max_age', _IMAGE_MAX_AGE))
        self._visual_stop_dist = float(self._params.get('visual_stop_dist', _VISUAL_STOP_DIST))
        self._visual_start_dist = float(self._params.get('visual_start_dist', _VISUAL_START_DIST))
        self._visual_y_gain = float(self._params.get('visual_y_gain', _VISUAL_Y_GAIN))
        self._visual_y_ema = max(0.05, min(1.0, float(self._params.get('visual_y_ema', _VISUAL_Y_EMA))))
        self._max_lat_corr = max(0.0, float(self._params.get('max_lateral_corr', _MAX_LATERAL_CORR)))

        self._lock = threading.Lock()
        self._latest_norm_offset: Optional[tuple[float, float]] = None
        self._subs = []
        if self._visual_enabled:
            sub = node.create_subscription(
                Image,
                '/auv/front_cam/stitched',
                self._front_img_cb,
                5,
            )
            self._subs.append(sub)

        self._logger.info(
            f'QualificationGatePasser created: gate=({self._gate_x:.2f}, {self._gate_y:.2f}), '
            f'z={self._pass_depth:.2f}m, fwd_margin={self._forward_margin:.2f}m, '
            f'ret_margin={self._return_margin:.2f}m, visual={self._visual_enabled}'
        )

    def _front_img_cb(self, msg: Image) -> None:
        if msg.height <= 0 or msg.width <= 0:
            return
        try:
            raw = np.frombuffer(msg.data, dtype=np.uint8)
            arr = raw[: msg.height * msg.step].reshape((msg.height, msg.step))[:, : msg.width * 3]
            stitched = arr.reshape((msg.height, msg.width, 3))
            if (msg.encoding or 'bgr8').lower() == 'rgb8':
                stitched = cv2.cvtColor(stitched, cv2.COLOR_RGB2BGR)
            left_eye = stitched[:, : msg.width // 2]
            norm = detect_orange_gate_center_norm(left_eye)
            if norm is not None:
                with self._lock:
                    self._latest_norm_offset = (self._clock(), float(norm))
        except Exception:  # noqa: BLE001
            pass

    def _is_cancelled(self) -> bool:
        return bool(self._stopped or getattr(self._node, 'stopped', False))

    def _pose_xyzyaw(self) -> tuple[float, float, float, float]:
        pose = getattr(self._node, '_robot_pose', None)
        if pose is not None:
            return float(pose[0]), float(pose[1]), float(pose[2]), float(pose[5])
        return (
            float(self._node._cmd_x),
            float(self._node._cmd_y),
            float(self._node._cmd_z),
            float(self._node._cmd_yaw),
        )

    def _get_visual_offset(self) -> Optional[float]:
        if not self._visual_enabled:
            return None
        now = self._clock()
        with self._lock:
            entry = self._latest_norm_offset
        if entry is None or (now - entry[0]) > self._image_max_age:
            return None
        return entry[1]

    def _traverse_gate(self, target_x: float, yaw_deg: float, label: str) -> bool:
        """沿固定航向 yaw_deg 穿门至 target_x，途中使用前视双橙柱对中微调横向 Y。"""
        rad = math.radians(yaw_deg)
        dir_x = math.cos(rad)  # +1 正向, -1 反向
        # 画面右侧在机体系为 +Y_body，在 odom 下的 Y 方向为 cos(yaw) (+1 正向, -1 反向)
        right_to_odom_y = math.cos(rad)
        target_y = self._gate_y
        deadline = self._clock() + self._pass_timeout
        vis_updates = 0

        self._logger.info(
            f'QualificationGate: [{label}] traversing to x={target_x:.2f}m '
            f'(gate_x={self._gate_x:.2f}m, z={self._pass_depth:.2f}m, yaw={yaw_deg:.1f}°)'
        )

        while self._clock() < deadline and not self._is_cancelled():
            tick = self._clock()
            cur_x, cur_y, _, _ = self._pose_xyzyaw()
            rem_along = (target_x - cur_x) * dir_x
            if rem_along <= self._arrive_tol:
                self._logger.info(
                    f'QualificationGate: [{label}] reached x={cur_x:.2f}m, y={cur_y:.2f}m '
                    f'(visual_updates={vis_updates})'
                )
                return True

            # 距门 [visual_stop_dist, visual_start_dist] 区间内启用双橙柱横向视觉对中
            dist_to_gate = (self._gate_x - cur_x) * dir_x
            if self._visual_stop_dist <= dist_to_gate <= self._visual_start_dist:
                norm_off = self._get_visual_offset()
                if norm_off is not None:
                    desired_y = cur_y + right_to_odom_y * (norm_off * self._visual_y_gain)
                    desired_y = max(
                        self._gate_y - self._max_lat_corr,
                        min(self._gate_y + self._max_lat_corr, desired_y),
                    )
                    target_y = (1.0 - self._visual_y_ema) * target_y + self._visual_y_ema * desired_y
                    vis_updates += 1

            step = min(rem_along, self._step_dist)
            cmd_x = cur_x + dir_x * step
            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [cmd_x, target_y, self._pass_depth, yaw_deg],
                'xyzrz',
                timeout=2.0,
                quiet=True,
                update_only=True,
            )
            if not ok and 'waiting for valid odom' not in str(msg).lower():
                self._logger.error(f'QualificationGate: [{label}] SET failed: {msg}')
                return False
            self._node._cmd_x, self._node._cmd_y = cmd_x, target_y
            self._node._cmd_z, self._node._cmd_yaw = self._pass_depth, yaw_deg

            elapsed = self._clock() - tick
            if elapsed < self._step_period:
                self._sleep(self._step_period - elapsed)

        self._logger.error(f'QualificationGate: [{label}] timed out or cancelled')
        return False

    def execute(self) -> bool:
        set_ind = getattr(self._node, 'set_indicator', None)
        if callable(set_ind):
            set_ind('transit')

        # 1. 下潜至穿门安全深度 (z=0.55m)
        cur_x, cur_y, _, cur_yaw = self._pose_xyzyaw()
        self._logger.info(f'QualificationGate: diving to pass_depth={self._pass_depth:.2f}m')
        ok, msg = self._node._send_action_goal(
            BasicMotion.Goal.SET,
            [cur_x, cur_y, self._pass_depth, self._forward_yaw],
            'zrz',
            timeout=self._depth_timeout,
        )
        if not ok:
            self._logger.error(f'QualificationGate: dive failed: {msg}')
            return False
        self._node._cmd_z = self._pass_depth
        self._node._cmd_yaw = self._forward_yaw

        # 2. 正向穿门（1 分）
        fwd_target_x = self._gate_x + self._forward_margin * math.cos(math.radians(self._forward_yaw))
        if not self._traverse_gate(fwd_target_x, self._forward_yaw, 'FORWARD PASS'):
            return False

        # 3. 门后 180° U 型掉头（分两段 90° -> 180° 避免大角超调上浮）
        if callable(set_ind):
            set_ind('working')
        cur_x, cur_y, _, _ = self._pose_xyzyaw()
        mid_yaw = _wrap_deg(self._forward_yaw + 90.0)
        for step_yaw, seg_label in ((mid_yaw, 'U-turn 1/2'), (self._return_yaw, 'U-turn 2/2')):
            if self._is_cancelled():
                return False
            self._logger.info(
                f'QualificationGate: {seg_label} -> yaw={step_yaw:.1f}° at '
                f'({cur_x:.2f}, {cur_y:.2f}, z={self._pass_depth:.2f}m)'
            )
            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [cur_x, cur_y, self._pass_depth, step_yaw],
                'xyzrz',
                timeout=self._turn_timeout,
            )
            if not ok:
                self._logger.error(f'QualificationGate: {seg_label} failed: {msg}')
                return False
            self._node._cmd_x, self._node._cmd_y = cur_x, cur_y
            self._node._cmd_z, self._node._cmd_yaw = self._pass_depth, step_yaw

        if self._uturn_settle_s > 0.0:
            t_end = self._clock() + self._uturn_settle_s
            while self._clock() < t_end and not self._is_cancelled():
                self._sleep(min(0.1, max(0.01, t_end - self._clock())))

        # 清空正向视觉缓存后再开始反向穿门
        with self._lock:
            self._latest_norm_offset = None

        # 4. 反向穿门（满分 2 分）
        if callable(set_ind):
            set_ind('transit')
        ret_target_x = self._gate_x + self._return_margin * math.cos(math.radians(self._return_yaw))
        if not self._traverse_gate(ret_target_x, self._return_yaw, 'RETURN PASS'):
            return False

        self._node._send_action_goal(
            BasicMotion.Goal.STAY, [0.0, 0.0, 0.0, 0.0], '', timeout=3.0, quiet=True
        )
        self._logger.info('QualificationGate: BOTH FORWARD + RETURN PASSES COMPLETED (2/2 pts)!')
        return True

    def stop(self) -> None:
        self._stopped = True

    def destroy(self) -> None:
        for sub in self._subs:
            try:
                self._node.destroy_subscription(sub)
            except Exception:
                pass
        self._subs.clear()
