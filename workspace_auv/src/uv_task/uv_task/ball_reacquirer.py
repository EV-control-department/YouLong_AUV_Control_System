"""SAUVC 2027 扔球后重捕获（Target Reacquisition, §9.3）—— 简单对准版。

流程说明：
1. 从任务黑板 ``mission_state['dropped_drum_odom']`` 读取此前 ``drop_beacon`` 投球
   的目标桶坐标（若缺失，依次回退至 ``/perception/objects`` 最优桶定位 → ``tasks.json``
   预设 ``fallback_target_x/y``）。
   - 任务顺序置于 3 个 ``bump_flare`` 之后、``surface_in_square`` 之前，自然满足
     SAUVC 2027 Rule 9.3「必须整机离开 8 m × 2 m 绿色目标区后再返回拾取」。
2. 复用 ``FieldNavigator``（调和势场避障，忽略桶与门柱类别）在 DVL 安全深度
   （默认 0.85 m）飞回投球桶上方。
3. 切至下视对准深度（默认 0.70 m），调用 ``_align_to_class`` 做双目下视对准；
   若暂失锁且启用 ``down_search_enabled``，执行小半径兜底搜桶；仍未收敛则保留
   黑板记忆坐标 ``dropped_drum_odom``。
4. 按 CAD 机械臂永磁铁展开偏置（``sauv2026_robot_auv_id20261224.scn``）做精确
   ``SET 'xyzrz'`` 平移，使 ``ArmMagnet`` 对准桶/球正上方：
   - 展开角 ``ArmLink3Joint = -1.45 rad`` 时 ``ArmMagnet`` 在机体系 FRD 坐标约为
     ``(-0.0955, +0.0889, +0.3340)``，故机体相对目标偏置为
     ``(+0.0955, -0.0889)``。
5. 可选驱动第二路舵机 ``servo_id=2``（``/zit6/cmd/servo`` → MotionController ``0x04``）。
   当前版本默认 ``actuate_servo=False``（仅对准、不动臂），待实机标定 ``servo2``
   机械限位与正负方向后再打开。
6. 更新任务黑板 ``mission_state['ball_reacquired']`` 与 ``reacquire_aligned``。

【后续高尔夫球（golf_ball）YOLO 视觉伺服闭环设计思路（当前数据集/权重未含球类，暂以日志占位）】
1. 提前标定：标定好机械臂展开后永磁铁在机体系下的三维位姿，以及对应下视图像坐标系中的目标捕获像素区域（ROI）。
2. YOLO 识球 + 双目粗对准：由 YOLO 检测桶内高尔夫球，双目三角化估计球的三维坐标后直接航行对准过去。
3. 视觉伺服微调（Visual Servoing）：闭环微调水平 X 和 Y，把球稳稳引入下视图像中标定好的目标捕获像素区域内。
4. 双重收敛判据：同时满足「空间/像素距离进入阈值」且「连续稳定保持时长达标」后，才展开机械臂贴近吸附。
5. 缓慢上浮 + 缓慢收臂：吸住后先缓慢上浮一小段脱离桶底，再缓慢收起机械臂，防止惯性或水流把球甩脱。
6. 拾取后视觉复检闭环：收臂后下视相机再次观察桶内是否还能看到球——
   - 看不到球：确认已拾取离开；
   - 仍能看到球：判定漏抓/脱落，再来一次（重复步骤 2~6，直至成功或达重试上限）。
"""

from __future__ import annotations

import math
import time
from typing import TYPE_CHECKING

from uv_msgs.action import BasicMotion
from uv_task.field_navigator import FieldNavigator

if TYPE_CHECKING:
    from .task_runner import TaskRunnerNode


# ── 默认可调参数（均可在 tasks.json params 中覆盖）────────────────────────────
_TRANSIT_DEPTH = 0.85             # 返航巡航深度 (odom m, DVL 安全区)
_ALIGN_DEPTH = 0.70               # 下视双目对准深度 (odom m)
_HOVER_DEPTH = 0.95               # 对准完成后的悬停深度 (odom m)
_ALIGN_CLASS_ID = -1              # <0 时按 mission_state['dropped_drum_color'] 自动选择（默认 0 蓝桶）
_FALLBACK_CLASS_ID = 4            # 备选桶类别 ID（4=red_drump）
_FALLBACK_TARGET_X = None         # 黑板与感知均缺失时的兜底 odom X (m)
_FALLBACK_TARGET_Y = None         # 黑板与感知均缺失时的兜底 odom Y (m)
_TARGET_MIN_QUALITY = 0.25        # 回退使用 /perception/objects 时的最小定位质量
_ARRIVE_TOL_M = 0.45              # 返航到达容差 (m)
_TRANSIT_TIMEOUT_S = 180.0        # 返航导航超时 (s)
_USE_FIELD_NAV = True             # 是否复用 FieldNavigator 调和势场避障返航
_FIELD_STEP_DIST_M = 2.4          # FieldNavigator 前瞻步长 (m)
_FIELD_ROBOT_RADIUS_M = 0.50      # FieldNavigator 膨胀半径 (m)
_FIELD_ADAPTIVE_INFLATION = True  # 是否启用定位不确定度自适应膨胀
_FIELD_K_SIGMA = 1.6              # 自适应膨胀系数
_FIELD_MAX_EXTRA_INFLATE_M = 0.85 # 自适应膨胀上限 (m)
_FIELD_MIN_OBSTACLE_QUALITY = 0.15
_FIELD_OBSTACLE_MAX_AGE_S = 12.0
_FIELD_STALL_TIMEOUT_S = 6.0
_ALIGN_OFFSET_X = 0.0955          # ArmMagnet 展开态相对目标的机体系 X 偏置 (m)
_ALIGN_OFFSET_Y = -0.0889         # ArmMagnet 展开态相对目标的机体系 Y 偏置 (m)
_DOWN_SEARCH_ENABLED = True       # 下视失锁时是否小半径搜桶
_DOWN_SEARCH_RADIUS = 1.5         # 兜底搜桶半径 (m)
_DOWN_SEARCH_STEP = 0.75          # 兜底搜桶步长 (m)
_DOWN_SEARCH_DEPTH = 0.50         # 兜底搜桶深度 (odom m)
_DOWN_SEARCH_MIN_HITS = 2         # 兜底搜桶最小命中帧数
_DOWN_SEARCH_TIMEOUT_S = 40.0     # 兜底搜桶超时 (s)
_DOWN_SEARCH_ARRIVE_TOL_M = 0.35  # 兜底搜桶航点容差 (m)
_DOWN_SEARCH_HOLD_S = 0.0         # 兜底搜桶航点悬停时长 (s)
_PRE_ALIGN_SETTLE_S = 0.8         # 返航到达蓝桶上方后先原地刹停稳态时长 (s)，防止惯性滑过丢桶
_HOLD_AFTER_ALIGN_S = 2.0         # 对准后原地悬停稳定时长 (s)
_ACTUATE_SERVO = False            # 默认仅对准不驱动舵机；实机标定 servo2 后可置 true
_SERVO_ID = 2                     # MCU ZitServo.servo_id=2 -> MotionController 0x04
_SERVO_DEPLOY_ANGLE_RAD = -1.45   # 展开角 (rad)，对应 Stonefish ArmLink3Joint 展开位
_SERVO_STOW_ANGLE_RAD = 0.0       # 收回角 (rad)
_SERVO_RESET_DELAY_S = 0.0        # >0 时在展开后延时自动收回 (s)


def _wrap_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def _resolve_drum_class_id(color: str | None, fallback: int = 0) -> int:
    if not color:
        return int(fallback)
    c = str(color).strip().lower()
    if c == 'blue':
        return 0
    if c == 'red':
        return 4
    if c.startswith('cid_'):
        try:
            return int(c[4:])
        except ValueError:
            pass
    return int(fallback)


class BallReacquirer:
    """SAUVC 2027 扔球后重捕获任务（简单对准 + 可选 servo2 接口）。"""

    def __init__(self, node: TaskRunnerNode, params: dict | None = None):
        self._node = node
        self._logger = node.get_logger()
        self._p = dict(params or {})

        self._transit_depth = float(self._p.get('transit_depth', _TRANSIT_DEPTH))
        self._align_depth = float(self._p.get('align_depth', _ALIGN_DEPTH))
        raw_hover = self._p.get('hover_depth', _HOVER_DEPTH)
        self._hover_depth = float(raw_hover) if raw_hover is not None else None
        self._align_cid_override = int(self._p.get('align_class_id', _ALIGN_CLASS_ID))
        self._fallback_cid = int(self._p.get('fallback_class_id', _FALLBACK_CLASS_ID))
        self._fallback_x = self._p.get('fallback_target_x', _FALLBACK_TARGET_X)
        self._fallback_y = self._p.get('fallback_target_y', _FALLBACK_TARGET_Y)
        self._target_min_quality = float(self._p.get('target_min_quality', _TARGET_MIN_QUALITY))
        self._arrive_tol_m = max(0.15, float(self._p.get('arrive_tol_m', _ARRIVE_TOL_M)))
        self._transit_timeout_s = max(10.0, float(self._p.get('transit_timeout_s', _TRANSIT_TIMEOUT_S)))

        self._use_field_nav = bool(self._p.get('use_field_nav', _USE_FIELD_NAV))
        self._field_step_dist_m = float(self._p.get('field_step_dist_m', _FIELD_STEP_DIST_M))
        self._field_robot_radius_m = float(self._p.get('field_robot_radius_m', _FIELD_ROBOT_RADIUS_M))
        self._field_adaptive_inflation = bool(
            self._p.get('field_adaptive_inflation', _FIELD_ADAPTIVE_INFLATION)
        )
        self._field_k_sigma = float(self._p.get('field_k_sigma', _FIELD_K_SIGMA))
        self._field_max_extra_inflate_m = float(
            self._p.get('field_max_extra_inflate_m', _FIELD_MAX_EXTRA_INFLATE_M)
        )
        self._field_min_obstacle_quality = float(
            self._p.get('field_min_obstacle_quality', _FIELD_MIN_OBSTACLE_QUALITY)
        )
        self._field_obstacle_max_age_s = float(
            self._p.get('field_obstacle_max_age_s', _FIELD_OBSTACLE_MAX_AGE_S)
        )
        self._field_stall_timeout_s = float(
            self._p.get('field_stall_timeout_s', _FIELD_STALL_TIMEOUT_S)
        )

        self._align_offset_x = float(self._p.get('align_offset_x', _ALIGN_OFFSET_X))
        self._align_offset_y = float(self._p.get('align_offset_y', _ALIGN_OFFSET_Y))

        self._down_search_enabled = bool(self._p.get('down_search_enabled', _DOWN_SEARCH_ENABLED))
        self._down_search_radius = float(self._p.get('down_search_radius', _DOWN_SEARCH_RADIUS))
        self._down_search_step = float(self._p.get('down_search_step', _DOWN_SEARCH_STEP))
        self._down_search_depth = self._p.get('down_search_depth', _DOWN_SEARCH_DEPTH)
        self._down_search_min_hits = int(self._p.get('down_search_min_hits', _DOWN_SEARCH_MIN_HITS))
        self._down_search_timeout_s = float(
            self._p.get('down_search_timeout', _DOWN_SEARCH_TIMEOUT_S)
        )
        self._down_search_arrive_tol = float(
            self._p.get('down_search_arrive_tol', _DOWN_SEARCH_ARRIVE_TOL_M)
        )
        self._down_search_hold_s = float(
            self._p.get('down_search_hold_s', _DOWN_SEARCH_HOLD_S)
        )
        self._pre_align_settle_s = max(
            0.0, float(self._p.get('pre_align_settle_s', _PRE_ALIGN_SETTLE_S))
        )
        self._hold_after_align_s = max(0.0, float(self._p.get('hold_after_align_s', _HOLD_AFTER_ALIGN_S)))

        self._actuate_servo = bool(self._p.get('actuate_servo', _ACTUATE_SERVO))
        self._servo_id = int(self._p.get('servo_id', _SERVO_ID))
        self._servo_deploy_angle = float(self._p.get('servo_deploy_angle_rad', _SERVO_DEPLOY_ANGLE_RAD))
        self._servo_stow_angle = float(self._p.get('servo_stow_angle_rad', _SERVO_STOW_ANGLE_RAD))
        self._servo_reset_delay_s = max(0.0, float(self._p.get('servo_reset_delay_s', _SERVO_RESET_DELAY_S)))

    def _is_cancelled(self) -> bool:
        return bool(getattr(self._node, 'stopped', False))

    def _resolve_target(self) -> tuple[float, float, int, str] | None:
        state_lock = getattr(self._node, '_mission_state_lock', None)
        if state_lock is not None:
            with state_lock:
                state = dict(getattr(self._node, 'mission_state', {}) or {})
        else:
            state = dict(getattr(self._node, 'mission_state', {}) or {})

        if self._align_cid_override >= 0:
            cid = self._align_cid_override
        else:
            cid = _resolve_drum_class_id(state.get('dropped_drum_color'), fallback=0)

        # 优先使用舵机开仓瞬间反算的真实落球坐标 dropped_ball_odom，其次退回 dropped_drum_odom
        ball_xy = state.get('dropped_ball_odom')
        if isinstance(ball_xy, (list, tuple)) and len(ball_xy) >= 2:
            bx, by = float(ball_xy[0]), float(ball_xy[1])
            if math.isfinite(bx) and math.isfinite(by):
                return (bx, by, cid, 'mission_state_ball')

        odom_xy = state.get('dropped_drum_odom')
        if isinstance(odom_xy, (list, tuple)) and len(odom_xy) >= 2:
            tx, ty = float(odom_xy[0]), float(odom_xy[1])
            if math.isfinite(tx) and math.isfinite(ty):
                return (tx, ty, cid, 'mission_state')

        tracked = self._node._best_tracked_object_odom(
            cid, min_quality=self._target_min_quality, max_age_s=120.0
        )
        if tracked is not None:
            return (float(tracked[0]), float(tracked[1]), cid, f'perception_cid_{cid}')

        if self._fallback_cid >= 0 and self._fallback_cid != cid:
            fb_tracked = self._node._best_tracked_object_odom(
                self._fallback_cid, min_quality=self._target_min_quality, max_age_s=120.0
            )
            if fb_tracked is not None:
                return (
                    float(fb_tracked[0]),
                    float(fb_tracked[1]),
                    self._fallback_cid,
                    f'perception_fallback_cid_{self._fallback_cid}',
                )

        if self._fallback_x is not None and self._fallback_y is not None:
            return (float(self._fallback_x), float(self._fallback_y), cid, 'preset_fallback')

        return None

    def _navigate_to_drum(self, tx: float, ty: float) -> bool:
        if self._use_field_nav:
            nav_params = {
                'target_x': tx,
                'target_y': ty,
                'target_z': self._transit_depth,
                'arrive_tol_m': self._arrive_tol_m,
                'timeout_s': self._transit_timeout_s,
                'yaw_mode': 'tangent',
                'step_dist_m': self._field_step_dist_m,
                'robot_radius_m': self._field_robot_radius_m,
                'adaptive_inflation': self._field_adaptive_inflation,
                'k_sigma': self._field_k_sigma,
                'max_extra_inflate_m': self._field_max_extra_inflate_m,
                'min_obstacle_quality': self._field_min_obstacle_quality,
                'obstacle_max_age_s': self._field_obstacle_max_age_s,
                'stall_timeout_s': self._field_stall_timeout_s,
                'ignore_class_ids': [0, 4, 2, 3],
            }
            nav = FieldNavigator(self._node, nav_params)
            try:
                return bool(nav.execute())
            finally:
                nav.destroy()

        cur = getattr(self._node, '_robot_pose', None)
        cx = float(cur[0]) if cur is not None else float(self._node._cmd_x)
        cy = float(cur[1]) if cur is not None else float(self._node._cmd_y)
        yaw = _wrap_deg(math.degrees(math.atan2(ty - cy, tx - cx)))
        ok, msg = self._node._send_action_goal(
            BasicMotion.Goal.WTRAVEL,
            [tx, ty, self._transit_depth, yaw],
            'xyzrz',
            timeout=self._transit_timeout_s,
        )
        if ok:
            self._node._cmd_x, self._node._cmd_y = tx, ty
            self._node._cmd_z, self._node._cmd_yaw = self._transit_depth, yaw
        else:
            self._logger.warn(f'reacquire_ball: WTRAVEL failed: {msg}')
        return bool(ok)

    def _sleep_interruptible(self, duration_s: float) -> None:
        end_t = time.monotonic() + max(0.0, duration_s)
        while time.monotonic() < end_t and not self._is_cancelled():
            time.sleep(min(0.1, max(0.01, end_t - time.monotonic())))

    def execute(self) -> bool:
        resolved = self._resolve_target()
        if resolved is None:
            self._logger.warn(
                'reacquire_ball: no dropped_drum_odom, tracked drum, or fallback preset available'
            )
            return False

        tx, ty, align_cid, source = resolved
        self._logger.info(
            f'🧲 reacquire_ball: returning to odom=({tx:.2f}, {ty:.2f}) '
            f'cid={align_cid} source={source} z={self._transit_depth:.2f}m '
            f'(actuate_servo={self._actuate_servo})'
        )

        # 1. 返航飞回投球桶上方
        if not self._navigate_to_drum(tx, ty):
            if self._is_cancelled():
                return False
            self._logger.warn(
                'reacquire_ball: transit did not cleanly converge, continuing with best effort align'
            )

        if self._is_cancelled():
            return False

        # 2. 原地 STAY 瞬时刹停 + 仅切深度至下视对准深度（省掉 SET xyz 容差边缘干等 25s）
        self._node._send_action_goal(
            BasicMotion.Goal.STAY, [0.0, 0.0, 0.0, 0.0], '', timeout=2.0, quiet=True
        )
        cur = getattr(self._node, '_robot_pose', None)
        cx = float(cur[0]) if cur is not None else float(self._node._cmd_x)
        cy = float(cur[1]) if cur is not None else float(self._node._cmd_y)
        self._node._cmd_x, self._node._cmd_y = cx, cy
        if abs(self._align_depth - self._node._cmd_z) > 0.03:
            try:
                ok_z, msg_z = self._node._send_action_goal(
                    BasicMotion.Goal.SET,
                    [cx, cy, self._align_depth, self._node._cmd_yaw],
                    'z',
                    timeout=14.0,
                    tolerance=(0.45, 0.45, 0.12, 15.0),
                )
            except TypeError:
                ok_z, msg_z = self._node._send_action_goal(
                    BasicMotion.Goal.SET,
                    [cx, cy, self._align_depth, self._node._cmd_yaw],
                    'z',
                    timeout=14.0,
                )
            if ok_z:
                self._node._cmd_z = self._align_depth
            else:
                self._logger.warn(f'reacquire_ball: align_depth SET failed: {msg_z}')
        if self._pre_align_settle_s > 0.0 and not self._is_cancelled():
            self._sleep_interruptible(self._pre_align_settle_s)

        # 3. 下视双目对准（失锁时可选小半径兜底搜桶）
        aligned = self._node._align_to_class(align_cid, f'reacquire drum (cid={align_cid})')
        if not aligned and self._down_search_enabled and not self._is_cancelled():
            self._logger.warn(
                f'reacquire_ball: downward align failed -> fallback search '
                f'(radius={self._down_search_radius:.2f}m, depth={self._down_search_depth})'
            )
            if self._node._downward_fallback_search(
                align_cid,
                f'reacquire drum (cid={align_cid})',
                radius=self._down_search_radius,
                step=self._down_search_step,
                search_depth=self._down_search_depth,
                min_hits=self._down_search_min_hits,
                timeout_s=self._down_search_timeout_s,
                arrive_tol=self._down_search_arrive_tol,
                hold_s=self._down_search_hold_s,
            ):
                aligned = self._node._align_to_class(
                    align_cid, f'reacquire drum retry (cid={align_cid})'
                )

        # 4. 计算并平移至机械臂永磁铁正对目标的精确位姿
        # [后续 golf_ball YOLO 视觉伺服接入点]
        # 1) 提前标定好机械臂展开后永磁铁对应的下视图像目标捕获区域（ROI）；
        # 2) YOLO 识别高尔夫球 + 双目三角化得到球三维坐标并粗对准；
        # 3) X/Y 视觉伺服微调，将球稳稳引入下视目标捕获像素区域；
        # 4) 满足「距离 + 稳定保持时间」双重判据后，再展开机械臂吸附；
        # 5) 缓慢上浮脱离桶底 -> 缓慢收起机械臂；
        # 6) 收臂后复检：看不到球则离开，若仍看到球则重试一次。
        self._logger.info(
            '[PLACEHOLDER] golf_ball YOLO class not in current weights -> '
            'skipping ball-level visual servoing (aligning by drum center + calibrated magnet offset)'
        )
        partial_xy = getattr(self._node, '_last_align_target_xy', None)
        partial_frames = int(getattr(self._node, '_last_align_frames', 0) or 0)
        if aligned:
            target_xy = partial_xy
        elif partial_xy is not None and partial_frames >= 5:
            target_xy = partial_xy
            self._logger.warn(
                f'reacquire_ball: align interrupted after {partial_frames} frames, '
                f'using partial visual target ({partial_xy[0]:.2f}, {partial_xy[1]:.2f})'
            )
        else:
            target_xy = None
        if target_xy is None:
            target_xy = (tx, ty)
            self._logger.warn(
                f'reacquire_ball: align not converged, holding remembered target '
                f'({tx:.2f}, {ty:.2f})'
            )

        yaw_rad = math.radians(self._node._cmd_yaw)
        req_x = (
            float(target_xy[0])
            + self._align_offset_x * math.cos(yaw_rad)
            - self._align_offset_y * math.sin(yaw_rad)
        )
        req_y = (
            float(target_xy[1])
            + self._align_offset_x * math.sin(yaw_rad)
            + self._align_offset_y * math.cos(yaw_rad)
        )
        target_z = self._hover_depth if self._hover_depth is not None else self._node._cmd_z
        self._logger.info(
            f'🧲 reacquire_ball: SET magnet-align pose from ({target_xy[0]:.2f}, {target_xy[1]:.2f}) '
            f'+ offset ({self._align_offset_x:+.4f}, {self._align_offset_y:+.4f}) '
            f'-> odom=({req_x:.2f}, {req_y:.2f}, z={target_z:.2f}, yaw={self._node._cmd_yaw:.1f}°)'
        )
        # 先水平精停 XY+Yaw，再单独切 Z（与 drop_beacon 一致，避免三轴联动容差边缘卡死 25s）
        # 当 down_search 漂移较远时按距离动态放宽 XY 超时（避免 15s 硬超时在半路截断）
        pose = getattr(self._node, '_robot_pose', None)
        if pose is not None and len(pose) >= 2:
            cur_x, cur_y = float(pose[0]), float(pose[1])
        else:
            cur_x, cur_y = float(self._node._cmd_x), float(self._node._cmd_y)
        xy_dist = math.hypot(req_x - cur_x, req_y - cur_y)
        xy_timeout = max(15.0, min(45.0, xy_dist / 0.10 + 12.0))
        ok_xy, msg_xy = self._node._send_action_goal(
            BasicMotion.Goal.SET,
            [req_x, req_y, self._node._cmd_z, self._node._cmd_yaw],
            'xyrz',
            timeout=xy_timeout,
        )
        if ok_xy:
            self._node._cmd_x, self._node._cmd_y = req_x, req_y
        else:
            self._logger.warn(
                f'reacquire_ball: magnet-align XY SET failed (dist={xy_dist:.2f}m, '
                f'timeout={xy_timeout:.0f}s): {msg_xy}'
            )
        if abs(target_z - self._node._cmd_z) > 0.03 and not self._is_cancelled():
            try:
                ok_z, msg_z = self._node._send_action_goal(
                    BasicMotion.Goal.SET,
                    [self._node._cmd_x, self._node._cmd_y, target_z, self._node._cmd_yaw],
                    'z',
                    timeout=24.0,
                    tolerance=(0.30, 0.30, 0.10, 15.0),
                )
            except TypeError:
                ok_z, msg_z = self._node._send_action_goal(
                    BasicMotion.Goal.SET,
                    [self._node._cmd_x, self._node._cmd_y, target_z, self._node._cmd_yaw],
                    'z',
                    timeout=24.0,
                )
            if ok_z:
                self._node._cmd_z = target_z
            else:
                self._logger.warn(f'reacquire_ball: magnet-align Z SET failed: {msg_z}')

        # 5. 可选驱动第二路舵机 servo_id=2（默认关闭，仅做简单对准）
        if self._actuate_servo and not self._is_cancelled():
            self._node.set_servo(
                self._servo_deploy_angle, 'reacquire arm deploy', self._servo_id
            )
            if self._servo_reset_delay_s > 0.0:
                self._sleep_interruptible(self._servo_reset_delay_s)
                if not self._is_cancelled():
                    self._node.set_servo(
                        self._servo_stow_angle, 'reacquire arm stow', self._servo_id
                    )
                    self._logger.info(
                        '[PLACEHOLDER] post-pickup golf_ball re-check skipped '
                        '(awaiting golf_ball YOLO class: slow ascent + stow + re-detect -> retry if ball still visible)'
                    )

        # 6. 原地稳态悬停
        if self._hold_after_align_s > 0.0 and not self._is_cancelled():
            self._node._send_action_goal(
                BasicMotion.Goal.STAY, [0.0, 0.0, 0.0, 0.0], '', timeout=3.0, quiet=True
            )
            self._sleep_interruptible(self._hold_after_align_s)

        if self._is_cancelled():
            return False

        self._node.update_mission_state(
            ball_reacquired=bool(aligned and self._actuate_servo),
        )
        self._logger.info(
            f'🧲 reacquire_ball: done (aligned={aligned}, actuate_servo={self._actuate_servo}, '
            f'target_xy=({target_xy[0]:.2f}, {target_xy[1]:.2f}))'
        )
        return True
