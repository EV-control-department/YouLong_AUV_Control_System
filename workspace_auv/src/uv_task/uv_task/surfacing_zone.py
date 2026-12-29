"""SAUVC 2027 上浮区定位与上浮任务（独立模块）。

所有可调参数集中在文件顶部并可通过 ``tasks.json`` 覆盖。

执行流程（撞完三色立标后接续）：
1. **调至安全巡航深度**：将深度调至 ``transit_depth``（默认 1.20 m），安全越过池内障碍；
2. **航渡至上浮框正下方**：原地转向并航渡至预设上浮框中心 ``(target_x, target_y)``
   （默认 ``(6.2, -21.0)``，对应 Mac Blender 场景中 ``square_frame`` 世界坐标 ``(11, 5.5)``
   相对起点 ``(32, 11.7)`` 的 odom 坐标）；
3. **停稳对中**：在框正下方执行 ``STAY`` 并等待 ``pre_surface_settle_s``（默认 1.0 s）消除惯性；
4. **垂直上浮并保持**：以 ``SET (axes='z')`` 垂直上浮至 ``surface_depth``（默认 0.05 m），
   随后在框内保持 ``surface_hold_s``（默认 3.0 s）完成比赛上浮判定。
"""

from __future__ import annotations

import math
import time
from typing import TYPE_CHECKING

from uv_msgs.action import BasicMotion
from .field_navigator import FieldNavigator

if TYPE_CHECKING:
    from .task_runner import TaskRunnerNode


# ── 上浮区默认参数（均可在 tasks.json 中覆盖）────────────────────────────────
_TARGET_X = 6.2                 # 上浮框中心 odom X (m) — world (11, 5.5) 相对起点 (32, 11.7)
_TARGET_Y = -21.0               # 上浮框中心 odom Y (m)
_TRANSIT_DEPTH = 1.20           # 前往上浮区的安全巡航深度 (m)
_SURFACE_DEPTH = 0.05           # 上浮目标深度 (m，贴近水面触发上浮判定)
_PRE_SURFACE_SETTLE_S = 1.0     # 上浮前在框下原地停稳时长 (s)
_SURFACE_HOLD_S = 3.0           # 浮出水面后在框内保持时长 (s)
_DEPTH_TIMEOUT = 35.0           # 调深/上浮超时 (s)
_TRANSIT_TIMEOUT = 150.0        # 跨池航渡至上浮区超时 (s)
_USE_FIELD_NAV = False          # 跨池返航上浮阶段是否启用调和势场(HPF)绕障航渡
_FIELD_ARRIVE_TOL_M = 0.45      # 势场返航到达上浮框中心的距离容差 (m)


def _wrap_deg(angle: float) -> float:
    return (angle + 180.0) % 360.0 - 180.0


class SurfacingZone:
    """SAUVC 2027 上浮区航渡与垂直上浮子任务。"""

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

        self._target_x = float(self._params.get('target_x', _TARGET_X))
        self._target_y = float(self._params.get('target_y', _TARGET_Y))
        self._transit_depth = float(self._params.get('transit_depth', _TRANSIT_DEPTH))
        self._surface_depth = float(self._params.get('surface_depth', _SURFACE_DEPTH))
        self._pre_settle_s = max(
            0.0, float(self._params.get('pre_surface_settle_s', _PRE_SURFACE_SETTLE_S))
        )
        self._surface_hold_s = max(
            0.0, float(self._params.get('surface_hold_s', _SURFACE_HOLD_S))
        )
        self._depth_timeout = float(self._params.get('depth_timeout', _DEPTH_TIMEOUT))
        self._transit_timeout = float(self._params.get('transit_timeout', _TRANSIT_TIMEOUT))
        self._use_field_nav = bool(self._params.get('use_field_nav', _USE_FIELD_NAV))
        self._field_arrive_tol_m = max(
            0.15, float(self._params.get('field_arrive_tol_m', _FIELD_ARRIVE_TOL_M))
        )
        self._active_nav: FieldNavigator | None = None

        self._logger.info(
            f'SurfacingZone created: target=({self._target_x:.2f}, {self._target_y:.2f}), '
            f'transit_z={self._transit_depth:.2f}m -> surface_z={self._surface_depth:.2f}m'
        )

    def _is_cancelled(self) -> bool:
        return bool(self._stopped or getattr(self._node, 'stopped', False))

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

    def execute(self) -> bool:
        set_ind = getattr(self._node, 'set_indicator', None)
        if callable(set_ind):
            set_ind('transit')

        # 1. 调至安全巡航深度（若走 FieldNavigator 且深度差 <= 0.35m，跳过原地等深直接边飞边调）
        cur_x, cur_y, cur_z, cur_yaw = self._current_pose_xyzyaw()
        if (not self._use_field_nav) or abs(cur_z - self._transit_depth) > 0.35:
            self._logger.info(f'SurfacingZone: setting transit_depth -> z={self._transit_depth:.2f}m')
            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [cur_x, cur_y, self._transit_depth, cur_yaw],
                'z',
                timeout=self._depth_timeout,
            )
            if not ok:
                self._logger.error(f'SurfacingZone: transit depth failed: {msg}')
                return False
        else:
            self._logger.info(
                f'SurfacingZone: skipping idle pre-transit depth SET '
                f'(z={cur_z:.2f} -> {self._transit_depth:.2f}m during FieldNavigator climb)'
            )
        self._node._cmd_z = self._transit_depth

        if self._is_cancelled():
            return False

        # 2. 航渡至上浮框正下方（HPF 避障或直线 WTRAVEL）
        cur_x, cur_y, _, _ = self._current_pose_xyzyaw()
        dx = self._target_x - cur_x
        dy = self._target_y - cur_y
        dist = math.hypot(dx, dy)
        heading = _wrap_deg(math.degrees(math.atan2(dy, dx))) if dist > 0.2 else cur_yaw
        if self._use_field_nav:
            self._logger.info(
                f'SurfacingZone: HPF navigating to square ({self._target_x:.2f}, {self._target_y:.2f}, '
                f'z={self._transit_depth:.2f}m) dist={dist:.2f}m'
            )
            nav_params = {
                'target_x': self._target_x,
                'target_y': self._target_y,
                'target_z': self._transit_depth,
                'arrive_tol_m': self._field_arrive_tol_m,
                'timeout_s': self._transit_timeout,
                'yaw_mode': self._params.get('field_yaw_mode', 'tangent'),
                'win_size_m': self._params.get('field_win_size_m', 16.0),
                'resolution_m': self._params.get('field_resolution_m', 0.25),
                'robot_radius_m': self._params.get('field_robot_radius_m', 0.45),
                'adaptive_inflation': self._params.get('field_adaptive_inflation', True),
                'k_sigma': self._params.get('field_k_sigma', 1.8),
                'max_extra_inflate_m': self._params.get('field_max_extra_inflate_m', 0.90),
                'step_dist_m': self._params.get('field_step_dist_m', 0.65),
                'replan_period_s': self._params.get('field_replan_period_s', 0.35),
                'min_obstacle_conf': self._params.get('field_min_obstacle_conf', 0.22),
                'min_obstacle_quality': self._params.get('field_min_obstacle_quality', 0.15),
                'ignore_class_ids': self._params.get('field_ignore_class_ids', [0, 4]),
            }
            nav = FieldNavigator(self._node, nav_params, clock=self._clock, sleep=self._sleep)
            self._active_nav = nav
            try:
                ok = nav.execute()
            finally:
                nav.destroy()
                self._active_nav = None
            if not ok:
                self._logger.error('SurfacingZone: HPF travel to surfacing square failed')
                return False
        else:
            self._logger.info(
                f'SurfacingZone: travelling to square ({self._target_x:.2f}, {self._target_y:.2f}, '
                f'z={self._transit_depth:.2f}m) dist={dist:.2f}m yaw={heading:.1f}°'
            )
            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.WTRAVEL,
                [self._target_x, self._target_y, self._transit_depth, 0.0],
                'xyz',
                timeout=self._transit_timeout,
            )
            if not ok:
                self._logger.error(f'SurfacingZone: travel to surfacing square failed: {msg}')
                return False
            self._node._cmd_x = self._target_x
            self._node._cmd_y = self._target_y
            self._node._cmd_z = self._transit_depth
            self._node._cmd_yaw = heading

        if self._is_cancelled():
            return False

        # 3. 原地停稳消除水平惯性
        if self._pre_settle_s > 0.0:
            self._node._send_action_goal(
                BasicMotion.Goal.STAY, [0.0, 0.0, 0.0, 0.0], '', timeout=3.0, quiet=True
            )
            t_end = self._clock() + self._pre_settle_s
            while self._clock() < t_end and not self._is_cancelled():
                self._sleep(min(0.1, max(0.01, t_end - self._clock())))

        if self._is_cancelled():
            return False

        # 4. 垂直上浮至水面并在框内保持；若被上方构件（如横杆/浮绳）挡住导致超时，则回退/横移脱钩并重试
        if callable(set_ind):
            set_ind('working')
        cur_x, cur_y, cur_z, cur_yaw = self._current_pose_xyzyaw()
        self._logger.info(
            f'SurfacingZone: surfacing inside square at ({cur_x:.2f}, {cur_y:.2f}) '
            f'-> z={self._surface_depth:.2f}m'
        )
        ok, msg = self._node._send_action_goal(
            BasicMotion.Goal.SET,
            [cur_x, cur_y, self._surface_depth, cur_yaw],
            'z',
            timeout=self._depth_timeout,
        )
        if not ok and not self._is_cancelled():
            _, _, cur_z, _ = self._current_pose_xyzyaw()
            self._logger.warn(
                f'SurfacingZone: surface SET returned: {msg} (z={cur_z:.2f}m vs target={self._surface_depth:.2f}m)'
            )
            if abs(cur_z - self._surface_depth) > 0.25:
                for idx, offset_deg in enumerate((180.0, 90.0), 1):
                    if self._is_cancelled():
                        break
                    ex_rad = math.radians(cur_yaw + offset_deg)
                    ex_x = cur_x + 1.0 * math.cos(ex_rad)
                    ex_y = cur_y + 1.0 * math.sin(ex_rad)
                    self._logger.warn(
                        f'SurfacingZone: blocked below surface at z={cur_z:.2f}m -> '
                        f'escape {idx}/2 to ({ex_x:.2f}, {ex_y:.2f}) and retry surface SET'
                    )
                    self._node._send_action_goal(
                        BasicMotion.Goal.SET,
                        [ex_x, ex_y, cur_z, cur_yaw],
                        'xy',
                        timeout=15.0,
                        quiet=True,
                    )
                    ex_cx, ex_cy, _, ex_yaw = self._current_pose_xyzyaw()
                    ok, msg = self._node._send_action_goal(
                        BasicMotion.Goal.SET,
                        [ex_cx, ex_cy, self._surface_depth, ex_yaw],
                        'z',
                        timeout=self._depth_timeout,
                    )
                    _, _, cur_z, _ = self._current_pose_xyzyaw()
                    if ok or abs(cur_z - self._surface_depth) <= 0.25:
                        break
        else:
            _, _, cur_z, _ = self._current_pose_xyzyaw()

        if not ok and abs(cur_z - self._surface_depth) > 0.25:
            self._logger.warn(
                f'SurfacingZone: surfacing incomplete (z={cur_z:.2f}m > target={self._surface_depth:.2f}m + 0.25m)'
            )
            return False

        self._node._cmd_z = self._surface_depth

        if self._surface_hold_s > 0.0 and not self._is_cancelled():
            t_end = self._clock() + self._surface_hold_s
            while self._clock() < t_end and not self._is_cancelled():
                self._sleep(min(0.1, max(0.01, t_end - self._clock())))

        self._logger.info('SurfacingZone: surfaced inside square — mission complete!')
        return True

    def stop(self) -> None:
        self._stopped = True
        if self._active_nav is not None:
            self._active_nav.stop()

    def destroy(self) -> None:
        self._logger.info('SurfacingZone destroyed')
