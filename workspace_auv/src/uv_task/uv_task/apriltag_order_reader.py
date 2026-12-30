"""SAUVC 2027 过门后回看出发框水下 AprilTag 36h11 读取撞杆顺序任务。

所有可调参数集中在文件顶部并可通过 ``tasks.json`` 覆盖：
- 合法性依据：SAUVC 2027 Rulebook v2027.4.1 §9.4 & §10.4（出发框内允许放置 ≤42 kg
  水下通信设备；Navigation 成功后由裁判告知 R-Y-B 排列，再下放对应 AprilTag 牌）。
- 路线策略：
  1. 过门后短暂等待 ``pre_wait_s``（实机给裁判放牌时间）；
  2. 调至 ``search_depth``（默认 0.85 m，DVL 安全区且正对水下牌）；
  3. 原地掉头面向出发框 AprilTag（``tag_x, tag_y``，默认 ``(0.4, 0.0)``），原地先看
     ``in_place_wait_s`` 秒；
  4. 若远距浑水未看清，沿**远离橘黄旗的安全走廊**（避开 4~8 m 橘黄旗 ``orange_flag_x/y``
     至少 ``orange_clearance_m``）边面向 AprilTag 边向 ``stop_x`` 靠近；
  5. 任意时刻连续/累计命中 ``min_hits`` 帧同一合法 ID（0~5）即刻刹停，写入
     ``node.mission_state`` 黑板（``apriltag_id`` & ``flare_order``）并返回 True；
  6. 超时仍未识别时优雅降级写入 ``default_order``（默认 ``['red','yellow','blue']``），
     不阻塞后续投球与撞杆。
"""

from __future__ import annotations

from collections import Counter
import math
import time
from typing import TYPE_CHECKING

from uv_msgs.action import BasicMotion

from .field_navigator import FieldNavigator

if TYPE_CHECKING:
    from .task_runner import TaskRunnerNode


# ── AprilTag 36h11 ID (0~5) → 撞杆顺序映射 ──────────────────────────────────
APRILTAG_FLARE_ORDERS: dict[int, list[str]] = {
    0: ['red', 'yellow', 'blue'],
    1: ['red', 'blue', 'yellow'],
    2: ['yellow', 'red', 'blue'],
    3: ['yellow', 'blue', 'red'],
    4: ['blue', 'red', 'yellow'],
    5: ['blue', 'yellow', 'red'],
}

# ── 默认可调参数（可通过 tasks.json params 覆盖）─────────────────────────────
_TAG_X = 0.4                    # AprilTag 牌 odom X (m) — 出发框水下正下方
_TAG_Y = 0.0                    # AprilTag 牌 odom Y (m)
_SEARCH_DEPTH = 0.85            # 巡航与读牌深度 (odom m, 匹配 map_z≈1.15m 牌心)
_PRE_WAIT_S = 2.0               # 过门后等待放牌时间 (s；实机可调至 10~15s)
_IN_PLACE_WAIT_S = 2.0          # 掉头后先在门附近原地观察时长 (s)
_STOP_X = 2.8                   # 最远回游停止 X (m，不需游回 0m；640x480 下 3~4m 可清晰解码)
_TIMEOUT_S = 120.0              # 总读牌超时 (s)
_MIN_HITS = 3                   # 同一 ID 最少投票确认帧数
_RETURN_MODE = 'bypass_side'    # 返程避门策略：'bypass_side'（安全起见默认横移 2.2m 绕门）| 'repass_center'（沿门中线穿回）
_REPASS_CLEAR_DIST_M = 2.8      # 'repass_center' 模式下先锁死 gate_y 直线穿回多少米确保完全过门
_BYPASS_SIDE_OFFSET_M = 2.2     # 'bypass_side' 模式下先横移离开门柱的横向距离 (m)
_CRUISE_STOP_X = 3.8            # 'bypass_side' 下 FieldNavigator 高速正飞返程交接给近距读牌的 X (m)
_ORANGE_FLAG_X = 5.2            # 橘黄旗先验 odom X (m)
_ORANGE_FLAG_Y = -4.0           # 橘黄旗先验 odom Y (m)
_ORANGE_CLEARANCE_M = 2.6       # 与橘黄旗的安全横向避让距离 (m)
_ORANGE_PRIOR_RADIUS_M = 2.25   # FieldNavigator 中橘黄旗先验障碍圈半径 (m；覆盖1.6x先验偏心)
_GATE_BARRIER_RADIUS_M = 1.15   # FieldNavigator 中虚拟门柱隔离圆半径 (m；+r_robot>=1.60m 防擦柱)
_USE_FIELD_NAV = True           # 'bypass_side' 是否使用 FieldNavigator tangent_graph 返程
_SKIP_BYPASS_SIDESTEP = True    # use_field_nav 时跳过独立蟹行横移 SET，直接由 tangent_graph 绕门返程
_RETURN_YAW_MODE = 'look_at'    # 返程航向策略：'look_at'(全程盯Tag) | 'tangent'(最快正飞) | 'keep'(固定角)
_RETURN_FIXED_YAW_DEG = 180.0   # 'keep' 模式下的固定偏航角 (deg)
_BYPASS_TOLERANCE = (0.45, 0.45, 0.15, 15.0)  # 绕门横移长距离过点放宽容差
_ADVANCE_STEP_M = 0.70          # 流式靠近每步前瞻量 (m)
_STEP_PERIOD_S = 0.12           # 主循环周期 (s)
_TURN_TIMEOUT_S = 18.0          # 原地转向超时 (s)
_SCAN_ANGLE_DEG = 22.0          # 抵达 stop_x 仍未看到时的左右微扫角 (deg)
_DEFAULT_ORDER = ('red', 'yellow', 'blue')


def _wrap_deg(a: float) -> float:
    return (a + 180.0) % 360.0 - 180.0


def decode_apriltag_order(tag_id: int) -> list[str] | None:
    """将 AprilTag 36h11 ID (0~5) 解码为撞杆颜色顺序列表。"""
    order = APRILTAG_FLARE_ORDERS.get(int(tag_id))
    return list(order) if order is not None else None


class AprilTagOrderReader:
    """SAUVC 2027 过门后回看出发框 AprilTag 并写入任务黑板。"""

    def __init__(self, node: TaskRunnerNode, params: dict):
        self._node = node
        self._logger = node.get_logger()
        self._p = dict(params or {})

        self._tag_x = float(self._p.get('tag_x', _TAG_X))
        self._tag_y = float(self._p.get('tag_y', _TAG_Y))
        self._search_depth = float(self._p.get('search_depth', _SEARCH_DEPTH))
        self._pre_wait_s = max(0.0, float(self._p.get('pre_wait_s', _PRE_WAIT_S)))
        self._in_place_wait_s = max(0.0, float(self._p.get('in_place_wait_s', _IN_PLACE_WAIT_S)))
        self._stop_x = max(1.2, float(self._p.get('stop_x', _STOP_X)))
        self._timeout_s = max(8.0, float(self._p.get('timeout_s', _TIMEOUT_S)))
        self._min_hits = max(1, int(self._p.get('min_hits', _MIN_HITS)))
        self._return_mode = str(self._p.get('return_mode', _RETURN_MODE)).strip().lower()
        self._repass_clear_dist_m = max(1.5, float(self._p.get('repass_clear_dist_m', _REPASS_CLEAR_DIST_M)))
        self._bypass_side_offset_m = max(1.5, float(self._p.get('bypass_side_offset_m', _BYPASS_SIDE_OFFSET_M)))
        self._cruise_stop_x = max(self._stop_x + 0.5, float(self._p.get('cruise_stop_x', _CRUISE_STOP_X)))
        self._orange_x = float(self._p.get('orange_flag_x', _ORANGE_FLAG_X))
        self._orange_y = float(self._p.get('orange_flag_y', _ORANGE_FLAG_Y))
        self._orange_clearance = max(1.5, float(self._p.get('orange_clearance_m', _ORANGE_CLEARANCE_M)))
        self._orange_prior_radius = max(0.8, float(self._p.get('orange_prior_radius_m', _ORANGE_PRIOR_RADIUS_M)))
        self._gate_barrier_radius = max(0.4, float(self._p.get('gate_barrier_radius_m', _GATE_BARRIER_RADIUS_M)))
        self._use_field_nav = bool(self._p.get('use_field_nav', _USE_FIELD_NAV))
        self._skip_bypass_sidestep = bool(
            self._p.get('skip_bypass_sidestep', _SKIP_BYPASS_SIDESTEP)
        )
        raw_yaw_mode = str(self._p.get('return_yaw_mode', _RETURN_YAW_MODE)).strip().lower()
        raw_fast = self._p.get('prefer_fast_return', None)
        if raw_fast is True:
            self._return_yaw_mode = 'tangent'
        elif raw_fast is False:
            self._return_yaw_mode = 'look_at'
        else:
            self._return_yaw_mode = raw_yaw_mode
        self._return_fixed_yaw_deg = float(self._p.get('return_fixed_yaw_deg', _RETURN_FIXED_YAW_DEG))
        raw_btol = self._p.get('bypass_tolerance', _BYPASS_TOLERANCE)
        self._bypass_tolerance = (
            tuple(float(v) for v in raw_btol)
            if isinstance(raw_btol, (list, tuple)) and len(raw_btol) == 4
            else _BYPASS_TOLERANCE
        )
        self._advance_step = max(0.25, float(self._p.get('advance_step_m', _ADVANCE_STEP_M)))
        self._step_period = max(0.05, float(self._p.get('step_period_s', _STEP_PERIOD_S)))
        self._turn_timeout = max(5.0, float(self._p.get('turn_timeout_s', _TURN_TIMEOUT_S)))
        self._scan_angle = max(5.0, float(self._p.get('scan_angle_deg', _SCAN_ANGLE_DEG)))

        raw_default = self._p.get('default_order', list(_DEFAULT_ORDER))
        if isinstance(raw_default, (list, tuple)) and len(raw_default) == 3:
            self._default_order = [str(c).lower() for c in raw_default]
        else:
            self._default_order = list(_DEFAULT_ORDER)

        self._votes: Counter[int] = Counter()
        self._last_seen_seq = -1

    def _is_cancelled(self) -> bool:
        return bool(getattr(self._node, 'stopped', False))

    def _current_pose_xyzyaw(self) -> tuple[float, float, float, float]:
        p = getattr(self._node, '_robot_pose', None)
        if p is not None and len(p) >= 4:
            return float(p[0]), float(p[1]), float(p[2]), float(p[3])
        return (
            float(self._node._cmd_x),
            float(self._node._cmd_y),
            float(self._node._cmd_z),
            float(self._node._cmd_yaw),
        )

    def _poll_tag_vote(self) -> int | None:
        """读取最新 /perception/apriltag/ids 投票；达到 min_hits 返回 confirmed ID。"""
        seq, ids = self._node.get_latest_apriltag()
        if seq <= self._last_seen_seq or not ids:
            return None
        self._last_seen_seq = seq
        for raw_id in ids:
            tid = int(raw_id)
            if tid in APRILTAG_FLARE_ORDERS:
                self._votes[tid] += 1
                if self._votes[tid] >= self._min_hits:
                    return tid
        return None

    def _choose_safe_corridor_y(self, cur_y: float) -> float:
        """选择远离橘黄旗的回看走廊 Y，避免 4~8m 区域擦碰（碰橘旗即 Abort！）。"""
        # 若橘黄旗在 tag_y 左侧（y < tag_y），优先走 y >= max(tag_y, orange_y + clearance)
        if self._orange_y <= self._tag_y:
            safe_y = max(self._tag_y, self._orange_y + self._orange_clearance)
        else:
            safe_y = min(self._tag_y, self._orange_y - self._orange_clearance)
        # 若当前位姿在更安全的一侧，就近沿当前通道微调即可
        if abs(cur_y - self._orange_y) >= self._orange_clearance:
            return self._tag_y if abs(self._tag_y - self._orange_y) >= self._orange_clearance else safe_y
        return safe_y

    def _choose_bypass_y(self, gate_exit_y: float) -> float:
        """选择绕门横移方向：优先避开橘黄旗，若两侧均安全则选更靠近 tag_y 的一侧。"""
        cand_plus = gate_exit_y + self._bypass_side_offset_m
        cand_minus = gate_exit_y - self._bypass_side_offset_m
        safe_plus = abs(cand_plus - self._orange_y) >= 1.8
        safe_minus = abs(cand_minus - self._orange_y) >= 1.8
        if safe_plus and not safe_minus:
            return cand_plus
        if safe_minus and not safe_plus:
            return cand_minus
        dist_plus = abs(cand_plus - self._tag_y)
        dist_minus = abs(cand_minus - self._tag_y)
        if abs(dist_plus - dist_minus) > 1e-6:
            return cand_plus if dist_plus < dist_minus else cand_minus
        return cand_minus if self._orange_y >= gate_exit_y else cand_plus

    def _compute_obs_x(self, gate_exit_x: float) -> float:
        """计算 FieldNavigator 切线巡航终点 X，确保严格位于橘黄旗安全膨胀圆外。"""
        obs_x = max(self._stop_x + 0.5, min(self._cruise_stop_x, gate_exit_x - 3.5))
        dy = abs(self._tag_y - self._orange_y)
        min_d = self._orange_prior_radius + 0.80
        if math.hypot(obs_x - self._orange_x, dy) < min_d and dy < min_d:
            dx_need = math.sqrt(max(0.0, min_d * min_d - dy * dy))
            obs_x = min(obs_x, self._orange_x - dx_need - 0.10)
        return max(self._stop_x + 0.3, obs_x)

    def _turn_to_tag(self, target_yaw: float) -> None:
        cx, cy, _, _ = self._current_pose_xyzyaw()
        # 使用 'xyzrz' 显式锁定当前 [cx, cy]：避免 'zrz' 沿用上一任务遗留的前瞻 X/Y 目标
        ok, _ = self._node._send_action_goal(
            BasicMotion.Goal.SET,
            [cx, cy, self._search_depth, target_yaw],
            'xyzrz',
            timeout=self._turn_timeout,
        )
        if ok:
            self._node._cmd_x = cx
            self._node._cmd_y = cy
            self._node._cmd_z = self._search_depth
            self._node._cmd_yaw = target_yaw

    def _finish_with_tag(self, tag_id: int | None, reason: str) -> bool:
        self._node._send_action_goal(
            BasicMotion.Goal.STAY, [0.0, 0.0, 0.0, 0.0], '', timeout=2.0, quiet=True
        )
        cx, cy, _, cyaw = self._current_pose_xyzyaw()
        self._node._cmd_x, self._node._cmd_y, self._node._cmd_yaw = cx, cy, cyaw
        if tag_id is not None and tag_id in APRILTAG_FLARE_ORDERS:
            order = list(APRILTAG_FLARE_ORDERS[tag_id])
            self._node.update_mission_state(apriltag_id=tag_id, flare_order=order)
            self._logger.info(
                f'AprilTagOrderReader: CONFIRMED tag_id={tag_id} -> flare_order={order} '
                f'({reason}, votes={dict(self._votes)})'
            )
            return True
        self._node.update_mission_state(apriltag_id=None, flare_order=list(self._default_order))
        self._logger.warn(
            f'AprilTagOrderReader: tag not confirmed ({reason}, votes={dict(self._votes)}) '
            f'-> fallback default order={self._default_order}'
        )
        return True

    def execute(self) -> bool:
        deadline = time.monotonic() + self._timeout_s
        # 清掉过门前可能存在的旧帧序号
        seq0, _ = self._node.get_latest_apriltag()
        self._last_seen_seq = seq0
        self._votes.clear()

        if self._pre_wait_s > 0.0 and not self._is_cancelled():
            self._logger.info(
                f'AprilTagOrderReader: waiting {self._pre_wait_s:.1f}s for judges/tag deployment'
            )
            end_w = time.monotonic() + self._pre_wait_s
            while time.monotonic() < end_w and not self._is_cancelled():
                time.sleep(0.1)

        if self._is_cancelled():
            return False

        gate_exit_x, gate_exit_y, _, _ = self._current_pose_xyzyaw()
        corridor_y = self._choose_safe_corridor_y(gate_exit_y)
        self._logger.info(
            f'AprilTagOrderReader: mode={self._return_mode}, exit=({gate_exit_x:.2f}, {gate_exit_y:.2f}), '
            f'tag=({self._tag_x:.2f}, {self._tag_y:.2f}) at z={self._search_depth:.2f}m, '
            f'safe_corridor_y={corridor_y:.2f}m (orange=({self._orange_x:.2f}, {self._orange_y:.2f}))'
        )

        # 阶段 0：安全脱离导航门，严禁刚过门就斜向转头擦撞门柱（触门扣分！）
        safe_corridor_y = corridor_y
        bypass_y: float | None = None
        used_field_nav = False
        if self._return_mode == 'bypass_side':
            bypass_y = self._choose_bypass_y(gate_exit_y)
            obs_x = self._compute_obs_x(gate_exit_x)
            skip_sidestep = self._use_field_nav and self._skip_bypass_sidestep
            if skip_sidestep:
                self._logger.info(
                    f'AprilTagOrderReader: skipping standalone sidestep SET -> direct tangent_graph bypass '
                    f'via y={bypass_y:.2f}m side (obs_target=({obs_x:.2f}, {self._tag_y:.2f}))'
                )
            else:
                self._logger.info(
                    f'AprilTagOrderReader: sidestepping clear of gate y={gate_exit_y:.2f} -> {bypass_y:.2f}m '
                    f'(obs_target=({obs_x:.2f}, {self._tag_y:.2f}))'
                )
                try:
                    ok_bs, _ = self._node._send_action_goal(
                        BasicMotion.Goal.SET,
                        [gate_exit_x, bypass_y, self._search_depth, 0.0],
                        'xyzrz',
                        timeout=25.0,
                        tolerance=self._bypass_tolerance,
                    )
                except TypeError:
                    ok_bs, _ = self._node._send_action_goal(
                        BasicMotion.Goal.SET,
                        [gate_exit_x, bypass_y, self._search_depth, 0.0],
                        'xyzrz',
                        timeout=25.0,
                    )
                if ok_bs:
                    self._node._cmd_x, self._node._cmd_y, self._node._cmd_z, self._node._cmd_yaw = (
                        gate_exit_x, bypass_y, self._search_depth, 0.0
                    )

            if self._use_field_nav and not self._is_cancelled():
                gate_x = gate_exit_x - 2.0
                barrier_r = max(1.15, self._gate_barrier_radius) if skip_sidestep else self._gate_barrier_radius
                prior_obstacles = [
                    {
                        'class_id': 97,
                        'x': gate_x,
                        'y': gate_exit_y - 0.75,
                        'radius': barrier_r,
                    },
                    {
                        'class_id': 98,
                        'x': gate_x,
                        'y': gate_exit_y,
                        'radius': barrier_r,
                    },
                    {
                        'class_id': 99,
                        'x': gate_x,
                        'y': gate_exit_y + 0.75,
                        'radius': barrier_r,
                    },
                    {
                        'class_id': 6,
                        'x': self._orange_x,
                        'y': self._orange_y,
                        'radius': self._orange_prior_radius,
                        'keep_with_visual': True,
                    },
                ]
                if skip_sidestep:
                    # Add a bias barrier on the unchosen gate side so tangent_graph routes cleanly via bypass_y
                    bias_sign = -1.0 if bypass_y >= gate_exit_y else 1.0
                    prior_obstacles.append({
                        'class_id': 96,
                        'x': gate_x,
                        'y': gate_exit_y + bias_sign * 1.5,
                        'radius': barrier_r,
                    })
                end_yaw = _wrap_deg(math.degrees(math.atan2(0.0, self._tag_x - obs_x)))
                remaining = max(0.0, deadline - time.monotonic())
                nav_timeout = max(12.0, min(130.0, remaining - 15.0))
                early_tag: list[int | None] = [None]

                def _check_tag() -> bool:
                    tid = self._poll_tag_vote()
                    if tid is not None:
                        early_tag[0] = tid
                        return True
                    return False

                nav_params = {
                    'target_x': obs_x,
                    'target_y': self._tag_y,
                    'target_z': self._search_depth,
                    'arrive_tol_m': 0.50,
                    'arrive_settle_s': 0.20,
                    'timeout_s': nav_timeout,
                    'yaw_mode': self._return_yaw_mode,
                    'look_at_xy': [self._tag_x, self._tag_y],
                    'fixed_yaw_deg': self._return_fixed_yaw_deg,
                    'end_yaw_deg': end_yaw,
                    'planner_mode': 'tangent_graph',
                    'step_dist_m': 2.4,
                    'replan_period_s': 0.25,
                    'robot_radius_m': 0.45,
                    'adaptive_inflation': True,
                    'k_sigma': 1.4,
                    'max_extra_inflate_m': 0.40,
                    'ignore_class_ids': [0, 4],
                    'goal_clear_radius_m': 0.90,
                    'obstacle_max_age_s': 20.0,
                    'stall_timeout_s': 6.0,
                    'keep_prior_with_visual': True,
                    'prior_obstacles': prior_obstacles,
                }
                nav = FieldNavigator(self._node, nav_params, early_stop_fn=_check_tag)
                try:
                    nav.execute()
                finally:
                    nav.destroy()

                if early_tag[0] is not None:
                    return self._finish_with_tag(
                        early_tag[0],
                        f'during_tangent_return_x={self._current_pose_xyzyaw()[0]:.2f}',
                    )
                corridor_y = self._tag_y
                used_field_nav = True
            else:
                self._turn_to_tag(180.0)
        else:
            # 默认 'repass_center'：原地掉头 180° 后锁死 gate_exit_y 沿门中线笔直穿回
            self._turn_to_tag(180.0)
            repass_target_x = max(self._stop_x, gate_exit_x - self._repass_clear_dist_m)
            self._logger.info(
                f'AprilTagOrderReader: straight repass through gate center '
                f'y={gate_exit_y:.2f}m (x: {gate_exit_x:.2f} -> {repass_target_x:.2f}m)'
            )
            while time.monotonic() < deadline and not self._is_cancelled():
                tick = time.monotonic()
                tid = self._poll_tag_vote()
                if tid is not None:
                    return self._finish_with_tag(tid, f'during_gate_repass_x={self._current_pose_xyzyaw()[0]:.2f}')
                cx, cy, _, _ = self._current_pose_xyzyaw()
                if cx <= repass_target_x + 0.15:
                    break
                tx = max(repass_target_x, cx - self._advance_step)
                self._node._send_action_goal(
                    BasicMotion.Goal.SET,
                    [tx, gate_exit_y, self._search_depth, 180.0],
                    'xyzrz',
                    timeout=2.0,
                    quiet=True,
                    update_only=True,
                )
                self._node._cmd_x, self._node._cmd_y, self._node._cmd_z, self._node._cmd_yaw = (
                    tx, gate_exit_y, self._search_depth, 180.0
                )
                elapsed = time.monotonic() - tick
                if elapsed < self._step_period:
                    time.sleep(self._step_period - elapsed)

        if self._is_cancelled():
            return False

        # 阶段 1：完全脱离门区后先观察一小会儿，浑水够清时无需继续回游（FieldNavigator 巡航期间已持续投票，跳过原地等待）
        if not used_field_nav:
            obs_end = min(deadline, time.monotonic() + self._in_place_wait_s)
            while time.monotonic() < obs_end and not self._is_cancelled():
                tid = self._poll_tag_vote()
                if tid is not None:
                    return self._finish_with_tag(tid, 'after_clearing_gate')
                time.sleep(0.08)

        # 阶段 2：近距面向 tag 直线逼近（若未走 FieldNavigator 兜底时，分阶段过门/避橘旗后收敛到 tag_y）
        while time.monotonic() < deadline and not self._is_cancelled():
            tick = time.monotonic()
            cx, cy, _, _ = self._current_pose_xyzyaw()
            tid = self._poll_tag_vote()
            if tid is not None:
                return self._finish_with_tag(tid, f'while_approaching_x={cx:.2f}')

            rem_x = cx - self._stop_x
            if rem_x <= 0.25 and abs(cy - self._tag_y) <= 0.6:
                break

            if used_field_nav:
                goal_y = self._tag_y
            elif bypass_y is not None and cx >= gate_exit_x - 2.5:
                goal_y = bypass_y
            elif cx >= self._orange_x - 1.2:
                goal_y = safe_corridor_y
            else:
                goal_y = self._tag_y
            goal_x = max(self._stop_x, cx - self._advance_step)
            step_y = max(-0.45, min(0.45, goal_y - cy))
            tx = goal_x
            ty = cy + step_y
            # 车头始终指向 AprilTag 板，确保前视双目一路盯着牌子
            yaw_to_tag = _wrap_deg(math.degrees(math.atan2(self._tag_y - cy, self._tag_x - cx)))
            self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [tx, ty, self._search_depth, yaw_to_tag],
                'xyzrz',
                timeout=2.0,
                quiet=True,
                update_only=True,
            )
            self._node._cmd_x, self._node._cmd_y, self._node._cmd_z, self._node._cmd_yaw = (
                tx, ty, self._search_depth, yaw_to_tag
            )

            elapsed = time.monotonic() - tick
            if elapsed < self._step_period:
                time.sleep(self._step_period - elapsed)

        if self._is_cancelled():
            return False

        # 阶段 3：抵达 stop_x 仍未确认时，锚定安全读牌距离（防滑行过近 <0.6m 导致裁切）并先正对再左右微扫兜底
        cx, cy, _, _ = self._current_pose_xyzyaw()
        scan_x = max(cx, self._tag_x + 1.35)
        scan_y = self._tag_y
        base_yaw = _wrap_deg(math.degrees(math.atan2(self._tag_y - scan_y, self._tag_x - scan_x)))
        # 先小角正扫 (0, ±scan_angle)；若里程计漂移大且仍无票、deadline 富裕，再补一轮 ±45° 宽角扫牌
        scan_deltas = (0.0, -self._scan_angle, self._scan_angle)
        if self._scan_angle < 40.0:
            scan_deltas = scan_deltas + (-45.0, 45.0)
        for delta in scan_deltas:
            if self._is_cancelled() or time.monotonic() >= deadline:
                break
            if abs(delta) > self._scan_angle and self._votes:
                # 已有候选票时不再宽角大甩头，避免扫出误检；仅在完全零票时补扫
                continue
            syaw = _wrap_deg(base_yaw + delta)
            try:
                self._node._send_action_goal(
                    BasicMotion.Goal.SET,
                    [scan_x, scan_y, self._search_depth, syaw],
                    'xyzrz',
                    timeout=8.0,
                    quiet=True,
                    tolerance=(0.45, 0.45, 0.15, 10.0),
                )
            except TypeError:
                self._node._send_action_goal(
                    BasicMotion.Goal.SET,
                    [scan_x, scan_y, self._search_depth, syaw],
                    'xyzrz',
                    timeout=8.0,
                    quiet=True,
                )
            hold_s = 3.0 if delta == 0.0 else 2.0
            wait_end = min(deadline, time.monotonic() + hold_s)
            while time.monotonic() < wait_end and not self._is_cancelled():
                tid = self._poll_tag_vote()
                if tid is not None:
                    return self._finish_with_tag(tid, f'scan_delta={delta:+.0f}deg')
                time.sleep(0.08)

        return self._finish_with_tag(None, 'timeout')
