"""SAUVC 调和势场法（Harmonic Potential Field, HPF）在线滚动窗口导航任务。

将预研 ``pre-research/harmonic_sauvc_online_sim.py`` 的滚动窗口拉普拉斯势场算法
接入 ROS 2 任务栈：
  1. 订阅 ``/perception/object_positions`` (``ObjectPositionArray``) 与
     ``/navigation/pose_info`` (``PoseInfo``)，自动将 map 系障碍物坐标转换到
     mission/odom 导航系；
  2. 直接利用 ``ObjectPosition.localization_quality`` 与 ``ray_residual_m`` 驱动
     不确定度自适应膨胀半径（远距模糊时保守绕行，近距收敛后收紧）；
  3. 每步在以船体为中心的局部滑窗内求解无局部极小值的调和势场，追踪平滑前瞻点
     并下发非阻塞 ``BasicMotion.Goal.SET``；
  4. 可选 ``stop_on_class_ids``（如发现导航门柱达到命中次数即提前交接给
     ``gate_passer``，实现「HPF 避障/搜寻 → 门前预备点 → 视觉穿门」三段式协作）。

所有可调参数均在本文件顶部声明并暴露于 ``tasks.json``。
"""

from __future__ import annotations

import math
import threading
import time
from collections import deque

from uv_msgs.action import BasicMotion
from uv_msgs.msg import DetectionArray, ObjectPositionArray, PoseInfo

from uv_task.harmonic_field import FieldObstacle, plan_next_waypoint


# ═══════════════════════════════════════════════════════════════════════════════
# 可调默认参数（均可在 tasks.json 的 field_navigate.params 中覆写）
# ═══════════════════════════════════════════════════════════════════════════════
_TARGET_X = 12.0                # 目标点 X (odom 系, m)
_TARGET_Y = 0.0                 # 目标点 Y (odom 系, m)
_TARGET_Z = None                # 目标深度 (m, None=保持当前深度)
_ARRIVE_TOL_M = 0.45            # 判定到达目标点的距离容差 (m)
_TIMEOUT_S = 120.0              # 整体导航超时 (s)

# ── 航向策略 ──────────────────────────────────────────────────────────────
_YAW_MODE = 'tangent'           # 'tangent'=朝速度切线方向转向（前推快且前视看路）| 'keep'=保持固定 yaw
_FIXED_YAW_DEG = None           # yaw_mode='keep' 时的目标偏航角 (deg, None=保持进入任务时的 yaw)
_END_YAW_DEG = None             # 到达目标后可选回正的目标偏航角 (deg, e.g. 0.0 交接给 pass_gate)
_END_YAW_TIMEOUT_S = 18.0       # 到达目标后回正偏航角超时 (s)

# ── 调和势场局部滑窗与自适应膨胀参数 ───────────────────────────────────────
_WIN_SIZE_M = 16.0              # 局部滑窗边长 (m)
_RESOLUTION_M = 0.25            # 栅格分辨率 (m, 16m/0.25m -> 65x65 约 25-40ms)
_ROBOT_RADIUS_M = 0.45          # AUV 基础安全膨胀半径 (m)
_ADAPTIVE_INFLATION = True      # 是否根据定位质量/残差启用自适应额外膨胀
_K_SIGMA = 1.6                  # 不确定度膨胀倍数 (extra = min(k_sigma * sigma, max_extra))
_MAX_EXTRA_INFLATE_M = 0.45     # 自适应额外膨胀上限 (m，收紧防止杆子膨胀成 3m 大球)
_PLANNER_MODE = 'tangent_graph' # 路径规划器模式：'tangent_graph'（多圆切线可视图全局最短路）| 'quartic'（负四次方短程势场）| 'hpf'（纯调和势场）
_REPULSION_POWER = 4.0          # 短程斥力衰减指数（仅 quartic 模式使用）
_REPULSION_RANGE_M = 1.6        # 障碍物斥力截断距离（超出该净空距离斥力严格为 0，m）
_WALL_REPULSION_RANGE_M = 1.4   # 水池四壁斥力截断距离 (m)
_REPULSION_GAIN = 0.55          # 短程斥力增益系数
_POOL_BOUNDS_MAP = (0.0, 50.0, -12.5, 12.5)  # SAUVC 2027 50m×25m 池壁 map 内边界 [xmin, xmax, ymin, ymax]
_IGNORE_BUMPED_FLARES = True    # 自动免排斥黑板中已撞完的杆子（规则 9.4 撞完再碰不扣分，消除离杆大弧）
_STEP_DIST_M = 0.65             # 每次重规划沿势场流线取的前瞻步长 (m)
_DECEL_DIST_M = 1.60            # 距终点小于此距离时开始线性收敛前瞻步长，平滑减速防猛刹超调 (m)
_MIN_STEP_DIST_M = 0.25         # 末端减速阶段前瞻步长下限 (m)
_ARRIVE_SETTLE_S = 0.15         # 到达终点容差内后持续稳态收速的时长 (s)
_REPLAN_PERIOD_S = 0.35         # 滚动重规划周期 (s)
_STEP_TIMEOUT_S = 4.0           # 单次非阻塞 SET 超时 (s)
_MAX_ITER = 1200                # Red-Black SOR 最大迭代次数

# ── 障碍物过滤与类别物理半径 ──────────────────────────────────────────────
_OBSTACLE_MAX_AGE_S = 15.0      # 障碍物观测过期时长 (s, 0=不过滤)
_MIN_OBSTACLE_CONF = 0.22       # 纳入势场障碍物的最小检测置信度（与 YOLO conf=0.22 对齐）
_MIN_OBSTACLE_QUALITY = 0.15    # 纳入势场障碍物的最小定位质量（过滤极低质量单射线鬼影）
_GOAL_CLEAR_RADIUS_M = 0.90     # 目标点周围免排斥半径 (m，防止自身目标或邻近误检把船推离终点)
_STALL_TIMEOUT_S = 6.0          # 进度停滞触发脱困兜底的时长 (s)
_STALL_MIN_MOVE_M = 0.20        # 停滞判据：该时长内净位移小于此值 (m)
_IGNORE_CLASS_IDS = ()          # 忽略不作为障碍物的 class_id 列表（例如目标自身或门柱）
_CLASS_RADIUS_M = {             # SAUVC 2027 各类别基础安全半径 (m；加上 r_robot=0.50m 后均比实体多 >=1.05m)
    0: 0.30,  # blue_drump
    1: 0.65,  # blue_stick (0.65+0.50=1.15m)
    2: 0.65,  # gate_green_stick (0.65+0.50=1.15m)
    3: 0.65,  # gate_red_stick (0.65+0.50=1.15m)
    4: 0.30,  # red_drump
    5: 0.65,  # red_stick (0.65+0.50=1.15m)
    6: 1.00,  # yellow_flag (orange avoidance flare: 1.00+0.50=1.50m)
    7: 0.65,  # yellow_stick (0.65+0.50=1.15m)
}
_DEFAULT_OBSTACLE_RADIUS_M = 0.18

# ── 可选提前交接条件（如搜门阶段：前视看到门柱达标即结束 HPF 交接给 gate_passer）──
_STOP_ON_CLASS_IDS = ()         # 触发提前结束的前视检测 class_id 列表（空=禁用）
_STOP_MIN_CONF = 0.50           # 触发提前结束的最小置信度
_STOP_WINDOW = 10               # 滑动窗口帧数
_STOP_MIN_HITS = 4              # 窗口内至少命中帧数


class FieldNavigator:
    """基于在线滚动调和势场（HPF）的避障/转场导航子任务。"""

    def __init__(self, node, params: dict, *, clock=time.monotonic, sleep=time.sleep, early_stop_fn=None):
        self._node = node
        self._params = dict(params or {})
        self._clock = clock
        self._sleep = sleep
        self._early_stop_fn = early_stop_fn
        self._logger = node.get_logger()
        self._stopped = False

        # 目标与超时
        self._target_x = float(self._params.get('target_x', _TARGET_X))
        self._target_y = float(self._params.get('target_y', _TARGET_Y))
        raw_z = self._params.get('target_z', _TARGET_Z)
        self._target_z = float(raw_z) if raw_z is not None else None
        self._arrive_tol_m = max(0.10, float(self._params.get('arrive_tol_m', _ARRIVE_TOL_M)))
        self._timeout_s = max(5.0, float(self._params.get('timeout_s', _TIMEOUT_S)))

        # 航向策略：'tangent'（最快正飞）| 'look_at'（盯住 look_at_xy）| 'keep'（保持 fixed_yaw_deg）
        self._yaw_mode = str(self._params.get('yaw_mode', _YAW_MODE)).strip().lower()
        raw_look = self._params.get('look_at_xy', None)
        self._look_at_xy = (
            (float(raw_look[0]), float(raw_look[1]))
            if isinstance(raw_look, (list, tuple)) and len(raw_look) >= 2
            else None
        )
        raw_yaw = self._params.get('fixed_yaw_deg', _FIXED_YAW_DEG)
        self._fixed_yaw_deg = float(raw_yaw) if raw_yaw is not None else None
        raw_fast = self._params.get('prefer_fast_yaw', None)
        if raw_fast is True:
            self._yaw_mode = 'tangent'
        elif raw_fast is False:
            self._yaw_mode = 'look_at' if self._look_at_xy is not None else 'keep'
        raw_end_yaw = self._params.get('end_yaw_deg', _END_YAW_DEG)
        self._end_yaw_deg = float(raw_end_yaw) if raw_end_yaw is not None else None
        self._end_yaw_timeout_s = max(
            3.0, float(self._params.get('end_yaw_timeout_s', _END_YAW_TIMEOUT_S))
        )

        # 调和势场参数
        self._win_size_m = max(4.0, float(self._params.get('win_size_m', _WIN_SIZE_M)))
        self._resolution_m = max(0.10, float(self._params.get('resolution_m', _RESOLUTION_M)))
        self._robot_radius_m = max(0.10, float(self._params.get('robot_radius_m', _ROBOT_RADIUS_M)))
        self._adaptive_inflation = bool(
            self._params.get('adaptive_inflation', _ADAPTIVE_INFLATION)
        )
        self._k_sigma = max(0.0, float(self._params.get('k_sigma', _K_SIGMA)))
        self._max_extra_inflate_m = max(
            0.0, float(self._params.get('max_extra_inflate_m', _MAX_EXTRA_INFLATE_M))
        )
        self._step_dist_m = max(0.20, float(self._params.get('step_dist_m', _STEP_DIST_M)))
        self._decel_dist_m = max(
            0.0, float(self._params.get('decel_dist_m', _DECEL_DIST_M))
        )
        self._min_step_dist_m = max(
            0.10, float(self._params.get('min_step_dist_m', _MIN_STEP_DIST_M))
        )
        self._arrive_settle_s = max(
            0.0, float(self._params.get('arrive_settle_s', _ARRIVE_SETTLE_S))
        )
        self._replan_period_s = max(
            0.05, float(self._params.get('replan_period_s', _REPLAN_PERIOD_S))
        )
        self._step_timeout_s = max(
            0.5, float(self._params.get('step_timeout_s', _STEP_TIMEOUT_S))
        )
        self._max_iter = max(100, int(self._params.get('max_iter', _MAX_ITER)))

        # 可选边界 [xmin, xmax, ymin, ymax]（odom 显式覆盖优先，否则按 pool_bounds_map 自动转 odom）
        raw_bounds = self._params.get('bounds_xy', None)
        self._bounds_xy = (
            tuple(float(v) for v in raw_bounds)
            if isinstance(raw_bounds, (list, tuple)) and len(raw_bounds) == 4
            else None
        )
        raw_map_bounds = self._params.get('pool_bounds_map', _POOL_BOUNDS_MAP)
        self._pool_bounds_map = (
            tuple(float(v) for v in raw_map_bounds)
            if isinstance(raw_map_bounds, (list, tuple)) and len(raw_map_bounds) == 4
            else None
        )
        self._planner_mode = str(self._params.get('planner_mode', _PLANNER_MODE)).strip().lower()
        self._repulsion_power = max(2.0, float(self._params.get('repulsion_power', _REPULSION_POWER)))
        self._repulsion_range_m = max(0.3, float(self._params.get('repulsion_range_m', _REPULSION_RANGE_M)))
        self._wall_repulsion_range_m = max(
            0.3, float(self._params.get('wall_repulsion_range_m', _WALL_REPULSION_RANGE_M))
        )
        self._repulsion_gain = max(0.0, float(self._params.get('repulsion_gain', _REPULSION_GAIN)))
        self._ignore_bumped_flares = bool(
            self._params.get('ignore_bumped_flares', _IGNORE_BUMPED_FLARES)
        )

        # 障碍物过滤
        self._obstacle_max_age_s = max(
            0.0, float(self._params.get('obstacle_max_age_s', _OBSTACLE_MAX_AGE_S))
        )
        self._min_obstacle_conf = float(
            self._params.get('min_obstacle_conf', _MIN_OBSTACLE_CONF)
        )
        self._min_obstacle_quality = float(
            self._params.get('min_obstacle_quality', _MIN_OBSTACLE_QUALITY)
        )
        self._goal_clear_radius_m = max(
            0.0, float(self._params.get('goal_clear_radius_m', _GOAL_CLEAR_RADIUS_M))
        )
        self._stall_timeout_s = max(
            1.0, float(self._params.get('stall_timeout_s', _STALL_TIMEOUT_S))
        )
        self._stall_min_move_m = max(
            0.05, float(self._params.get('stall_min_move_m', _STALL_MIN_MOVE_M))
        )
        self._ignore_class_ids = {
            int(c) for c in self._params.get('ignore_class_ids', _IGNORE_CLASS_IDS)
        }
        # 保守先验障碍圈：当指定 class_id（如共线零视差的橘黄旗 cid=6）尚无高质量视觉定位时，
        # 先按噪声先验坐标生成虚拟斥力/切线圆，视觉锁定后自动平滑交接给实测位置。
        self._prior_obstacles = self._parse_prior_obstacles(
            self._params.get('prior_obstacles', ())
        )
        self._keep_prior_with_visual = bool(
            self._params.get('keep_prior_with_visual', False)
        )
        self._keep_prior_cids = {
            int(item['class_id'])
            for item in (self._params.get('prior_obstacles', ()) or ())
            if isinstance(item, dict) and item.get('keep_with_visual') and 'class_id' in item
        }
        self._prior_override_quality = float(
            self._params.get('prior_override_quality', 0.35)
        )

        # 提前交接条件
        self._stop_on_class_ids = {
            int(c) for c in self._params.get('stop_on_class_ids', _STOP_ON_CLASS_IDS)
        }
        self._stop_min_conf = float(self._params.get('stop_min_conf', _STOP_MIN_CONF))
        self._stop_window = max(1, int(self._params.get('stop_window', _STOP_WINDOW)))
        self._stop_min_hits = max(1, int(self._params.get('stop_min_hits', _STOP_MIN_HITS)))

        # 运行时状态与订阅
        self._lock = threading.RLock()
        self._latest_objects: list = []
        self._latest_objects_rx_t: float = 0.0
        self._origin: tuple[float, float, float] | None = None  # (ox, oy, oyaw_deg)
        self._stop_windows = {
            'front_left': deque(maxlen=self._stop_window),
            'front_right': deque(maxlen=self._stop_window),
        }

        self._subs = []
        self._reuse_node_objects = hasattr(node, '_tracked_objects_lock') and hasattr(
            node, '_tracked_objects'
        )
        if not self._reuse_node_objects:
            self._subs.append(node.create_subscription(
                ObjectPositionArray,
                '/perception/objects',
                self._objects_cb,
                10,
            ))
        if not callable(getattr(node, 'map_to_odom', None)):
            self._subs.append(node.create_subscription(
                PoseInfo,
                '/basic_motion/pose_info',
                self._pose_info_cb,
                10,
            ))
        if self._stop_on_class_ids:
            for cam in ('front_left', 'front_right'):
                self._subs.append(node.create_subscription(
                    DetectionArray,
                    f'/perception/detection/{cam}',
                    lambda msg, c=cam: self._det_cb(c, msg),
                    10,
                ))

        self._logger.info(
            f'FieldNavigator created: target=({self._target_x:.2f}, {self._target_y:.2f}), '
            f'win={self._win_size_m:.1f}m@{self._resolution_m:.2f}m, '
            f'r_robot={self._robot_radius_m:.2f}m, adaptive={self._adaptive_inflation}, '
            f'yaw_mode={self._yaw_mode}'
        )

    # ── ROS 回调 ────────────────────────────────────────────────────────────

    def _objects_cb(self, msg: ObjectPositionArray) -> None:
        with self._lock:
            self._latest_objects = list(msg.objects)
            self._latest_objects_rx_t = self._clock()

    def _pose_info_cb(self, msg: PoseInfo) -> None:
        with self._lock:
            self._origin = (
                float(msg.origin_x),
                float(msg.origin_y),
                float(msg.origin_yaw),
            )

    def _det_cb(self, camera_name: str, msg: DetectionArray) -> None:
        hit = any(
            int(d.class_id) in self._stop_on_class_ids
            and float(d.confidence) >= self._stop_min_conf
            for d in msg.detections
        )
        with self._lock:
            if camera_name in self._stop_windows:
                self._stop_windows[camera_name].append(1 if hit else 0)

    # ── 辅助方法 ────────────────────────────────────────────────────────────

    def _is_cancelled(self) -> bool:
        return bool(self._stopped or getattr(self._node, 'stopped', False))

    def _stop_condition_met(self) -> bool:
        if not self._stop_on_class_ids:
            return False
        with self._lock:
            return any(
                sum(w) >= self._stop_min_hits for w in self._stop_windows.values()
            )

    def _current_xy(self) -> tuple[float, float]:
        pose = getattr(self._node, '_robot_pose', None)
        if pose is not None and len(pose) >= 2:
            return float(pose[0]), float(pose[1])
        return float(self._node._cmd_x), float(self._node._cmd_y)

    def _map_to_odom_xy(self, wx: float, wy: float) -> tuple[float, float]:
        map_to_odom = getattr(self._node, 'map_to_odom', None)
        if callable(map_to_odom):
            res = map_to_odom(wx, wy)
            if res is not None:
                return float(res[0]), float(res[1])
        with self._lock:
            origin = self._origin
        if origin is None:
            return float(wx), float(wy)
        ox, oy, oyaw_deg = origin
        dx = float(wx) - ox
        dy = float(wy) - oy
        rad = math.radians(oyaw_deg)
        c, s = math.cos(rad), math.sin(rad)
        return (c * dx + s * dy, -s * dx + c * dy)

    def _effective_ignore_class_ids(self) -> set[int]:
        ignored = set(self._ignore_class_ids)
        if self._ignore_bumped_flares:
            state = getattr(self._node, 'mission_state', None)
            if isinstance(state, dict):
                lock = getattr(self._node, '_mission_state_lock', None)
                if lock is not None:
                    with lock:
                        bumped = list(state.get('bumped_flare_cids') or ())
                else:
                    bumped = list(state.get('bumped_flare_cids') or ())
                for c in bumped:
                    ignored.add(int(c))
        return ignored

    def _effective_bounds_xy(self) -> tuple[float, float, float, float] | None:
        if self._bounds_xy is not None:
            return self._bounds_xy
        if self._pool_bounds_map is None:
            return None
        with self._lock:
            has_origin = (self._origin is not None) or callable(getattr(self._node, 'map_to_odom', None))
        if not has_origin:
            return None
        mx0, mx1, my0, my1 = self._pool_bounds_map
        corners = (
            self._map_to_odom_xy(mx0, my0),
            self._map_to_odom_xy(mx0, my1),
            self._map_to_odom_xy(mx1, my0),
            self._map_to_odom_xy(mx1, my1),
        )
        xs = [c[0] for c in corners]
        ys = [c[1] for c in corners]
        return (min(xs), max(xs), min(ys), max(ys))

    @staticmethod
    def _parse_prior_obstacles(raw) -> list[FieldObstacle]:
        out: list[FieldObstacle] = []
        if not raw:
            return out
        for item in raw:
            if not isinstance(item, dict):
                continue
            try:
                x = float(item['x'])
                y = float(item['y'])
                r = float(item.get('radius', 1.35))
                cid = int(item.get('class_id', 6))
            except (KeyError, TypeError, ValueError):
                continue
            if math.isfinite(x) and math.isfinite(y) and r > 0.0:
                out.append(FieldObstacle(
                    x=x, y=y, radius=r, quality=1.0, residual_m=0.0,
                    class_id=cid, label=f'prior_{cid}',
                ))
        return out

    def _snapshot_obstacles(self) -> list[FieldObstacle]:
        now = self._clock()
        objs: list = []
        rx_t = 0.0
        if getattr(self, '_reuse_node_objects', False):
            with self._node._tracked_objects_lock:
                snap = self._node._tracked_objects
            if snap is not None:
                rx_t, objs = float(snap[0]), list(snap[1])
        else:
            with self._lock:
                objs = list(self._latest_objects)
                rx_t = self._latest_objects_rx_t
        if self._obstacle_max_age_s > 0.0 and rx_t > 0.0 and (now - rx_t) > self._obstacle_max_age_s:
            objs = []

        ignored_cids = self._effective_ignore_class_ids()
        result: list[FieldObstacle] = []
        visual_good_cids: set[int] = set()
        for obj in objs:
            cid = int(obj.class_id)
            if cid in ignored_cids:
                continue
            if float(obj.confidence) < self._min_obstacle_conf:
                continue
            quality = float(getattr(obj, 'localization_quality', 1.0))
            if quality < self._min_obstacle_quality:
                continue
            ox, oy = self._map_to_odom_xy(float(obj.world_x), float(obj.world_y))
            if not (math.isfinite(ox) and math.isfinite(oy)):
                continue
            if (self._goal_clear_radius_m > 0.0
                    and math.hypot(ox - self._target_x, oy - self._target_y) <= self._goal_clear_radius_m):
                continue
            if quality >= self._prior_override_quality:
                visual_good_cids.add(cid)
            radius = _CLASS_RADIUS_M.get(cid, _DEFAULT_OBSTACLE_RADIUS_M)
            result.append(FieldObstacle(
                x=ox,
                y=oy,
                radius=radius,
                quality=quality,
                residual_m=float(getattr(obj, 'ray_residual_m', 0.0)),
                class_id=cid,
                label=str(getattr(obj, 'class_name', '')),
            ))
        # 对尚无高质量视觉定位的先验障碍（如正前方共线橘黄旗），自动补入保守先验绕行圈；
        # 若开启 keep_prior_with_visual 或条目指定 keep_with_visual，则与视觉估计圆取并集同时避让
        best_orange_vis = max(
            (o for o in result if o.class_id == 6),
            key=lambda o: o.quality,
            default=None,
        )
        if best_orange_vis is not None and callable(getattr(self._node, 'update_mission_state', None)):
            state = getattr(self._node, 'mission_state', None)
            prev_vis = None
            if isinstance(state, dict):
                lock = getattr(self._node, '_mission_state_lock', None)
                if lock is not None:
                    with lock:
                        prev_vis = state.get('orange_obstacle_visual_odom')
                else:
                    prev_vis = state.get('orange_obstacle_visual_odom')
            should_update = (
                not isinstance(prev_vis, (list, tuple))
                or len(prev_vis) < 3
                or (best_orange_vis.quality - float(prev_vis[2])) >= 0.05
                or math.hypot(best_orange_vis.x - float(prev_vis[0]), best_orange_vis.y - float(prev_vis[1])) >= 0.15
            )
            if should_update:
                self._node.update_mission_state(
                    orange_obstacle_visual_odom=[
                        round(float(best_orange_vis.x), 3),
                        round(float(best_orange_vis.y), 3),
                        round(float(best_orange_vis.quality), 3),
                        round(float(best_orange_vis.residual_m), 3),
                    ]
                )

        for pob in self._prior_obstacles:
            if pob.class_id in ignored_cids:
                continue
            if (
                pob.class_id in visual_good_cids
                and not self._keep_prior_with_visual
                and pob.class_id not in self._keep_prior_cids
            ):
                continue
            if (self._goal_clear_radius_m > 0.0
                    and math.hypot(pob.x - self._target_x, pob.y - self._target_y) <= self._goal_clear_radius_m):
                continue
            result.append(pob)
        return result

    # ── 主执行入口 ──────────────────────────────────────────────────────────

    def execute(self) -> bool:
        """执行在线滚动调和势场导航直到到达目标点或满足提前交接条件。"""
        fixed_z = (
            self._target_z
            if self._target_z is not None
            else float(getattr(self._node, '_cmd_z', 1.2))
        )
        hold_yaw = (
            self._fixed_yaw_deg
            if self._fixed_yaw_deg is not None
            else float(getattr(self._node, '_cmd_yaw', 0.0))
        )
        goal_xy = (self._target_x, self._target_y)
        start_t = self._clock()
        step_count = 0
        last_log_t = 0.0
        arrived_since: float | None = None
        last_cmd_yaw = hold_yaw
        stall_anchor = self._current_xy()
        stall_anchor_t = start_t
        stall_level = 0  # 0=normal, 1=shrink inflation, 2=direct straight escape

        while not self._is_cancelled():
            tick = self._clock()
            if tick - start_t >= self._timeout_s:
                self._logger.warn(
                    f'FieldNavigator: timeout after {self._timeout_s:.1f}s '
                    f'at {self._current_xy()}'
                )
                return False

            if self._stop_condition_met():
                rx, ry = self._current_xy()
                self._logger.info(
                    f'FieldNavigator: early stop triggered by classes '
                    f'{sorted(self._stop_on_class_ids)} at ({rx:.2f}, {ry:.2f})'
                )
                return True

            if callable(self._early_stop_fn) and self._early_stop_fn():
                rx, ry = self._current_xy()
                self._logger.info(
                    f'FieldNavigator: early stop triggered by callback at ({rx:.2f}, {ry:.2f})'
                )
                return True

            rx, ry = self._current_xy()
            dist = math.hypot(goal_xy[0] - rx, goal_xy[1] - ry)
            if dist <= self._arrive_tol_m:
                if arrived_since is None:
                    arrived_since = tick
                arr_axes = (
                    'xyzrz'
                    if (self._yaw_mode in ('tangent', 'look_at') or self._fixed_yaw_deg is not None)
                    else 'xyz'
                )
                self._node._send_action_goal(
                    BasicMotion.Goal.SET,
                    [goal_xy[0], goal_xy[1], fixed_z, last_cmd_yaw],
                    arr_axes,
                    timeout=self._step_timeout_s,
                    quiet=True,
                    update_only=True,
                )
                if (tick - arrived_since) >= self._arrive_settle_s:
                    self._logger.info(
                        f'FieldNavigator: reached goal ({goal_xy[0]:.2f}, {goal_xy[1]:.2f}) '
                        f'in {step_count} replans ({tick - start_t:.1f}s)'
                    )
                    self._node._cmd_x = goal_xy[0]
                    self._node._cmd_y = goal_xy[1]
                    self._node._cmd_z = fixed_z
                    if self._end_yaw_deg is not None and not self._is_cancelled():
                        self._logger.info(
                            f'FieldNavigator: aligning end_yaw -> {self._end_yaw_deg:.1f}°'
                        )
                        try:
                            self._node._send_action_goal(
                                BasicMotion.Goal.SET,
                                [goal_xy[0], goal_xy[1], fixed_z, self._end_yaw_deg],
                                'rz',
                                timeout=self._end_yaw_timeout_s,
                                tolerance=(0.45, 0.45, 0.15, 10.0),
                            )
                        except TypeError:
                            self._node._send_action_goal(
                                BasicMotion.Goal.SET,
                                [goal_xy[0], goal_xy[1], fixed_z, self._end_yaw_deg],
                                'rz',
                                timeout=self._end_yaw_timeout_s,
                            )
                        self._node._cmd_yaw = self._end_yaw_deg
                    return True
                elapsed = self._clock() - tick
                if elapsed < self._replan_period_s:
                    self._sleep(self._replan_period_s - elapsed)
                continue
            arrived_since = None

            # 末端减速斜坡：距终点 < decel_dist_m 时线性缩短前瞻步长，平滑降速防超调
            if self._decel_dist_m > 1e-3 and dist < self._decel_dist_m:
                taper = dist / self._decel_dist_m
                eff_step = min(dist, max(self._min_step_dist_m, self._step_dist_m * taper))
            else:
                eff_step = min(dist, self._step_dist_m)

            # Stall-escape monitor: if ghost obstacles trap the AUV inside the local
            # window, progressively relax inflation (level 1) then step straight (level 2).
            if math.hypot(rx - stall_anchor[0], ry - stall_anchor[1]) >= self._stall_min_move_m:
                stall_anchor = (rx, ry)
                stall_anchor_t = tick
                if stall_level > 0:
                    self._logger.info('FieldNavigator: progress resumed -> restoring normal HPF inflation')
                    stall_level = 0
            elif tick - stall_anchor_t >= self._stall_timeout_s:
                stall_level = min(2, stall_level + 1)
                stall_anchor = (rx, ry)
                stall_anchor_t = tick
                self._logger.warn(
                    f'FieldNavigator: stall detected at ({rx:.2f},{ry:.2f}) -> '
                    f'escape level={stall_level} (1=shrink inflation, 2=straight fallback)'
                )

            obstacles = self._snapshot_obstacles()
            if stall_level >= 2:
                ux, uy = (goal_xy[0] - rx) / max(dist, 1e-6), (goal_xy[1] - ry) / max(dist, 1e-6)
                nx, ny = rx + ux * eff_step, ry + uy * eff_step
                tan_yaw = (math.degrees(math.atan2(uy, ux)) + 180.0) % 360.0 - 180.0
                plan = {'next_xy': (nx, ny), 'tangent_yaw_deg': tan_yaw, 'solve_ms': 0.0, 'iterations': 0}
            else:
                eff_robot_r = self._robot_radius_m * (0.75 if stall_level == 1 else 1.0)
                eff_extra = self._max_extra_inflate_m * (0.35 if stall_level == 1 else 1.0)
                eff_obs = (
                    [o for o in obstacles if o.quality >= max(0.30, self._min_obstacle_quality)]
                    if stall_level == 1 else obstacles
                )
                plan = plan_next_waypoint(
                    (rx, ry),
                    goal_xy,
                    eff_obs,
                    step_dist=eff_step,
                    win_size=self._win_size_m,
                    resolution=self._resolution_m,
                    robot_radius=eff_robot_r,
                    adaptive_inflation=self._adaptive_inflation and (stall_level == 0),
                    k_sigma=self._k_sigma,
                    max_extra_inflate=eff_extra,
                    bounds_xy=self._effective_bounds_xy(),
                    max_iter=self._max_iter,
                    planner_mode=self._planner_mode,
                    repulsion_power=self._repulsion_power,
                    repulsion_range_m=self._repulsion_range_m,
                    wall_repulsion_range_m=self._wall_repulsion_range_m,
                    repulsion_gain=self._repulsion_gain,
                )
            nx, ny = plan['next_xy']
            if self._yaw_mode == 'tangent':
                cmd_yaw = last_cmd_yaw if dist <= 0.8 else plan['tangent_yaw_deg']
                last_cmd_yaw = cmd_yaw
                axes = 'xyzrz'
            elif self._yaw_mode == 'look_at' and self._look_at_xy is not None:
                lx, ly = self._look_at_xy
                if math.hypot(lx - rx, ly - ry) >= 0.30:
                    cmd_yaw = (math.degrees(math.atan2(ly - ry, lx - rx)) + 180.0) % 360.0 - 180.0
                else:
                    cmd_yaw = last_cmd_yaw
                last_cmd_yaw = cmd_yaw
                axes = 'xyzrz'
            else:
                cmd_yaw = hold_yaw
                axes = 'xyzrz' if self._fixed_yaw_deg is not None else 'xyz'

            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [nx, ny, fixed_z, cmd_yaw],
                axes,
                timeout=self._step_timeout_s,
                quiet=True,
                update_only=True,
            )
            if not ok:
                self._logger.warn(f'FieldNavigator: SET failed: {msg}')
            else:
                self._node._cmd_x = nx
                self._node._cmd_y = ny
                self._node._cmd_z = fixed_z
                if axes == 'xyzrz':
                    self._node._cmd_yaw = cmd_yaw

            step_count += 1
            if tick - last_log_t >= 2.0 or step_count == 1:
                last_log_t = tick
                self._logger.info(
                    f'FieldNavigator: step={step_count} pose=({rx:.2f},{ry:.2f}) '
                    f'next=({nx:.2f},{ny:.2f}) dist={dist:.2f}m obs={len(obstacles)} '
                    f'solve={plan["solve_ms"]:.1f}ms({plan["iterations"]}it)'
                )

            elapsed = self._clock() - tick
            if elapsed < self._replan_period_s:
                self._sleep(self._replan_period_s - elapsed)

        return False

    def stop(self) -> None:
        self._stopped = True

    def destroy(self) -> None:
        self._stopped = True
        for sub in self._subs:
            self._node.destroy_subscription(sub)
        self._subs.clear()
        self._logger.info('FieldNavigator destroyed')


class ObstacleFieldTracker:
    """Reusable online HPF obstacle tracker + receding-horizon step planner.

    Intended for embedding inside long-transit stages of existing tasks
    (``DrumApproacher``, ``FlareBumper``, ``SurfacingZone``) without replacing
    their close-range visual alignment or terminal actions.
    """

    def __init__(
        self,
        node,
        params: dict,
        *,
        default_ignore_class_ids: tuple[int, ...] = (),
        default_inherit_orange: bool = False,
        clock=time.monotonic,
    ) -> None:
        self._node = node
        self._clock = clock
        self._lock = threading.RLock()
        self._latest_objects: list = []
        self._latest_objects_rx_t: float = 0.0
        self._origin: tuple[float, float, float] | None = None

        p = params or {}
        self._win_size_m = max(4.0, float(p.get('field_win_size_m', _WIN_SIZE_M)))
        self._resolution_m = max(0.10, float(p.get('field_resolution_m', _RESOLUTION_M)))
        self._robot_radius_m = max(0.10, float(p.get('field_robot_radius_m', _ROBOT_RADIUS_M)))
        self._adaptive_inflation = bool(p.get('field_adaptive_inflation', _ADAPTIVE_INFLATION))
        self._k_sigma = max(0.0, float(p.get('field_k_sigma', _K_SIGMA)))
        self._max_extra_inflate_m = max(0.0, float(p.get('field_max_extra_inflate_m', _MAX_EXTRA_INFLATE_M)))
        self._replan_period_s = max(0.05, float(p.get('field_replan_period_s', _REPLAN_PERIOD_S)))
        self._decel_dist_m = max(0.0, float(p.get('field_decel_dist_m', _DECEL_DIST_M)))
        self._max_iter = max(100, int(p.get('field_max_iter', _MAX_ITER)))
        self._obstacle_max_age_s = max(0.0, float(p.get('field_obstacle_max_age_s', _OBSTACLE_MAX_AGE_S)))
        self._min_obstacle_conf = float(p.get('field_min_obstacle_conf', _MIN_OBSTACLE_CONF))
        self._min_obstacle_quality = float(p.get('field_min_obstacle_quality', _MIN_OBSTACLE_QUALITY))
        self._goal_clear_radius_m = max(0.0, float(p.get('field_goal_clear_radius_m', _GOAL_CLEAR_RADIUS_M)))
        self._stall_timeout_s = max(1.0, float(p.get('field_stall_timeout_s', _STALL_TIMEOUT_S)))
        self._stall_min_move_m = max(0.05, float(p.get('field_stall_min_move_m', _STALL_MIN_MOVE_M)))
        self._stall_anchor: tuple[float, float] | None = None
        self._stall_anchor_t: float = 0.0
        self._stall_level: int = 0

        raw_ignore = p.get('field_ignore_class_ids', default_ignore_class_ids)
        self._ignore_class_ids = {int(c) for c in (raw_ignore or ())}
        raw_priors = p.get('field_prior_obstacles', p.get('prior_obstacles', ()))
        self._prior_obstacles = FieldNavigator._parse_prior_obstacles(raw_priors)
        self._keep_prior_with_visual = bool(
            p.get('field_keep_prior_with_visual', p.get('keep_prior_with_visual', False))
        )
        self._keep_prior_cids = {
            int(item['class_id'])
            for item in (raw_priors or ())
            if isinstance(item, dict) and item.get('keep_with_visual') and 'class_id' in item
        }
        self._prior_override_quality = float(
            p.get('field_prior_override_quality', p.get('prior_override_quality', 0.35))
        )
        self._inherit_orange_obstacle = bool(
            p.get('field_inherit_orange_obstacle', default_inherit_orange)
        )

        raw_bounds = p.get('field_bounds_xy', None)
        self._bounds_xy = (
            tuple(float(v) for v in raw_bounds)
            if isinstance(raw_bounds, (list, tuple)) and len(raw_bounds) == 4
            else None
        )
        raw_map_bounds = p.get('field_pool_bounds_map', p.get('pool_bounds_map', _POOL_BOUNDS_MAP))
        self._pool_bounds_map = (
            tuple(float(v) for v in raw_map_bounds)
            if isinstance(raw_map_bounds, (list, tuple)) and len(raw_map_bounds) == 4
            else None
        )
        self._planner_mode = str(
            p.get('field_planner_mode', p.get('planner_mode', _PLANNER_MODE))
        ).strip().lower()
        self._repulsion_power = max(
            2.0, float(p.get('field_repulsion_power', p.get('repulsion_power', _REPULSION_POWER)))
        )
        self._repulsion_range_m = max(
            0.3, float(p.get('field_repulsion_range_m', p.get('repulsion_range_m', _REPULSION_RANGE_M)))
        )
        self._wall_repulsion_range_m = max(
            0.3, float(p.get('field_wall_repulsion_range_m', p.get('wall_repulsion_range_m', _WALL_REPULSION_RANGE_M)))
        )
        self._repulsion_gain = max(
            0.0, float(p.get('field_repulsion_gain', p.get('repulsion_gain', _REPULSION_GAIN)))
        )
        self._ignore_bumped_flares = bool(
            p.get('field_ignore_bumped_flares', p.get('ignore_bumped_flares', _IGNORE_BUMPED_FLARES))
        )

        self._last_plan_t: float = -1e9
        self._last_plan: dict | None = None
        self._subs = []
        self._reuse_node_objects = hasattr(node, '_tracked_objects_lock') and hasattr(
            node, '_tracked_objects'
        )
        if not self._reuse_node_objects:
            self._subs.append(
                node.create_subscription(ObjectPositionArray, '/perception/objects', self._objects_cb, 10)
            )
        if not callable(getattr(node, 'map_to_odom', None)):
            self._subs.append(
                node.create_subscription(PoseInfo, '/basic_motion/pose_info', self._pose_info_cb, 10)
            )

    def _objects_cb(self, msg: ObjectPositionArray) -> None:
        with self._lock:
            self._latest_objects = list(msg.objects)
            self._latest_objects_rx_t = self._clock()

    def _pose_info_cb(self, msg: PoseInfo) -> None:
        with self._lock:
            self._origin = (float(msg.origin_x), float(msg.origin_y), float(msg.origin_yaw))

    def _map_to_odom_xy(self, wx: float, wy: float) -> tuple[float, float]:
        map_to_odom = getattr(self._node, 'map_to_odom', None)
        if callable(map_to_odom):
            res = map_to_odom(wx, wy)
            if res is not None:
                return float(res[0]), float(res[1])
        with self._lock:
            origin = self._origin
        if origin is None:
            return float(wx), float(wy)
        ox, oy, oyaw_deg = origin
        dx, dy = float(wx) - ox, float(wy) - oy
        rad = math.radians(oyaw_deg)
        c, s = math.cos(rad), math.sin(rad)
        return (c * dx + s * dy, -s * dx + c * dy)

    def _effective_ignore_class_ids(self) -> set[int]:
        ignored = set(self._ignore_class_ids)
        if self._ignore_bumped_flares:
            state = getattr(self._node, 'mission_state', None)
            if isinstance(state, dict):
                lock = getattr(self._node, '_mission_state_lock', None)
                if lock is not None:
                    with lock:
                        bumped = list(state.get('bumped_flare_cids') or ())
                else:
                    bumped = list(state.get('bumped_flare_cids') or ())
                for c in bumped:
                    ignored.add(int(c))
        return ignored

    def _effective_bounds_xy(self) -> tuple[float, float, float, float] | None:
        if self._bounds_xy is not None:
            return self._bounds_xy
        if self._pool_bounds_map is None:
            return None
        with self._lock:
            has_origin = (self._origin is not None) or callable(getattr(self._node, 'map_to_odom', None))
        if not has_origin:
            return None
        mx0, mx1, my0, my1 = self._pool_bounds_map
        corners = (
            self._map_to_odom_xy(mx0, my0),
            self._map_to_odom_xy(mx0, my1),
            self._map_to_odom_xy(mx1, my0),
            self._map_to_odom_xy(mx1, my1),
        )
        xs = [c[0] for c in corners]
        ys = [c[1] for c in corners]
        return (min(xs), max(xs), min(ys), max(ys))

    def snapshot_obstacles(self, goal_xy: tuple[float, float]) -> list[FieldObstacle]:
        now = self._clock()
        objs: list = []
        rx_t = 0.0
        if getattr(self, '_reuse_node_objects', False):
            with self._node._tracked_objects_lock:
                snap = self._node._tracked_objects
            if snap is not None:
                rx_t, objs = float(snap[0]), list(snap[1])
        else:
            with self._lock:
                objs = list(self._latest_objects)
                rx_t = self._latest_objects_rx_t
        if self._obstacle_max_age_s > 0.0 and rx_t > 0.0 and (now - rx_t) > self._obstacle_max_age_s:
            objs = []

        gx, gy = float(goal_xy[0]), float(goal_xy[1])
        ignored_cids = self._effective_ignore_class_ids()
        result: list[FieldObstacle] = []
        visual_cids: set[int] = set()
        visual_good_cids: set[int] = set()
        for obj in objs:
            cid = int(obj.class_id)
            if cid in ignored_cids:
                continue
            if float(obj.confidence) < self._min_obstacle_conf:
                continue
            quality = float(getattr(obj, 'localization_quality', 1.0))
            if quality < self._min_obstacle_quality:
                continue
            ox, oy = self._map_to_odom_xy(float(obj.world_x), float(obj.world_y))
            if not (math.isfinite(ox) and math.isfinite(oy)):
                continue
            if self._goal_clear_radius_m > 0.0 and math.hypot(ox - gx, oy - gy) <= self._goal_clear_radius_m:
                continue
            visual_cids.add(cid)
            if quality >= self._prior_override_quality:
                visual_good_cids.add(cid)
            result.append(FieldObstacle(
                x=ox,
                y=oy,
                radius=_CLASS_RADIUS_M.get(cid, _DEFAULT_OBSTACLE_RADIUS_M),
                quality=quality,
                residual_m=float(getattr(obj, 'ray_residual_m', 0.0)),
                class_id=cid,
                label=str(getattr(obj, 'class_name', '')),
            ))

        for pob in self._prior_obstacles:
            if pob.class_id in ignored_cids:
                continue
            if (
                pob.class_id in visual_good_cids
                and not self._keep_prior_with_visual
                and pob.class_id not in self._keep_prior_cids
            ):
                continue
            if self._goal_clear_radius_m > 0.0 and math.hypot(pob.x - gx, pob.y - gy) <= self._goal_clear_radius_m:
                continue
            result.append(pob)

        if self._inherit_orange_obstacle and 6 not in ignored_cids:
            state = getattr(self._node, 'mission_state', None)
            prior_o = None
            vis_o = None
            if isinstance(state, dict):
                lock = getattr(self._node, '_mission_state_lock', None)
                if lock is not None:
                    with lock:
                        prior_o = state.get('orange_obstacle_prior_odom')
                        vis_o = state.get('orange_obstacle_visual_odom')
                else:
                    prior_o = state.get('orange_obstacle_prior_odom')
                    vis_o = state.get('orange_obstacle_visual_odom')

            if isinstance(prior_o, (list, tuple)) and len(prior_o) >= 2:
                try:
                    px = float(prior_o[0])
                    py = float(prior_o[1])
                    pr = float(prior_o[2]) if len(prior_o) >= 3 else 2.25
                except (TypeError, ValueError):
                    px = py = pr = float('nan')
                if math.isfinite(px) and math.isfinite(py) and pr > 0.0:
                    dup = any(
                        pob.class_id == 6 and math.hypot(pob.x - px, pob.y - py) < 0.15
                        for pob in self._prior_obstacles
                    )
                    in_goal = (
                        self._goal_clear_radius_m > 0.0
                        and math.hypot(px - gx, py - gy) <= self._goal_clear_radius_m
                    )
                    if not dup and not in_goal:
                        result.append(FieldObstacle(
                            x=px,
                            y=py,
                            radius=pr,
                            quality=1.0,
                            residual_m=0.0,
                            class_id=6,
                            label='mission_prior_6',
                        ))

            if 6 not in visual_cids and isinstance(vis_o, (list, tuple)) and len(vis_o) >= 2:
                try:
                    vx = float(vis_o[0])
                    vy = float(vis_o[1])
                    vq = float(vis_o[2]) if len(vis_o) >= 3 else 0.5
                    vres = float(vis_o[3]) if len(vis_o) >= 4 else 0.0
                except (TypeError, ValueError):
                    vx = vy = vq = vres = float('nan')
                if math.isfinite(vx) and math.isfinite(vy) and math.isfinite(vq):
                    in_goal = (
                        self._goal_clear_radius_m > 0.0
                        and math.hypot(vx - gx, vy - gy) <= self._goal_clear_radius_m
                    )
                    if not in_goal:
                        result.append(FieldObstacle(
                            x=vx,
                            y=vy,
                            radius=_CLASS_RADIUS_M.get(6, 1.00),
                            quality=vq,
                            residual_m=vres,
                            class_id=6,
                            label='mission_mem_6',
                        ))
        return result

    def plan_step(
        self,
        robot_xy: tuple[float, float],
        goal_xy: tuple[float, float],
        step_dist: float,
    ) -> tuple[float, float, float, int]:
        """Return ``(next_x, next_y, tangent_yaw_deg, num_obstacles)``.

        When no relevant obstacles are within the local window, falls back to a
        zero-cost straight-line step toward ``goal_xy``.
        """
        now = self._clock()
        obstacles = self.snapshot_obstacles(goal_xy)
        rx, ry = float(robot_xy[0]), float(robot_xy[1])
        gx, gy = float(goal_xy[0]), float(goal_xy[1])
        dx, dy = gx - rx, gy - ry
        rem = math.hypot(dx, dy)
        if rem < 1e-6:
            return gx, gy, 0.0, len(obstacles)

        # 末端平滑减速：距目标 < decel_dist 时线性缩小步长，防高速冲过头
        if self._decel_dist_m > 1e-3 and rem < self._decel_dist_m:
            eff_step = min(rem, max(_MIN_STEP_DIST_M, step_dist * (rem / self._decel_dist_m)))
        else:
            eff_step = min(rem, step_dist)

        # Fast-path: no active obstacles AND safely away from pool walls -> zero overhead straight step
        half = 0.5 * self._win_size_m + 1.5
        active_obs = [
            ob for ob in obstacles
            if abs(ob.x - rx) <= half and abs(ob.y - ry) <= half
        ]
        eff_bounds = self._effective_bounds_xy()
        near_wall = False
        if eff_bounds is not None:
            bxmin, bxmax, bymin, bymax = eff_bounds
            w_trig = self._wall_repulsion_range_m + self._robot_radius_m + 0.5
            near_wall = (
                (rx - bxmin) < w_trig
                or (bxmax - rx) < w_trig
                or (ry - bymin) < w_trig
                or (bymax - ry) < w_trig
            )
        if not active_obs and not near_wall:
            self._stall_anchor = (rx, ry)
            self._stall_anchor_t = now
            self._stall_level = 0
            tx, ty = rx + (dx / rem) * eff_step, ry + (dy / rem) * eff_step
            yaw = (math.degrees(math.atan2(dy, dx)) + 180.0) % 360.0 - 180.0
            return tx, ty, yaw, 0

        # Stall-escape check when actively dodging obstacles
        if self._stall_anchor is None:
            self._stall_anchor = (rx, ry)
            self._stall_anchor_t = now
        elif math.hypot(rx - self._stall_anchor[0], ry - self._stall_anchor[1]) >= self._stall_min_move_m:
            self._stall_anchor = (rx, ry)
            self._stall_anchor_t = now
            self._stall_level = 0
        elif (now - self._stall_anchor_t) >= self._stall_timeout_s:
            self._stall_level = min(2, self._stall_level + 1)
            self._stall_anchor = (rx, ry)
            self._stall_anchor_t = now
            self._last_plan = None

        if self._stall_level >= 2:
            tx, ty = rx + (dx / rem) * eff_step, ry + (dy / rem) * eff_step
            yaw = (math.degrees(math.atan2(dy, dx)) + 180.0) % 360.0 - 180.0
            return tx, ty, yaw, 0

        if self._last_plan is not None and (now - self._last_plan_t) < self._replan_period_s:
            ang = math.radians(self._last_plan['tangent_yaw_deg'])
            return rx + eff_step * math.cos(ang), ry + eff_step * math.sin(ang), self._last_plan['tangent_yaw_deg'], len(active_obs)

        eff_robot_r = self._robot_radius_m * (0.75 if self._stall_level == 1 else 1.0)
        eff_extra = self._max_extra_inflate_m * (0.35 if self._stall_level == 1 else 1.0)
        eff_obs = (
            [o for o in active_obs if o.quality >= max(0.30, self._min_obstacle_quality)]
            if self._stall_level == 1 else active_obs
        )
        plan = plan_next_waypoint(
            (rx, ry),
            (gx, gy),
            eff_obs,
            step_dist=eff_step,
            win_size=self._win_size_m,
            resolution=self._resolution_m,
            robot_radius=eff_robot_r,
            adaptive_inflation=self._adaptive_inflation and (self._stall_level == 0),
            k_sigma=self._k_sigma,
            max_extra_inflate=eff_extra,
            bounds_xy=eff_bounds,
            max_iter=self._max_iter,
            planner_mode=self._planner_mode,
            repulsion_power=self._repulsion_power,
            repulsion_range_m=self._repulsion_range_m,
            wall_repulsion_range_m=self._wall_repulsion_range_m,
            repulsion_gain=self._repulsion_gain,
        )
        self._last_plan = plan
        self._last_plan_t = now
        nx, ny = plan['next_xy']
        return float(nx), float(ny), float(plan['tangent_yaw_deg']), len(active_obs)

    def destroy(self) -> None:
        for sub in self._subs:
            self._node.destroy_subscription(sub)
        self._subs.clear()
