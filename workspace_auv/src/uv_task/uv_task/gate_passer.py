"""SAUVC 2027 导航穿门子任务 — 左右搜索门 + 前视三角测距对准 Y + BMOVEX 穿门。

对应 SAUVC 2027 规则书 §9.1 Navigation 中的 Gate（宽 150 cm × 高 150 cm，红/绿条纹门柱）。
架构与 WUURC 子任务（``line_follower.py`` / ``arrow_surfacer.py``）一致：仅在
``pass_gate`` 任务执行期间存活，构造函数创建前视双目检测订阅，``destroy()`` 释放所有
订阅，不对其他任务产生副作用。

执行流程：
1. **寻找门**：保持深度、x、yaw 不动，左右左右横向移动搜索，同时前视监视是否识别到门；
   内置滑动窗口滤波器，需在连续 ``filter_window``（默认 10）帧内至少
   ``filter_min_hits``（默认 5）次识别到门才确认找到门；
2. **穿门函数**：
   - 先执行 ``align_observations``（默认 60）次有效观测，每次使用前视双目三角测距计算
     门的 3D 中心点，**全程保持深度与偏航不动、仅对准 y**，每次观测后下发一次非阻塞
     ``wset``（``SET`` + ``axes='y'`` + ``update_only=True``），间隔
     ``align_interval``（默认 0.05 s）；
   - 对准完成后直接执行 ``bmovex``，向前移动 ``pass_distance``（默认 4.0 m）穿门。
"""

from __future__ import annotations

from collections import deque
import math
import threading
import time
from typing import TYPE_CHECKING

from uv_msgs.action import BasicMotion
from uv_msgs.msg import DetectionArray

from uv_task.line_follower import _apply_body_delta
from uv_task.perception_memory import PerceptionMemoryWindow
from uv_task.static_target_filter import StaticTargetFilter
from uv_task.stereo_alignment import triangulate_front

if TYPE_CHECKING:
    from uv_task.task_runner import TaskRunnerNode


# ==========================================================================
# 默认参数（均可在 tasks.json 的 params 中覆盖）
# ==========================================================================

# ── 门的类别配置 ───────────────────────────────────────────────────────────
# 若新模型有单一 gate 类别，将 gate_class_id 设为非负整数即可；
# 默认 -1 表示使用当前 SAUVC 模型（SAUVC_yolo11n_seg.pt / SAUVC_sim52.pt）的
# 红/绿双门柱组合（gate_red_stick=3, gate_green_stick=2）。
_GATE_CLASS_ID = -1
_GATE_RED_CLASS_ID = 3
_GATE_GREEN_CLASS_ID = 2
_REQUIRE_BOTH_POSTS = False
_MIN_CONFIDENCE = 0.50
_PERCEPTION_MAX_AGE = 0.60

# ── 前视双目几何参数（与 docs/frames/extrinsics_reference.md 一致）───────────
_FRONT_IMAGE_WIDTH = 1280
_FRONT_IMAGE_HEIGHT = 960
_FRONT_HFOV_DEG = 57.19
_FRONT_OFFSET_X = 0.23
_FRONT_HALF_BASELINE = 0.05
_FRONT_OFFSET_Z = 0.076
_MIN_TRIANGULATE_DIST = 0.20
_MAX_TRIANGULATE_DIST = 20.0
_MAX_RAY_GAP = 0.80

# ── 搜索阶段参数（左右左右横移 + 10 帧中 5 次命中滤波）──────────────────────
_FILTER_WINDOW = 10          # 滑动窗口帧数
_FILTER_MIN_HITS = 5         # 窗口内至少识别到门的帧数
_INITIAL_OBSERVE_S = 0.60    # 开始横扫前原地观察时长 (s)
_SEARCH_SWEEP = 2.5          # 首轮左右横移幅度 (m)
_SEARCH_EXPAND = 2.5         # 每轮递增幅度 (m)
_SEARCH_ROUNDS = 3           # 左右来回总轮数
_SEARCH_STEP = 0.35          # 横移非阻塞前瞻步长 (m)
_SEARCH_STEP_PERIOD = 0.05   # 搜索循环周期 (s)
_SEARCH_ARRIVE_TOL = 0.20    # 判定到达单段横移端点的容差 (m)
_SEARCH_MIN_Y = -8.0         # 搜索世界系 y 下限 (m)
_SEARCH_MAX_Y = 8.0          # 搜索世界系 y 上限 (m)
_SEARCH_TIMEOUT = 150.0      # 搜索阶段超时 (s)
_YAW_SCAN_ENABLED = True     # 横移前是否先原地左右转头看，快速锁定门的方向
_YAW_SCAN_ANGLE_DEG = 45.0   # 原地左右看偏航角幅度 (deg)
_YAW_SCAN_HOLD_S = 1.5       # 每个转头角度停留观察时长 (s)
_YAW_SCAN_TIMEOUT = 10.0     # 单次转头 SET 超时 (s)
_YAW_SCAN_MIN_HITS = 2       # 转头观察期确认看到门柱的最少命中帧数
# 浑水/漏检降级：整轮横扫未找到门时，前移一段再重新搜索，避免原地直接放弃
_SEARCH_RETRY_ADVANCE_M = 1.0    # 每次降级重搜前移步长 (m，0=禁用)
_SEARCH_RETRY_MAX_ADVANCES = 2   # 最多前移重搜次数（2 次共前移 2.0m）
_SEARCH_RETRY_MOVE_TIMEOUT = 20.0  # 降级前移 WMOVE 超时 (s)
_MIN_PASS_DISTANCE = 2.5         # 扣除前移量后的穿门 bmovex 最小保底距离 (m)

# ── 对准与穿门参数 ─────────────────────────────────────────────────────────
_GATE_HALF_WIDTH = 0.75      # 导航门两柱中心间距的一半 (m，1.5m 宽门 -> 0.75m)，用于单柱推断门中心
_RED_POLE_ON_LEFT = True     # 从出发区看向门时红柱在左侧(-y)、绿柱在右侧(+y)
_ALLOW_SINGLE_POLE_ALIGN = True  # 对准阶段仅见单根门柱时，用固定门宽推断门中心
_ALIGN_PRE_SETTLE_S = 0.0    # 进入 60 次对准前先原地停稳等待时长 (s，tasks.json 默认 0.8s)
_ALIGN_OBSERVATIONS = 60     # 三角测距观测与非阻塞 wset 次数
_ALIGN_MIN_OBSERVATIONS = 15 # 若已攒够该次数有效观测后再丢目标，仍按已收敛 y 穿门而不放弃
_ALIGN_INTERVAL = 0.05       # 每次观测间隔 (s)
_ALIGN_EMA_ALPHA = 0.20      # 对准目标 y 的 EMA 平滑系数 (1.0=不平滑直接跟随)
_ALIGN_MAX_MISSING_S = 2.5   # 对准期间允许连续丢失门的最长时长 (s)
_ALIGN_SETTLE_S = 0.0        # 观测完成后、穿门前的可选稳定延时 (s)
_ALIGN_TIMEOUT = 30.0        # 对准阶段超时 (s)
_PASS_DISTANCE = 4.0         # 对准完成后 bmovex 穿门前移距离 (m)
_PASS_TIMEOUT = 60.0         # 穿门 bmovex 超时 (s)
_PASS_PRE_ALIGN_ENTER_ERR_M = 0.35  # 边走边对准在门前横向偏差超过此阈值时暂停前移、先横移居中 (m)
_PASS_PRE_ALIGN_EXIT_ERR_M = 0.22   # 横向偏差收敛至此阈值内后恢复前移直穿 (m)
_PASS_PRE_ALIGN_MAX_HOLD_S = 10.0   # 门前横向居中暂停最长等待时间 (s)

# ── 感知缓存窗口与三级恢复参数（折返重试 -> 后退扩视野 -> 设 yaw=0 盲穿）──
_MEMORY_MAX_ENTRIES = 120    # 缓存窗口最多保留的门观测条数
_MEMORY_MAX_AGE_S = 30.0     # 缓存观测有效时间窗口 (s)
_RETURN_TO_SEEN_ENABLED = True  # 对准丢门时，是否先折返到上次看到门的位置重试
_RETURN_MOVE_TIMEOUT = 15.0  # 折返 WMOVE 超时 (s)
_ALIGN_BACKOFF_M = 0.7       # 折返后仍丢门时的后退扩视野距离 (m，0=禁用)
_BLIND_PASS_ON_FAIL = False  # 默认保守不盲穿；tasks.json 可显式设为 true 启用盲穿兜底
_BLIND_PASS_YAW_DEG = 0.0    # 盲穿兜底时强制设置的偏航角 (deg，默认 0° 正对门)
_FALLBACK_GATE_Y = None      # 可选先验门中心 y 坐标 (m，None=不预设；防单目误检时替代缓存)
_BLIND_PASS_MIN_COUNT = 3    # 盲穿采信视觉 3D 估计所需的最小接受观测数
_BLIND_PASS_MAX_STD_M = 0.25 # 盲穿采信视觉 3D 估计允许的最大后验标准差 (m)

# ── 静止目标卡尔曼滤波器默认参数（R(d) = base_std^2 + dist_coeff * d^4）───
_USE_STATIC_KALMAN = True    # 是否用逆方差加权卡尔曼替代纯 EMA 融合门中心坐标
_KF_BASE_STD_M = 0.08        # 近距双目基准标准差 (m)
_KF_DIST_COEFF = 1e-4        # 距离四次方误差系数（3m≈0.12m, 5m≈0.32m, 10m≈1.0m）
_KF_GATE_MIN_M = 0.80        # 新息门限最小值 (m)，直接拒收浑水偶发离群误检
_KF_GATE_SIGMA = 3.0         # 新息门限 σ 倍数
_KF_RESET_STREAK = 5         # 连续离群达到此次数时，判定旧锁定为误检并重置到新簇

# ── 圆滑对门参数（非 PID：提前锁门 → 朝门前进 → 边横移边转正 → 精对准穿门）──
_SMOOTH_APPROACH_ENABLED = False     # 是否启用圆滑对门（tasks.json 默认 true，单测默认关）
_SMOOTH_EARLY_LOCK_MIN_COUNT = 2     # 提前锁门所需的最小有效三角测距观测数
_SMOOTH_EARLY_LOCK_WAIT_S = 1.0      # 进入任务后原地收集早期观测时长 (s)
_SMOOTH_ADVANCE_STEP_M = 0.45        # 朝门推进单步距离 (m)
_SMOOTH_ADVANCE_MAX_STEPS = 12       # 朝门推进最大步数
_SMOOTH_MAX_BEARING_DEG = 40.0       # 朝门前进阶段允许的最大偏航角幅值 (deg)
_SMOOTH_TRANSITION_DIST_M = 3.5      # 距估算门中心 x 小于此值时开始边横移边转正 (m)
_SMOOTH_BLEND_STEPS = 6              # 边横移边转正的平滑插值步数
_SMOOTH_BLEND_INTERVAL_S = 0.25      # 插值步间等待时长 (s)
_SMOOTH_STEP_TIMEOUT = 12.0          # 单步圆滑移动超时 (s)
_SMOOTH_PRE_ALIGN_YAW_DEG = 0.0      # 转正后的穿门预备偏航角 (deg)


def _wrap_angle_deg(angle_deg: float) -> float:
    return (angle_deg + 180.0) % 360.0 - 180.0


class GatePasser:
    """SAUVC 导航门搜索、前视三角测距对准 Y、并直行穿门子任务。"""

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

        # ── 门识别参数 ─────────────────────────────────────────────────────
        self._gate_cid = int(self._params.get('gate_class_id', _GATE_CLASS_ID))
        self._gate_red_cid = int(
            self._params.get('gate_red_class_id', _GATE_RED_CLASS_ID)
        )
        self._gate_green_cid = int(
            self._params.get('gate_green_class_id', _GATE_GREEN_CLASS_ID)
        )
        # 弱/零样本 YOLO 常把门柱误标为同色立标（如 gate_red->red_stick, gate_green->yellow_stick）。
        # 主类别优先，缺检时允许按别名单柱/双柱配合门区 X 围栏与左右几何校验兜底。
        default_red_aliases = [5] if self._gate_red_cid == 3 else []
        default_green_aliases = [7] if self._gate_green_cid == 2 else []
        self._gate_red_alias_cids = tuple(
            int(c) for c in self._params.get('gate_red_alias_ids', default_red_aliases)
            if int(c) != self._gate_red_cid
        )
        self._gate_green_alias_cids = tuple(
            int(c) for c in self._params.get('gate_green_alias_ids', default_green_aliases)
            if int(c) != self._gate_green_cid
        )
        raw_x_bounds = self._params.get('gate_x_bounds', None)
        if isinstance(raw_x_bounds, (list, tuple)) and len(raw_x_bounds) == 2:
            self._gate_x_bounds: tuple[float, float] | None = (
                float(raw_x_bounds[0]),
                float(raw_x_bounds[1]),
            )
        else:
            self._gate_x_bounds = None
        self._require_both_posts = bool(
            self._params.get('require_both_posts', _REQUIRE_BOTH_POSTS)
        )
        self._min_confidence = float(
            self._params.get('min_confidence', _MIN_CONFIDENCE)
        )
        self._perception_max_age = float(
            self._params.get('perception_max_age', _PERCEPTION_MAX_AGE)
        )

        # ── 前视双目几何 ───────────────────────────────────────────────────
        self._front_size = (
            int(self._params.get('front_image_width', _FRONT_IMAGE_WIDTH)),
            int(self._params.get('front_image_height', _FRONT_IMAGE_HEIGHT)),
        )
        self._front_hfov = float(
            self._params.get('front_hfov_deg', _FRONT_HFOV_DEG)
        )
        self._front_offset_x = float(
            self._params.get('front_offset_x', _FRONT_OFFSET_X)
        )
        self._front_half_baseline = float(
            self._params.get('front_half_baseline', _FRONT_HALF_BASELINE)
        )
        self._front_offset_z = float(
            self._params.get('front_offset_z', _FRONT_OFFSET_Z)
        )
        self._min_tri_dist = float(
            self._params.get('min_triangulate_distance', _MIN_TRIANGULATE_DIST)
        )
        self._max_tri_dist = float(
            self._params.get('max_triangulate_distance', _MAX_TRIANGULATE_DIST)
        )
        self._max_ray_gap = float(
            self._params.get('max_ray_gap', _MAX_RAY_GAP)
        )

        # ── 搜索与滑动窗口滤波参数 ─────────────────────────────────────────
        self._filter_window = max(
            1, int(self._params.get('filter_window', _FILTER_WINDOW))
        )
        self._filter_min_hits = max(
            1,
            min(
                self._filter_window,
                int(self._params.get('filter_min_hits', _FILTER_MIN_HITS)),
            ),
        )
        self._initial_observe_s = max(
            0.0, float(self._params.get('initial_observe_s', _INITIAL_OBSERVE_S))
        )
        self._search_sweep = max(
            0.1, float(self._params.get('search_sweep', _SEARCH_SWEEP))
        )
        self._search_expand = max(
            0.0, float(self._params.get('search_expand', _SEARCH_EXPAND))
        )
        self._search_rounds = max(
            1, int(self._params.get('search_rounds', _SEARCH_ROUNDS))
        )
        self._search_step = max(
            0.05, float(self._params.get('search_step', _SEARCH_STEP))
        )
        self._search_step_period = max(
            0.01, float(self._params.get('search_step_period', _SEARCH_STEP_PERIOD))
        )
        self._search_arrive_tol = max(
            0.02, float(self._params.get('search_arrive_tol', _SEARCH_ARRIVE_TOL))
        )
        self._search_min_y = float(
            self._params.get('search_min_y', _SEARCH_MIN_Y)
        )
        self._search_max_y = float(
            self._params.get('search_max_y', _SEARCH_MAX_Y)
        )
        self._search_timeout = float(
            self._params.get('search_timeout', _SEARCH_TIMEOUT)
        )
        self._yaw_scan_enabled = bool(
            self._params.get('yaw_scan_enabled', _YAW_SCAN_ENABLED)
        )
        self._yaw_scan_angle_deg = abs(float(
            self._params.get('yaw_scan_angle_deg', _YAW_SCAN_ANGLE_DEG)
        ))
        self._yaw_scan_hold_s = max(
            0.0, float(self._params.get('yaw_scan_hold_s', _YAW_SCAN_HOLD_S))
        )
        self._yaw_scan_timeout = max(
            1.0, float(self._params.get('yaw_scan_timeout', _YAW_SCAN_TIMEOUT))
        )
        self._yaw_scan_min_hits = max(
            1, int(self._params.get('yaw_scan_min_hits', _YAW_SCAN_MIN_HITS))
        )
        self._search_retry_advance_m = max(
            0.0, float(self._params.get('search_retry_advance_m', _SEARCH_RETRY_ADVANCE_M))
        )
        self._search_retry_max_advances = max(
            0, int(self._params.get('search_retry_max_advances', _SEARCH_RETRY_MAX_ADVANCES))
        )
        self._search_retry_move_timeout = max(
            1.0, float(self._params.get('search_retry_move_timeout', _SEARCH_RETRY_MOVE_TIMEOUT))
        )
        self._min_pass_distance = max(
            0.5, float(self._params.get('min_pass_distance', _MIN_PASS_DISTANCE))
        )

        # ── 对准与穿门参数 ─────────────────────────────────────────────────
        self._gate_half_width = max(
            0.1, float(self._params.get('gate_half_width', _GATE_HALF_WIDTH))
        )
        self._red_pole_on_left = bool(
            self._params.get('red_pole_on_left', _RED_POLE_ON_LEFT)
        )
        self._allow_single_pole_align = bool(
            self._params.get('allow_single_pole_align', _ALLOW_SINGLE_POLE_ALIGN)
        )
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
            0.0, float(self._params.get('align_interval', _ALIGN_INTERVAL))
        )
        self._pass_align_while_moving = bool(
            self._params.get('pass_align_while_moving', False)
        )
        self._pass_stream_step_m = max(
            0.8, float(self._params.get('pass_stream_step_m', 2.0))
        )
        self._pass_pre_align_enter_err_m = max(
            0.05, float(self._params.get('pass_pre_align_enter_err_m', _PASS_PRE_ALIGN_ENTER_ERR_M))
        )
        self._pass_pre_align_exit_err_m = max(
            0.02, float(self._params.get('pass_pre_align_exit_err_m', _PASS_PRE_ALIGN_EXIT_ERR_M))
        )
        self._pass_pre_align_max_hold_s = max(
            0.0, float(self._params.get('pass_pre_align_max_hold_s', _PASS_PRE_ALIGN_MAX_HOLD_S))
        )
        raw_alpha = float(self._params.get('align_ema_alpha', _ALIGN_EMA_ALPHA))
        self._align_ema_alpha = max(0.01, min(1.0, raw_alpha))
        self._align_max_missing_s = max(
            0.1, float(self._params.get('align_max_missing_s', _ALIGN_MAX_MISSING_S))
        )
        self._align_settle_s = max(
            0.0, float(self._params.get('align_settle_s', _ALIGN_SETTLE_S))
        )
        self._align_timeout = float(
            self._params.get('align_timeout', _ALIGN_TIMEOUT)
        )
        self._pass_distance = float(
            self._params.get('pass_distance', _PASS_DISTANCE)
        )
        self._pass_timeout = float(
            self._params.get('pass_timeout', _PASS_TIMEOUT)
        )
        self._memory_max_entries = max(
            1, int(self._params.get('memory_max_entries', _MEMORY_MAX_ENTRIES))
        )
        self._memory_max_age_s = max(
            0.5, float(self._params.get('memory_max_age_s', _MEMORY_MAX_AGE_S))
        )
        self._return_to_seen_enabled = bool(
            self._params.get('return_to_seen_enabled', _RETURN_TO_SEEN_ENABLED)
        )
        self._return_move_timeout = max(
            1.0, float(self._params.get('return_move_timeout', _RETURN_MOVE_TIMEOUT))
        )
        self._align_backoff_m = max(
            0.0, float(self._params.get('align_backoff_m', _ALIGN_BACKOFF_M))
        )
        self._blind_pass_on_fail = bool(
            self._params.get('blind_pass_on_fail', _BLIND_PASS_ON_FAIL)
        )
        self._blind_pass_yaw_deg = float(
            self._params.get('blind_pass_yaw_deg', _BLIND_PASS_YAW_DEG)
        )
        raw_fallback_y = self._params.get('fallback_gate_y', _FALLBACK_GATE_Y)
        self._fallback_gate_y = float(raw_fallback_y) if raw_fallback_y is not None else None
        self._blind_pass_min_count = max(
            1, int(self._params.get('blind_pass_min_count', _BLIND_PASS_MIN_COUNT))
        )
        self._blind_pass_max_std_m = max(
            0.05, float(self._params.get('blind_pass_max_std_m', _BLIND_PASS_MAX_STD_M))
        )
        self._use_static_kalman = bool(
            self._params.get('use_static_kalman', _USE_STATIC_KALMAN)
        )
        self._smooth_approach_enabled = bool(
            self._params.get('smooth_approach_enabled', _SMOOTH_APPROACH_ENABLED)
        )
        self._smooth_early_lock_min_count = max(
            1, int(self._params.get('smooth_early_lock_min_count', _SMOOTH_EARLY_LOCK_MIN_COUNT))
        )
        self._smooth_early_lock_wait_s = max(
            0.0, float(self._params.get('smooth_early_lock_wait_s', _SMOOTH_EARLY_LOCK_WAIT_S))
        )
        self._smooth_advance_step_m = max(
            0.1, float(self._params.get('smooth_advance_step_m', _SMOOTH_ADVANCE_STEP_M))
        )
        self._smooth_advance_max_steps = max(
            1, int(self._params.get('smooth_advance_max_steps', _SMOOTH_ADVANCE_MAX_STEPS))
        )
        self._smooth_max_bearing_deg = abs(float(
            self._params.get('smooth_max_bearing_deg', _SMOOTH_MAX_BEARING_DEG)
        ))
        self._smooth_transition_dist_m = max(
            1.0, float(self._params.get('smooth_transition_dist_m', _SMOOTH_TRANSITION_DIST_M))
        )
        self._smooth_blend_steps = max(
            1, int(self._params.get('smooth_blend_steps', _SMOOTH_BLEND_STEPS))
        )
        self._smooth_blend_interval_s = max(
            0.0, float(self._params.get('smooth_blend_interval_s', _SMOOTH_BLEND_INTERVAL_S))
        )
        self._smooth_step_timeout = max(
            1.0, float(self._params.get('smooth_step_timeout', _SMOOTH_STEP_TIMEOUT))
        )
        self._smooth_pre_align_yaw_deg = float(
            self._params.get('smooth_pre_align_yaw_deg', _SMOOTH_PRE_ALIGN_YAW_DEG)
        )
        self._target_filter = StaticTargetFilter(
            base_std_m=float(self._params.get('kf_base_std_m', _KF_BASE_STD_M)),
            dist_coeff=float(self._params.get('kf_dist_coeff', _KF_DIST_COEFF)),
            gate_min_m=float(self._params.get('kf_gate_min_m', _KF_GATE_MIN_M)),
            gate_sigma=float(self._params.get('kf_gate_sigma', _KF_GATE_SIGMA)),
            reset_streak=int(self._params.get('kf_reset_streak', _KF_RESET_STREAK)),
        )
        self._memory = PerceptionMemoryWindow(
            max_entries=self._memory_max_entries,
            max_age_s=self._memory_max_age_s,
            clock=self._clock,
        )

        # ── 感知缓存与帧级滑动窗口 ─────────────────────────────────────────
        self._lock = threading.RLock()
        self._front_detections = {}   # camera_name -> (monotonic, DetectionArray)
        self._detect_windows = {
            'front_left': deque(maxlen=self._filter_window),
            'front_right': deque(maxlen=self._filter_window),
        }
        self._subs = []
        for cam in ('front_left', 'front_right'):
            self._subs.append(node.create_subscription(
                DetectionArray,
                f'/perception/detection/{cam}',
                lambda msg, c=cam: self._det_cb(c, msg),
                10,
            ))

        self._logger.info(
            f'GatePasser created: filter={self._filter_min_hits}/{self._filter_window}, '
            f'align={self._align_observations}x{self._align_interval:.3f}s '
            f'(alpha={self._align_ema_alpha:.2f}), pass_distance={self._pass_distance:.2f}m'
        )

    # ── 感知回调与门检测判定 ───────────────────────────────────────────────

    def _det_cb(self, camera_name: str, msg: DetectionArray) -> None:
        detected = self._frame_has_gate(msg)
        with self._lock:
            self._front_detections[camera_name] = (self._clock(), msg)
            if camera_name in self._detect_windows:
                self._detect_windows[camera_name].append(1 if detected else 0)
        if detected:
            cx, cy = self._current_xy()
            cz = float(getattr(self._node, '_cmd_z', 0.0))
            cyaw = float(getattr(self._node, '_cmd_yaw', 0.0))
            self._memory.record('gate_seen', (cx, cy, cz, cyaw))

    def _is_cancelled(self) -> bool:
        return bool(self._stopped or getattr(self._node, 'stopped', False))

    def _best_in_frame(
        self,
        msg: DetectionArray,
        class_id: int,
        alias_ids: tuple[int, ...] = (),
    ):
        primary = max(
            (
                d for d in msg.detections
                if d.class_id == class_id and d.confidence >= self._min_confidence
            ),
            key=lambda d: d.confidence,
            default=None,
        )
        if primary is not None or not alias_ids:
            return primary
        alias_set = set(alias_ids)
        return max(
            (
                d for d in msg.detections
                if d.class_id in alias_set and d.confidence >= self._min_confidence
            ),
            key=lambda d: d.confidence,
            default=None,
        )

    def _candidates_in_frame(
        self,
        msg: DetectionArray,
        class_id: int,
        alias_ids: tuple[int, ...] = (),
    ) -> list[tuple[bool, object]]:
        """返回 (is_alias, det) 列表，主类别优先、置信度降序。"""
        out: list[tuple[bool, object]] = []
        alias_set = set(alias_ids)
        for d in msg.detections:
            if d.confidence < self._min_confidence:
                continue
            if d.class_id == class_id:
                out.append((False, d))
            elif d.class_id in alias_set:
                out.append((True, d))
        out.sort(key=lambda item: (1 if item[0] else 0, -float(item[1].confidence)))
        return out

    def _is_valid_gate_post_3d(
        self,
        pt: tuple[float, float, float],
        *,
        is_alias: bool,
    ) -> bool:
        cx, _ = self._current_xy()
        if pt[0] <= cx + 0.25:
            return False
        if self._gate_x_bounds is not None:
            lo, hi = self._gate_x_bounds
            if not (lo <= pt[0] <= hi):
                return False
        elif is_alias:
            # 未显式配置 gate_x_bounds 时，别名柱仅接受中近距门柱（<= 8.5 m），防止误锁远端立标
            if (pt[0] - cx) > 8.5:
                return False
        return True

    def _triangulate_post(
        self,
        lmsg: DetectionArray,
        rmsg: DetectionArray,
        primary_cid: int,
        alias_cids: tuple[int, ...],
        lpose,
        rpose,
    ) -> tuple[tuple[float, float, float], bool] | None:
        """从左右目候选中三角测距出最可靠的单侧门柱 (pt3d, is_alias)。"""
        lcands = self._candidates_in_frame(lmsg, primary_cid, alias_cids)
        rcands = self._candidates_in_frame(rmsg, primary_cid, alias_cids)
        if not lcands or not rcands:
            return None
        # 先匹配同类别对（主类优先），再允许跨别名匹配（如左目 gate_green、右目 yellow_stick）
        for same_class_only in (True, False):
            for l_alias, ld in lcands:
                for r_alias, rd in rcands:
                    if same_class_only and ld.class_id != rd.class_id:
                        continue
                    pt = self._triangulate_pair(
                        (ld.pixel_x, ld.pixel_y),
                        (rd.pixel_x, rd.pixel_y),
                        lpose,
                        rpose,
                    )
                    if pt is None:
                        continue
                    is_alias = bool(l_alias or r_alias)
                    if self._is_valid_gate_post_3d(pt, is_alias=is_alias):
                        return pt, is_alias
        return None

    def _frame_has_gate(self, msg: DetectionArray) -> bool:
        """判断单帧前视检测中是否识别到了门。"""
        if self._gate_cid >= 0:
            return self._best_in_frame(msg, self._gate_cid) is not None
        has_red = self._best_in_frame(
            msg, self._gate_red_cid, self._gate_red_alias_cids
        ) is not None
        has_green = self._best_in_frame(
            msg, self._gate_green_cid, self._gate_green_alias_cids
        ) is not None
        if self._require_both_posts:
            return has_red and has_green
        return has_red or has_green

    def _reset_filter(self) -> None:
        with self._lock:
            for window in self._detect_windows.values():
                window.clear()

    def _is_gate_found(self) -> bool:
        """滑动窗口滤波：任意前视通道最近 N 帧内命中 >= M 次即确认找到门。"""
        with self._lock:
            return any(
                sum(window) >= self._filter_min_hits
                for window in self._detect_windows.values()
            )

    def _current_xy(self) -> tuple[float, float]:
        pose = getattr(self._node, '_robot_pose', None)
        if pose is not None and len(pose) >= 2:
            return float(pose[0]), float(pose[1])
        return float(self._node._cmd_x), float(self._node._cmd_y)

    # ── 前视双目三角测距计算门中心 ─────────────────────────────────────────

    def _triangulate_pair(self, left_px, right_px, lpose, rpose):
        return triangulate_front(
            left_px,
            right_px,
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

    def _triangulate_gate_center(self):
        """使用前视双目当前有效帧与时间戳对齐位姿，三角测距计算门中心 (x, y, z)。"""
        now = self._clock()
        with self._lock:
            le = self._front_detections.get('front_left')
            re = self._front_detections.get('front_right')
        if le is None or re is None:
            return None
        lt, lmsg = le
        rt, rmsg = re
        if now - lt > self._perception_max_age or now - rt > self._perception_max_age:
            return None

        lt_sec = lmsg.header.stamp.sec + lmsg.header.stamp.nanosec * 1e-9
        rt_sec = rmsg.header.stamp.sec + rmsg.header.stamp.nanosec * 1e-9
        lpose = self._node._lookup_pose(lt_sec)
        rpose = self._node._lookup_pose(rt_sec)
        if lpose is None or rpose is None:
            return None

        # 模式 A：单一门类别
        if self._gate_cid >= 0:
            ld = self._best_in_frame(lmsg, self._gate_cid)
            rd = self._best_in_frame(rmsg, self._gate_cid)
            if ld is None or rd is None:
                return None
            return self._triangulate_pair(
                (ld.pixel_x, ld.pixel_y), (rd.pixel_x, rd.pixel_y), lpose, rpose
            )

        # 模式 B：红/绿双门柱组合（主类别优先 + 别名类别受门区围栏/间距校验保护）
        red_res = self._triangulate_post(
            lmsg, rmsg, self._gate_red_cid, self._gate_red_alias_cids, lpose, rpose
        )
        green_res = self._triangulate_post(
            lmsg, rmsg, self._gate_green_cid, self._gate_green_alias_cids, lpose, rpose
        )
        p_red = red_res[0] if red_res is not None else None
        p_green = green_res[0] if green_res is not None else None
        red_alias = red_res[1] if red_res is not None else False
        green_alias = green_res[1] if green_res is not None else False
        red_sign = 1.0 if self._red_pole_on_left else -1.0

        if p_red is not None and p_green is not None:
            dx_pair = abs(p_red[0] - p_green[0])
            dy_signed = (p_green[1] - p_red[1]) * red_sign
            # 双柱物理校验：同一门面 (dx <= 1.5m)、合理门宽 (0.6~2.8m) 且红左绿右顺序正确
            if dx_pair <= 1.5 and 0.6 <= dy_signed <= 2.8:
                return (
                    0.5 * (p_red[0] + p_green[0]),
                    0.5 * (p_red[1] + p_green[1]),
                    0.5 * (p_red[2] + p_green[2]),
                )
            # 若双柱几何不一致（如一根是误检别名柱），丢弃别名柱或距先验更远的那根
            if red_alias and not green_alias:
                p_red = None
            elif green_alias and not red_alias:
                p_green = None
            elif self._fallback_gate_y is not None:
                err_r = abs((p_red[1] + red_sign * self._gate_half_width) - self._fallback_gate_y)
                err_g = abs((p_green[1] - red_sign * self._gate_half_width) - self._fallback_gate_y)
                if err_r <= err_g:
                    p_green = None
                else:
                    p_red = None

        # 回退 1：双柱都在视野内但各自单独测距失败时，用像素中点三角测距
        l_red = self._best_in_frame(lmsg, self._gate_red_cid, self._gate_red_alias_cids)
        r_red = self._best_in_frame(rmsg, self._gate_red_cid, self._gate_red_alias_cids)
        l_green = self._best_in_frame(lmsg, self._gate_green_cid, self._gate_green_alias_cids)
        r_green = self._best_in_frame(rmsg, self._gate_green_cid, self._gate_green_alias_cids)
        if p_red is None and p_green is None and l_red and r_red and l_green and r_green:
            l_mid = (
                0.5 * (l_red.pixel_x + l_green.pixel_x),
                0.5 * (l_red.pixel_y + l_green.pixel_y),
            )
            r_mid = (
                0.5 * (r_red.pixel_x + r_green.pixel_x),
                0.5 * (r_red.pixel_y + r_green.pixel_y),
            )
            mid_3d = self._triangulate_pair(l_mid, r_mid, lpose, rpose)
            if mid_3d is not None and self._is_valid_gate_post_3d(mid_3d, is_alias=True):
                return mid_3d

        # 回退 2：单柱几何推断门中心（红柱在左 -> +half_width，绿柱在右 -> -half_width）
        if self._allow_single_pole_align:
            if p_red is not None:
                return (p_red[0], p_red[1] + red_sign * self._gate_half_width, p_red[2])
            if p_green is not None:
                return (p_green[0], p_green[1] - red_sign * self._gate_half_width, p_green[2])

        return None

    # ── 阶段 1：正前快检 -> 原地左右看定方向 -> 定向/扩幅横移寻找门 ────────

    def _any_gate_post_visible(self) -> bool:
        """检查前视任一相机是否看到任意门柱（供左右转头定方向，不要求双柱同框）。"""
        now = self._clock()
        with self._lock:
            cams = list(self._front_detections.values())
        for ts, msg in cams:
            if (now - ts) > self._perception_max_age:
                continue
            if self._gate_cid >= 0:
                if self._best_in_frame(msg, self._gate_cid) is not None:
                    return True
            else:
                if (
                    self._best_in_frame(msg, self._gate_red_cid, self._gate_red_alias_cids) is not None
                    or self._best_in_frame(msg, self._gate_green_cid, self._gate_green_alias_cids) is not None
                ):
                    return True
        return False

    def _yaw_scan_direction(
        self,
        fixed_x: float,
        cur_y: float,
        fixed_z: float,
        fixed_yaw: float,
        deadline: float,
    ) -> int | None:
        """原地左右转头扫描，返回门所在侧：-1(左/-y), +1(右/+y), None(未发现)。"""
        if not self._yaw_scan_enabled or self._yaw_scan_angle_deg < 1.0:
            return None

        found_dir = None
        turned = False
        try:
            for direction, side_name in ((-1, 'LEFT'), (1, 'RIGHT')):
                if self._is_cancelled() or self._clock() >= deadline:
                    break
                scan_yaw = (fixed_yaw + direction * self._yaw_scan_angle_deg + 180.0) % 360.0 - 180.0
                self._logger.info(
                    f'GatePasser: yaw look {side_name} -> yaw={scan_yaw:.1f}° '
                    f'(hold={self._yaw_scan_hold_s:.2f}s)'
                )
                ok, msg = self._node._send_action_goal(
                    BasicMotion.Goal.SET,
                    [fixed_x, cur_y, fixed_z, scan_yaw],
                    'rz',
                    timeout=min(self._yaw_scan_timeout, max(1.0, deadline - self._clock())),
                    quiet=True,
                )
                turned = True
                if not ok:
                    self._logger.warn(f'GatePasser: yaw look {side_name} SET failed: {msg}')
                    continue

                hits = 0
                hold_until = min(deadline, self._clock() + self._yaw_scan_hold_s)
                while self._clock() < hold_until and not self._is_cancelled():
                    if self._any_gate_post_visible():
                        hits += 1
                        if hits >= self._yaw_scan_min_hits:
                            found_dir = direction
                            self._logger.info(
                                f'GatePasser: yaw scan spotted gate on {side_name} '
                                f'(yaw={scan_yaw:.1f}°, hits={hits})'
                            )
                            break
                    self._sleep(min(0.05, max(0.0, hold_until - self._clock())))
                if found_dir is not None:
                    break
        finally:
            if turned and not self._is_cancelled():
                self._logger.info(f'GatePasser: restoring yaw -> {fixed_yaw:.1f}°')
                self._node._send_action_goal(
                    BasicMotion.Goal.SET,
                    [fixed_x, cur_y, fixed_z, fixed_yaw],
                    'rz',
                    timeout=min(self._yaw_scan_timeout, max(2.0, deadline - self._clock())),
                    quiet=True,
                )
                self._reset_filter()
        return found_dir

    def _search_for_gate(self, fixed_x: float, fixed_z: float, fixed_yaw: float) -> bool:
        """正前快检 -> 原地左右看定方向 -> 定向横移（或左右扩幅兜底）寻找门。"""
        deadline = self._clock() + self._search_timeout
        self._reset_filter()
        set_ind = getattr(self._node, 'set_indicator', None)
        if callable(set_ind):
            set_ind('searching')

        # 1) 先原地短观察，若门已在正前方则不必转头或横扫
        observe_until = min(deadline, self._clock() + self._initial_observe_s)
        while self._clock() < observe_until and not self._is_cancelled():
            if self._is_gate_found():
                self._logger.info('GatePasser: gate confirmed before lateral sweep')
                return True
            self._sleep(min(self._search_step_period, max(0.0, observe_until - self._clock())))

        if self._is_gate_found():
            self._logger.info('GatePasser: gate confirmed before lateral sweep')
            return True

        _, start_y = self._current_xy()

        # 2) 原地左右看（Yaw 扫描）：快速锁定门在左侧还是右侧，避免反方向空跑
        hint_dir = self._yaw_scan_direction(
            fixed_x, start_y, fixed_z, fixed_yaw, deadline
        )
        if self._is_gate_found():
            self._logger.info('GatePasser: gate confirmed right after yaw restore')
            return True

        # 3) 规划横移路径：若左右看锁定了方向，优先单向直奔该侧，再回退另一侧
        legs = []
        if hint_dir == -1:
            self._logger.info(
                f'GatePasser: directed sweep LEFT from y={start_y:.2f}m -> {self._search_min_y:.2f}m'
            )
            legs.append(('directed_left', self._search_min_y))
            legs.append(('fallback_right', self._search_max_y))
        elif hint_dir == 1:
            self._logger.info(
                f'GatePasser: directed sweep RIGHT from y={start_y:.2f}m -> {self._search_max_y:.2f}m'
            )
            legs.append(('directed_right', self._search_max_y))
            legs.append(('fallback_left', self._search_min_y))
        else:
            self._logger.info(
                f'GatePasser: starting left-right search from y={start_y:.2f}m '
                f'(rounds={self._search_rounds}, sweep={self._search_sweep:.2f}m, '
                f'expand={self._search_expand:.2f}m)'
            )
            for rnd in range(self._search_rounds):
                amp = self._search_sweep + rnd * self._search_expand
                left_y = max(self._search_min_y, min(self._search_max_y, start_y - amp))
                right_y = max(self._search_min_y, min(self._search_max_y, start_y + amp))
                legs.append((f'round{rnd + 1}_left', left_y))
                legs.append((f'round{rnd + 1}_right', right_y))

        for label, target_y in legs:
            if self._is_cancelled() or self._clock() >= deadline:
                return False
            self._logger.info(f'GatePasser: search leg {label} -> y={target_y:.2f}m')
            while self._clock() < deadline and not self._is_cancelled():
                tick = self._clock()
                if self._is_gate_found():
                    self._logger.info(f'GatePasser: gate found during {label}')
                    return True

                _, cur_y = self._current_xy()
                diff = target_y - cur_y
                if abs(diff) <= self._search_arrive_tol:
                    break

                step = min(abs(diff), self._search_step)
                next_y = cur_y + (step if diff > 0 else -step)
                ok, msg = self._node._send_action_goal(
                    BasicMotion.Goal.SET,
                    [fixed_x, next_y, fixed_z, fixed_yaw],
                    'y',
                    timeout=2.0,
                    quiet=True,
                    update_only=True,
                )
                if not ok:
                    if 'waiting for valid odom' in str(msg).lower() and not self._is_cancelled():
                        self._logger.warn(f'GatePasser: transient search SET: {msg}, retrying')
                        self._sleep(self._search_step_period)
                        continue
                    self._logger.error(f'GatePasser: search SET failed: {msg}')
                    return False
                self._node._cmd_y = next_y

                elapsed = self._clock() - tick
                if elapsed < self._search_step_period:
                    self._sleep(self._search_step_period - elapsed)

        self._logger.warn('GatePasser: left-right search exhausted, gate not found')
        return False

    # ── 阶段 2：穿门函数（60 次观测对准 Y + bmovex 穿门）────────────────────

    def _pass_through_gate(
        self,
        fixed_x: float,
        fixed_z: float,
        fixed_yaw: float,
        *,
        advance_offset: float = 0.0,
    ) -> bool:
        """60 次前视三角测距 + 仅对准 Y 的非阻塞 wset，随后 bmovex 向前穿门。"""
        deadline = self._clock() + self._align_timeout
        obs_count = 0
        filtered_y = None
        missing_since = None
        returned_to_seen = False
        backed_off = False
        extra_pass_dist = 0.0

        self._logger.info(
            f'GatePasser: entering pass-through alignment '
            f'(observations={self._align_observations}, '
            f'interval={self._align_interval:.3f}s, '
            f'fixed z={fixed_z:.2f}m, fixed yaw={fixed_yaw:.1f}°)'
        )
        set_ind = getattr(self._node, 'set_indicator', None)
        if callable(set_ind):
            set_ind('aligning')

        # 边前进边对准模式：跳过原地 STAY 刹停 + 60×0.05s 静止对准 + 停顿式 BMOVE，
        # 全程保持 Fx=+1.0 连续向前穿门，同时实时双目更新门中心 Y。
        if self._pass_align_while_moving and not self._is_cancelled():
            base_pass = max(self._min_pass_distance, self._pass_distance - advance_offset)
            cur_x, cur_y = self._current_xy()
            pass_goal_x = cur_x + base_pass
            est0 = self._target_filter.estimate
            if est0 is not None:
                filtered_y = float(est0[1])
                pass_goal_x = max(pass_goal_x, float(est0[0]) + 0.85)
            else:
                filtered_y = cur_y
            self._logger.info(
                f'GatePasser: MOVE-WHILE-ALIGN pass started '
                f'x: {cur_x:.2f} -> {pass_goal_x:.2f}m, y0={filtered_y:.3f}m, '
                f'z={fixed_z:.2f}m, yaw={fixed_yaw:.1f}°'
            )
            mw_deadline = self._clock() + max(25.0, float(self._pass_timeout))
            obs_used = 0
            pre_align_holding = False
            pre_align_hold_start = None
            while self._clock() < mw_deadline and not self._is_cancelled():
                tick = self._clock()
                cur_x, cur_y = self._current_xy()
                if cur_x >= pass_goal_x - 0.10:
                    self._node._cmd_x = cur_x
                    self._node._cmd_y = cur_y
                    self._node._cmd_z = fixed_z
                    self._node._cmd_yaw = fixed_yaw
                    self._logger.info(
                        f'GatePasser: gate passed! (move-while-align, obs={obs_used}) '
                        f'actual_pose=({cur_x:.2f}, {cur_y:.2f}, {fixed_z:.2f}, yaw={fixed_yaw:.1f}°)'
                    )
                    return True
                # 仅在门仍在前方 >0.9m 时更新门中心 Y，避免穿门瞬间近场误检拉偏
                est_now = self._target_filter.estimate
                gate_x_est = float(est_now[0]) if est_now is not None else (pass_goal_x - 0.85)
                if gate_x_est - cur_x > 0.9:
                    center = self._triangulate_gate_center()
                    if center is not None:
                        obs_dist = math.hypot(center[0] - cur_x, center[1] - cur_y)
                        if self._target_filter.update(center, obs_dist):
                            if self._use_static_kalman and self._target_filter.estimate is not None:
                                filtered_y = float(self._target_filter.estimate[1])
                                gate_x_est = float(self._target_filter.estimate[0])
                                pass_goal_x = max(pass_goal_x, gate_x_est + 0.85)
                            else:
                                a = self._align_ema_alpha
                                filtered_y = a * float(center[1]) + (1.0 - a) * filtered_y
                            obs_used += 1

                    # 若门前 3.5m 内横向偏差仍较大（>0.35m），暂停前移先横移居中，避免斜穿超调贴柱
                    dist_to_gate_x = gate_x_est - cur_x
                    lat_err = abs(cur_y - filtered_y)
                    if (
                        not pre_align_holding
                        and self._pass_pre_align_max_hold_s > 0.0
                        and dist_to_gate_x <= 3.5
                        and lat_err > self._pass_pre_align_enter_err_m
                    ):
                        pre_align_holding = True
                        pre_align_hold_start = tick
                        self._logger.info(
                            f'GatePasser: holding x={cur_x:.2f}m to center laterally before gate '
                            f'(lat_err={lat_err:.2f}m > {self._pass_pre_align_enter_err_m:.2f}m)'
                        )
                    elif pre_align_holding:
                        held_s = tick - (pre_align_hold_start or tick)
                        if lat_err <= self._pass_pre_align_exit_err_m or held_s >= self._pass_pre_align_max_hold_s:
                            pre_align_holding = False
                            self._logger.info(
                                f'GatePasser: lateral centering done (lat_err={lat_err:.2f}m, '
                                f'held={held_s:.1f}s) -> resuming straight pass'
                            )
                else:
                    pre_align_holding = False

                tx = cur_x if pre_align_holding else min(pass_goal_x + 0.5, cur_x + self._pass_stream_step_m)
                ok, msg = self._node._send_action_goal(
                    BasicMotion.Goal.SET,
                    [tx, filtered_y, fixed_z, fixed_yaw],
                    'xyzrz',
                    timeout=2.0,
                    quiet=True,
                    update_only=True,
                )
                if not ok and 'waiting for valid odom' not in str(msg).lower():
                    self._logger.error(f'GatePasser: move-while-align SET failed: {msg}')
                    return False
                elapsed = self._clock() - tick
                if elapsed < 0.08:
                    self._sleep(0.08 - elapsed)
            self._logger.error('GatePasser: move-while-align pass timed out')
            return False

        # 横移搜索停船稳态：消除侧移惯性后再开始 60 次双目测距对准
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
                self._sleep(min(0.05, max(0.01, settle_end - self._clock())))
            if self._is_cancelled():
                return False

        while obs_count < self._align_observations:
            tick = self._clock()
            if self._is_cancelled():
                self._logger.warn('GatePasser: alignment cancelled')
                return False
            if tick >= deadline:
                self._logger.warn(
                    f'GatePasser: alignment timeout after {obs_count}/'
                    f'{self._align_observations} observations'
                )
                return False

            center = self._triangulate_gate_center()
            if center is None:
                if missing_since is None:
                    missing_since = tick
                elif tick - missing_since >= self._align_max_missing_s:
                    if obs_count >= self._align_min_observations and filtered_y is not None:
                        self._logger.warn(
                            f'GatePasser: gate lost after {obs_count}/{self._align_observations} '
                            f'converged obs (y={filtered_y:.3f}m) -> proceeding to pass'
                        )
                        break
                    if not returned_to_seen and self._return_to_seen_enabled:
                        seen_pose = self._memory.best_pose()
                        if seen_pose is not None:
                            returned_to_seen = True
                            cur_x, cur_y = self._current_xy()
                            sx, sy = seen_pose[0], seen_pose[1]
                            if (abs(sx - cur_x) > 0.15) or (abs(sy - cur_y) > 0.15):
                                self._logger.warn(
                                    f'GatePasser: gate lost (obs={obs_count}/{self._align_observations}), '
                                    f'returning to cached sighting pose ({sx:.2f}, {sy:.2f}) to retry'
                                )
                                ok_ret, _ = self._node._send_action_goal(
                                    BasicMotion.Goal.WMOVE,
                                    [sx, sy, fixed_z, fixed_yaw],
                                    'xy',
                                    timeout=self._return_move_timeout,
                                    quiet=True,
                                )
                                if ok_ret:
                                    fixed_x = sx
                                    self._node._cmd_x = sx
                                    self._node._cmd_y = sy
                                    self._node._send_action_goal(
                                        BasicMotion.Goal.STAY,
                                        [0.0, 0.0, 0.0, 0.0],
                                        '',
                                        timeout=3.0,
                                        quiet=True,
                                    )
                                    missing_since = None
                                    deadline = max(deadline, self._clock() + 15.0)
                                    continue
                    if not backed_off and self._align_backoff_m > 0.0:
                        backed_off = True
                        backoff_m = self._align_backoff_m
                        self._logger.warn(
                            f'GatePasser: gate lost at obs={obs_count}/{self._align_observations}, '
                            f'backing off {backoff_m:.1f}m to widen FOV and re-acquire'
                        )
                        ok_bk, _ = self._node._send_action_goal(
                            BasicMotion.Goal.BMOVE,
                            [-backoff_m, 0.0, 0.0, 0.0],
                            'x',
                            timeout=15.0,
                            quiet=True,
                        )
                        if ok_bk:
                            fixed_x -= backoff_m
                            self._node._cmd_x = fixed_x
                            extra_pass_dist += backoff_m
                            missing_since = None
                            deadline = max(deadline, self._clock() + 15.0)
                            continue
                    if self._blind_pass_on_fail:
                        # 严格防误检优先级：
                        # 1) 卡尔曼 3D 估计足够可靠（条数够 + 方差小） -> 用估计 y 盲穿
                        # 2) 配置了先验门位置 fallback_gate_y -> 用先验 y 盲穿（不信单目误检）
                        # 3) 都没有 -> 宁可放弃跳过过门，也不凭恍惚误检去撞柱
                        if self._target_filter.is_reliable(
                            min_count=self._blind_pass_min_count,
                            max_std_m=self._blind_pass_max_std_m,
                        ):
                            filtered_y = self._target_filter.estimate[1]
                            src = (
                                f'KF(n={self._target_filter.count}, '
                                f'std={self._target_filter.std_m:.2f}m)'
                            )
                        elif self._fallback_gate_y is not None:
                            filtered_y = self._fallback_gate_y
                            src = 'fallback_gate_y'
                        else:
                            self._logger.warn(
                                f'GatePasser: triangulation unrecoverable (obs={obs_count}, '
                                f'kf_n={self._target_filter.count}, '
                                f'kf_std={self._target_filter.std_m:.2f}m) and no fallback_gate_y '
                                '-> skipping blind pass to avoid false-positive collision'
                            )
                            return False
                        self._logger.warn(
                            f'GatePasser: blind-pass fallback [{src}] -> '
                            f'y={filtered_y:.3f}m, yaw={self._blind_pass_yaw_deg:.1f}°'
                        )
                        self._node._send_action_goal(
                            BasicMotion.Goal.WMOVE,
                            [fixed_x, filtered_y, fixed_z, self._blind_pass_yaw_deg],
                            'xyrz',
                            timeout=self._return_move_timeout,
                            quiet=True,
                        )
                        self._node._cmd_y = filtered_y
                        self._node._cmd_yaw = self._blind_pass_yaw_deg
                        break
                    self._logger.warn(
                        f'GatePasser: gate triangulation lost for '
                        f'{tick - missing_since:.2f}s (obs={obs_count}/'
                        f'{self._align_observations})'
                    )
                    return False
                sleep_dt = max(0.0, self._align_interval - (self._clock() - tick))
                if sleep_dt > 0.0:
                    self._sleep(sleep_dt)
                continue

            missing_since = None
            meas_y = float(center[1])
            cx_now, cy_now = self._current_xy()
            obs_dist = math.hypot(center[0] - cx_now, center[1] - cy_now)
            accepted = self._target_filter.update(center, obs_dist)
            if not accepted:
                self._logger.debug(
                    f'GatePasser: KF rejected outlier gate_center=({center[0]:.2f}, {center[1]:.2f}) '
                    f'dist={obs_dist:.2f}m (rejected={self._target_filter.rejected})'
                )
                sleep_dt = max(0.0, self._align_interval - (self._clock() - tick))
                if sleep_dt > 0.0:
                    self._sleep(sleep_dt)
                continue
            self._memory.record(
                'gate_center',
                (cx_now, cy_now, fixed_z, fixed_yaw),
                world_xyz=center,
            )
            if self._use_static_kalman and self._target_filter.estimate is not None:
                filtered_y = float(self._target_filter.estimate[1])
            elif filtered_y is None:
                filtered_y = meas_y
            else:
                alpha = self._align_ema_alpha
                filtered_y = alpha * meas_y + (1.0 - alpha) * filtered_y

            # 非阻塞式 wset，仅对准 y，深度 z 与偏航 yaw 全程不动
            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [fixed_x, filtered_y, fixed_z, fixed_yaw],
                'y',
                timeout=2.0,
                quiet=True,
                update_only=True,
            )
            if not ok:
                if 'waiting for valid odom' in str(msg).lower() and not self._is_cancelled():
                    self._logger.warn(f'GatePasser: transient align wset: {msg}, retrying')
                    self._sleep(self._align_interval)
                    continue
                self._logger.error(f'GatePasser: alignment wset failed: {msg}')
                return False
            self._node._cmd_y = filtered_y
            obs_count += 1

            if obs_count == 1 or obs_count % 15 == 0 or obs_count == self._align_observations:
                self._logger.info(
                    f'GatePasser: align obs {obs_count}/{self._align_observations} '
                    f'center=({center[0]:.2f}, {center[1]:.2f}, {center[2]:.2f}) '
                    f'-> wset y={filtered_y:.3f}m'
                )

            elapsed = self._clock() - tick
            if elapsed < self._align_interval:
                self._sleep(self._align_interval - elapsed)

        if self._align_settle_s > 0.0 and not self._is_cancelled():
            self._sleep(self._align_settle_s)

        if self._is_cancelled():
            return False

        # 关键修复：60 次非阻塞 wset 仅耗时 ~3s，横向大位移（如从 y=+3m 扫到 -5m）后船体往往仍在
        # 滑行逼近中心；直接发起 bmovex 会偏着撞柱！先阻塞式 SET 'y' 确认横坐标落稳在门中心再穿门。
        cur_x, cur_y = self._current_xy()
        if abs(cur_y - filtered_y) > 0.12 and not self._is_cancelled():
            self._logger.info(
                f'GatePasser: confirming lateral settle y={cur_y:.3f}m -> {filtered_y:.3f}m '
                f'before bmovex (z={fixed_z:.2f}m, yaw={fixed_yaw:.1f}°)'
            )
            ok_lat, msg_lat = self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [cur_x, filtered_y, fixed_z, fixed_yaw],
                'yrz',
                timeout=45.0,
            )
            if not ok_lat:
                self._logger.warn(
                    f'GatePasser: lateral settle SET returned {msg_lat}; continuing with current pose'
                )
            else:
                self._node._cmd_y = filtered_y
                self._node._cmd_z = fixed_z
                self._node._cmd_yaw = fixed_yaw

        if self._is_cancelled():
            return False

        # 对准完成，直接执行 bmovex 向前穿门（如曾后退扩视野，补足退后距离；如曾前移重搜，扣除已前移距离）
        base_pass = max(self._min_pass_distance, self._pass_distance - advance_offset)
        pass_dx = base_pass + extra_pass_dist
        self._logger.info(
            f'GatePasser: aligned at y={filtered_y:.3f}m, '
            f'executing bmovex dx={pass_dx:.2f}m'
        )
        if callable(set_ind):
            set_ind('working')
        ok, msg = self._node._send_action_goal(
            BasicMotion.Goal.BMOVE,
            [pass_dx, 0.0, 0.0, 0.0],
            'x',
            timeout=self._pass_timeout,
        )
        if not ok:
            self._logger.error(f'GatePasser: bmovex pass-through failed: {msg}')
            return False

        actual_x, actual_y = self._current_xy()
        self._node._cmd_x = actual_x
        self._node._cmd_y = actual_y
        self._node._cmd_z = fixed_z
        self._node._cmd_yaw = fixed_yaw
        self._logger.info(
            f'GatePasser: gate passed! actual_pose=('
            f'{self._node._cmd_x:.2f}, {self._node._cmd_y:.2f}, '
            f'{self._node._cmd_z:.2f}, yaw={self._node._cmd_yaw:.1f}°)'
        )
        return True

    def _update_filter_from_stereo(self):
        """采集一帧前视双目/单柱三角测距，喂入 StaticTargetFilter 并返回当前估计。"""
        pt = self._triangulate_gate_center()
        if pt is None:
            return None
        rx, ry = self._current_xy()
        dist = math.hypot(pt[0] - rx, pt[1] - ry)
        self._target_filter.update(pt, dist)
        est = self._target_filter.estimate
        return est if est is not None else pt

    def _smooth_approach_gate(
        self, start_x: float, fixed_z: float, target_yaw: float
    ) -> tuple[bool, float, float]:
        """非 PID 圆滑对门：提前锁门 → 朝门前进 → 过渡区边横移边转正。

        Returns:
            (locked_and_aligned, current_x, advance_offset_m)
            若早期未锁定门则返回 (False, start_x, 0.0)，由 execute() 回退常规搜索。
        """
        t_end = self._clock() + self._smooth_early_lock_wait_s
        while not self._is_cancelled():
            self._update_filter_from_stereo()
            if self._target_filter.count >= self._smooth_early_lock_min_count:
                break
            if self._clock() >= t_end:
                break
            self._sleep(0.05)

        est = self._target_filter.estimate
        if (
            self._is_cancelled()
            or self._target_filter.count < self._smooth_early_lock_min_count
            or est is None
        ):
            return False, start_x, 0.0

        cur_x, cur_y = self._current_xy()
        cur_yaw = float(getattr(self._node, '_cmd_yaw', target_yaw))
        est_x, est_y = est[0], est[1]
        self._logger.info(
            f'GatePasser: smooth approach locked gate at '
            f'({est_x:.2f}, {est_y:.2f}), n={self._target_filter.count}'
        )

        # 阶段 B：朝估算门中心转向并小步推进（纯几何方位 + 卡尔曼估计，非像素 PID）
        for step_idx in range(self._smooth_advance_max_steps):
            if self._is_cancelled():
                actual_x, actual_y = self._current_xy()
                self._node._cmd_x, self._node._cmd_y = actual_x, actual_y
                return False, actual_x, max(0.0, actual_x - start_x)
            self._update_filter_from_stereo()
            est = self._target_filter.estimate
            if est is None:
                break
            actual_x, actual_y = self._current_xy()
            est_x, est_y = est[0], est[1]
            dist_x = est_x - actual_x
            if dist_x <= self._smooth_transition_dist_m:
                self._logger.info(
                    f'GatePasser: reached transition zone (dx={dist_x:.2f}m '
                    f'<= {self._smooth_transition_dist_m:.2f}m), blending to gate yaw'
                )
                break
            bearing = _wrap_angle_deg(math.degrees(math.atan2(est_y - actual_y, dist_x)))
            bearing = max(-self._smooth_max_bearing_deg, min(self._smooth_max_bearing_deg, bearing))
            step_dx = min(self._smooth_advance_step_m, dist_x - self._smooth_transition_dist_m)
            bearing_rad = math.radians(bearing)
            next_x = actual_x + step_dx * math.cos(bearing_rad)
            next_y = actual_y + step_dx * math.sin(bearing_rad)
            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [next_x, next_y, fixed_z, bearing],
                'xyrz',
                timeout=self._smooth_step_timeout,
                quiet=True,
                update_only=True,
            )
            if not ok:
                self._logger.warn(
                    f'GatePasser: smooth advance step {step_idx + 1} failed: {msg}'
                )
                break
            # update_only=True does not wait for arrival: keep _cmd_* synced to
            # real pose so advance_offset and BMOVE never subtract phantom motion.
            self._node._cmd_yaw = bearing
            cur_x, cur_y, cur_yaw = actual_x, actual_y, bearing
            if self._smooth_blend_interval_s > 0.0:
                self._sleep(self._smooth_blend_interval_s)

        # 阶段 C：一边横移到估算门 y，一边平滑旋转到穿门预备 yaw（默认 0°）
        actual_x, actual_y = self._current_xy()
        blend_start_y = actual_y
        blend_start_yaw = cur_yaw
        yaw_delta = _wrap_angle_deg(target_yaw - blend_start_yaw)
        for k in range(1, self._smooth_blend_steps + 1):
            if self._is_cancelled():
                actual_x, actual_y = self._current_xy()
                self._node._cmd_x, self._node._cmd_y = actual_x, actual_y
                return False, actual_x, max(0.0, actual_x - start_x)
            self._update_filter_from_stereo()
            est = self._target_filter.estimate
            if est is None:
                break
            actual_x, actual_y = self._current_xy()
            est_x, est_y = est[0], est[1]
            frac = float(k) / float(self._smooth_blend_steps)
            blend_y = blend_start_y + frac * (est_y - blend_start_y)
            blend_yaw = _wrap_angle_deg(blend_start_yaw + frac * yaw_delta)
            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.SET,
                [actual_x, blend_y, fixed_z, blend_yaw],
                'yrz',
                timeout=self._smooth_step_timeout,
                quiet=True,
                update_only=True,
            )
            if not ok:
                self._logger.warn(f'GatePasser: smooth blend step {k} failed: {msg}')
                break
            self._node._cmd_yaw = blend_yaw
            cur_x, cur_y, cur_yaw = actual_x, actual_y, blend_yaw
            if self._smooth_blend_interval_s > 0.0:
                self._sleep(self._smooth_blend_interval_s)

        actual_x, actual_y = self._current_xy()
        self._node._cmd_x = actual_x
        self._node._cmd_y = actual_y
        advance_offset = max(0.0, actual_x - start_x)
        self._logger.info(
            f'GatePasser: smooth approach done -> actual_pose=({actual_x:.2f}, {actual_y:.2f}, '
            f'yaw={cur_yaw:.1f}°), advance_offset={advance_offset:.2f}m'
        )
        return True, actual_x, advance_offset

    # ── 主执行入口 ─────────────────────────────────────────────────────────

    def execute(self) -> bool:
        """先寻找门；若浑水/漏检未找到则前移降级重搜；确认找到后进入穿门函数。"""
        base_x = float(self._node._cmd_x)
        base_y = float(self._node._cmd_y)
        fixed_z = float(self._node._cmd_z)
        fixed_yaw = float(self._node._cmd_yaw)
        advance_offset = 0.0
        self._target_filter.reset()

        if self._smooth_approach_enabled:
            target_yaw = self._smooth_pre_align_yaw_deg
            ok_smooth, aligned_x, smooth_offset = self._smooth_approach_gate(
                base_x, fixed_z, target_yaw
            )
            if self._is_cancelled():
                return False
            if ok_smooth:
                return self._pass_through_gate(
                    aligned_x, fixed_z, target_yaw, advance_offset=smooth_offset
                )
            self._logger.info(
                'GatePasser: smooth approach did not lock early, falling back to sweep search'
            )

        for attempt in range(self._search_retry_max_advances + 1):
            cur_x = base_x + advance_offset
            self._reset_filter()
            if self._search_for_gate(cur_x, fixed_z, fixed_yaw):
                return self._pass_through_gate(
                    cur_x, fixed_z, fixed_yaw, advance_offset=advance_offset
                )
            if self._is_cancelled():
                return False
            if (
                attempt >= self._search_retry_max_advances
                or self._search_retry_advance_m <= 0.0
            ):
                break
            next_x = cur_x + self._search_retry_advance_m
            self._logger.warn(
                f'GatePasser: search attempt {attempt + 1} failed, advancing '
                f'{self._search_retry_advance_m:.2f}m -> x={next_x:.2f}m (y={base_y:.2f}m) '
                f'and retrying ({attempt + 1}/{self._search_retry_max_advances})'
            )
            ok, msg = self._node._send_action_goal(
                BasicMotion.Goal.WMOVE,
                [next_x, base_y, fixed_z, fixed_yaw],
                'xy',
                timeout=self._search_retry_move_timeout,
            )
            if not ok:
                self._logger.error(f'GatePasser: fallback advance failed: {msg}')
                return False
            self._node._cmd_x = next_x
            self._node._cmd_y = base_y
            advance_offset += self._search_retry_advance_m

        if self._blind_pass_on_fail and self._fallback_gate_y is not None:
            cur_x = base_x + advance_offset
            self._logger.warn(
                'GatePasser: search exhausted -> executing blind-pass fallback at '
                f'y={self._fallback_gate_y:.2f}m, yaw={self._blind_pass_yaw_deg:.1f}°'
            )
            self._node._send_action_goal(
                BasicMotion.Goal.WMOVE,
                [cur_x, self._fallback_gate_y, fixed_z, self._blind_pass_yaw_deg],
                'xyrz',
                timeout=self._return_move_timeout,
            )
            pass_dist = max(self._min_pass_distance, self._pass_distance - advance_offset)
            ok_pass, msg_pass = self._node._send_action_goal(
                BasicMotion.Goal.BMOVE,
                [pass_dist, 0.0, 0.0, 0.0],
                'x',
                timeout=self._pass_timeout,
            )
            self._node._cmd_x = cur_x + pass_dist
            self._node._cmd_y = self._fallback_gate_y
            self._node._cmd_yaw = self._blind_pass_yaw_deg
            if not ok_pass:
                self._logger.error(f'GatePasser: blind-pass forward move failed: {msg_pass}')
            return ok_pass
        self._logger.warn('GatePasser: gate not found after all fallback advances')
        return False

    # ── 资源清理 ───────────────────────────────────────────────────────────

    def destroy(self) -> None:
        """销毁前视检测订阅，释放资源。"""
        for sub in self._subs:
            self._node.destroy_subscription(sub)
        self._subs.clear()
        self._logger.info('GatePasser destroyed')
