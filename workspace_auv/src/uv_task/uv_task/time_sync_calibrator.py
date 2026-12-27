"""MCU 位姿 ↔ ROS 2 相机时间戳双阶段自校准子任务 (``dive_calibrate``)。

替代任务链中 ``start`` 之后的 ``setz`` 步骤，在下沉到 ``target_depth`` 的过程中
自动标定 ``camera_time_offset_s``（使得 ``t_pose = t_cam + offset`` 对齐物理时刻），
并以 ``TRANSIENT_LOCAL`` QoS 发布到 ``/perception/camera_time_offset``，由
``position.py`` 与 ``task_runner.py`` 实时生效。

双阶段策略（两方案结合 + 安全防触底 + 浅水自动降级）：
  1. **阶段 A（下沉过程校准）**：下沉到 ``target_depth`` 时同步采集位姿垂向速度
     ``vz = dz/dt`` 与前视垂直光流 ``dv`` 做归一化互相关（NCC）。
     - **深度安全红线**：所有运动指令严格钳位 ``z <= target_depth``，绝不超深触底。
     - **浅水降级**：若 ``target_depth - start_z < min_dive_delta_m``（下沉行程过短，
       信号信噪比不足），自动跳过阶段 A 仅平稳下沉到位。
  2. **阶段 B（到位微摆头校准）**：到达 ``target_depth`` 后保持深度不动，原地做
     ``+yaw_sweep_deg -> -yaw_sweep_deg -> target_yaw`` 微摆头，采集位姿偏航角速度
     ``wz = dyaw/dt`` 与前视水平光流 ``du``（纯旋转光流与景深无关，峰更尖锐）。
  3. **加权融合与安全门限**：
     - 两阶段都有效（``|r| >= min_corr`` 且在合法偏置范围内）时按 ``w * r^2``
       加权融合（摆头权重更高）；
     - 仅单阶段有效时采信有效阶段；
     - 浑水/无纹理导致两阶段均未达标时，安全回退至 ``default_offset_s``，绝不阻塞任务。

所有可调参数均在本文件顶部声明，并暴露于 ``tasks.json``。
"""

from __future__ import annotations

import math
import threading
import time
from typing import Optional

import numpy as np
from geometry_msgs.msg import Vector3Stamped
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64

from uv_msgs.action import BasicMotion
from uv_msgs.msg import PoseInfo


# ═══════════════════════════════════════════════════════════════════════════════
# 可调默认参数（均可在 tasks.json 的 dive_calibrate.params 中覆写）
# ═══════════════════════════════════════════════════════════════════════════════
_TARGET_DEPTH_M = 1.20          # 目标下沉深度 (m)，同时作为校准全程最大深度红线防触底
_TARGET_YAW_DEG = 0.0           # 校准结束后归零的目标偏航角 (deg)
_DIVE_TIMEOUT_S = 35.0          # 下沉到 target_depth 的 SET 超时 (s)

# ── 阶段 A：下沉过程校准（浅水自动降级跳过）────────────────────────────────
_DIVE_CALIB_ENABLED = True      # 是否在下沉过程中做 (vz, front_dv) 互相关校准
_MIN_DIVE_DELTA_M = 0.45        # 启用下沉校准所需的最小下潜深度差 (m)；小于此值自动降级跳过

# ── 阶段 B：到位后原地微摆头校准（保持 target_depth 不超深）──────────────────
_YAW_CALIB_ENABLED = True       # 下沉到位后是否做微摆头 (wz, front_du) 互相关校准
_YAW_SWEEP_DEG = 10.0           # 原地微摆头幅度 (+sweep -> -sweep -> target_yaw, deg)
_YAW_STEP_TIMEOUT_S = 8.0       # 单段摆头 SET 超时 (s)
_SETTLE_AFTER_DIVE_S = 0.30     # 下沉到位后开始摆头前的短暂稳定延时 (s)

# ── 互相关求解与安全门限 ──────────────────────────────────────────────────
_RESAMPLE_HZ = 100.0            # 归一化互相关重采样频率 (Hz)
_MIN_OFFSET_S = -0.20           # 合法偏置下限 (s)
_MAX_OFFSET_S = 0.30            # 合法偏置上限 (s)
_MIN_CORR = 0.65                # 采信所需的最小归一化互相关绝对值 |r|
_MIN_FLOW_SAMPLES = 8           # 最少有效光流帧数
_MIN_FLOW_RESPONSE = 0.05       # phaseCorrelate 最小响应置信度（过滤纯蓝水无纹理帧）
_DIVE_WEIGHT = 1.0              # 双阶段融合时下沉阶段权重
_YAW_WEIGHT = 2.5               # 双阶段融合时微摆头阶段权重（与景深无关，精度更高）
_DEFAULT_OFFSET_S = 0.0         # 校准失败或全部降级时的安全回退偏置 (s)


def _unwrap_angles_deg(angles_deg: np.ndarray) -> np.ndarray:
    """Unwrap degree angles continuously before taking time derivatives."""
    return np.degrees(np.unwrap(np.radians(angles_deg)))


def estimate_time_offset_ncc(
    pose_times: np.ndarray,
    pose_vel: np.ndarray,
    flow_times: np.ndarray,
    flow_rate: np.ndarray,
    *,
    resample_hz: float = _RESAMPLE_HZ,
    min_offset_s: float = _MIN_OFFSET_S,
    max_offset_s: float = _MAX_OFFSET_S,
) -> Optional[tuple[float, float]]:
    """Estimate ``offset_s`` maximizing ``|NCC(pose_vel(t + offset), flow_rate(t))|``.

    Convention: ``t_pose = t_cam + offset_s``.
    Returns ``(offset_s, abs_corr)`` or ``None`` if overlap/variance is insufficient.
    """
    if len(pose_times) < 6 or len(flow_times) < 6:
        return None

    t_start = max(float(pose_times[0]), float(flow_times[0]))
    t_end = min(float(pose_times[-1]), float(flow_times[-1]))
    span = t_end - t_start
    if span < 0.4:
        return None

    dt = 1.0 / float(resample_hz)
    grid = np.arange(t_start, t_end, dt, dtype=np.float64)
    if len(grid) < 20:
        return None

    p_sig = np.interp(grid, pose_times, pose_vel)
    f_sig = np.interp(grid, flow_times, flow_rate)

    # Zero-mean normalization
    p_sig = p_sig - float(np.mean(p_sig))
    f_sig = f_sig - float(np.mean(f_sig))
    p_std = float(np.std(p_sig))
    f_std = float(np.std(f_sig))
    if p_std < 1e-6 or f_std < 1e-6:
        return None

    k_min = int(math.floor(min_offset_s / dt))
    k_max = int(math.ceil(max_offset_s / dt))
    n = len(grid)

    best_abs_r = -1.0
    best_k = 0
    scores: dict[int, float] = {}

    for k in range(k_min, k_max + 1):
        # Compare pose(t + k*dt) with flow(t)
        if k >= 0:
            p_slice = p_sig[k:]
            f_slice = f_sig[:n - k]
        else:
            p_slice = p_sig[:n + k]
            f_slice = f_sig[-k:]
        if len(p_slice) < 15:
            continue
        denom = float(np.linalg.norm(p_slice) * np.linalg.norm(f_slice))
        if denom < 1e-9:
            continue
        r = abs(float(np.dot(p_slice, f_slice)) / denom)
        scores[k] = r
        if r > best_abs_r:
            best_abs_r = r
            best_k = k

    if best_abs_r < 0.0:
        return None

    # Sub-sample parabolic refinement around best_k
    refined_k = float(best_k)
    if (best_k - 1) in scores and (best_k + 1) in scores:
        y_l = scores[best_k - 1]
        y_c = scores[best_k]
        y_r = scores[best_k + 1]
        denom = (y_l - 2.0 * y_c + y_r)
        if abs(denom) > 1e-12:
            delta = 0.5 * (y_l - y_r) / denom
            if -0.5 <= delta <= 0.5:
                refined_k += delta

    offset_s = float(np.clip(refined_k * dt, min_offset_s, max_offset_s))
    return offset_s, float(best_abs_r)


class TimeSyncCalibrator:
    """出发下潜 + 微摆头双阶段时间戳自校准子任务。"""

    def __init__(self, node, params: dict, *, clock=time.monotonic, sleep=time.sleep):
        self._node = node
        self._params = dict(params or {})
        self._clock = clock
        self._sleep = sleep
        self._logger = node.get_logger()
        self._stopped = False

        # 下沉与安全深度红线参数
        self._target_depth = max(0.2, float(self._params.get('target_depth', _TARGET_DEPTH_M)))
        self._target_yaw = float(self._params.get('target_yaw', _TARGET_YAW_DEG))
        self._dive_timeout = max(5.0, float(self._params.get('dive_timeout_s', _DIVE_TIMEOUT_S)))

        # 阶段 A（下沉校准）与浅水降级参数
        self._dive_calib_enabled = bool(
            self._params.get('dive_calib_enabled', _DIVE_CALIB_ENABLED)
        )
        self._min_dive_delta_m = max(
            0.05, float(self._params.get('min_dive_delta_m', _MIN_DIVE_DELTA_M))
        )

        # 阶段 B（微摆头校准）参数
        self._yaw_calib_enabled = bool(
            self._params.get('yaw_calib_enabled', _YAW_CALIB_ENABLED)
        )
        self._yaw_sweep_deg = abs(float(
            self._params.get('yaw_sweep_deg', _YAW_SWEEP_DEG)
        ))
        self._yaw_step_timeout = max(
            2.0, float(self._params.get('yaw_step_timeout_s', _YAW_STEP_TIMEOUT_S))
        )
        self._settle_after_dive_s = max(
            0.0, float(self._params.get('settle_after_dive_s', _SETTLE_AFTER_DIVE_S))
        )

        # 互相关与安全门限参数
        self._resample_hz = max(20.0, float(self._params.get('resample_hz', _RESAMPLE_HZ)))
        self._min_offset_s = float(self._params.get('min_offset_s', _MIN_OFFSET_S))
        self._max_offset_s = float(self._params.get('max_offset_s', _MAX_OFFSET_S))
        self._min_corr = float(self._params.get('min_corr', _MIN_CORR))
        self._min_flow_samples = max(
            4, int(self._params.get('min_flow_samples', _MIN_FLOW_SAMPLES))
        )
        self._min_flow_response = float(
            self._params.get('min_flow_response', _MIN_FLOW_RESPONSE)
        )
        self._dive_weight = max(0.0, float(self._params.get('dive_weight', _DIVE_WEIGHT)))
        self._yaw_weight = max(0.0, float(self._params.get('yaw_weight', _YAW_WEIGHT)))
        self._default_offset_s = float(
            self._params.get('default_offset_s', _DEFAULT_OFFSET_S)
        )

        # 采样缓存
        self._lock = threading.RLock()
        self._collecting = False
        self._pose_samples: list[tuple[float, float, float]] = []  # (stamp_s, z, yaw_deg)
        self._flow_samples: list[tuple[float, float, float, float]] = []  # (stamp_s, du, dv, resp)
        self._last_z: Optional[float] = None

        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._pub_offset = node.create_publisher(
            Float64, '/perception/camera_time_offset', qos
        )
        self._subs = [
            node.create_subscription(
                PoseInfo, '/basic_motion/pose_info', self._pose_cb, 50
            ),
            node.create_subscription(
                Vector3Stamped, '/perception/optical_flow/front', self._flow_cb, 50
            ),
        ]

        self._logger.info(
            f'TimeSyncCalibrator created: target_depth={self._target_depth:.2f}m (hard ceiling), '
            f'min_dive_delta={self._min_dive_delta_m:.2f}m, '
            f'dive_calib={self._dive_calib_enabled}, '
            f'yaw_calib={self._yaw_calib_enabled}(±{self._yaw_sweep_deg:.1f}°)'
        )

    def _is_cancelled(self) -> bool:
        return bool(self._stopped or getattr(self._node, 'stopped', False))

    def _pose_cb(self, msg: PoseInfo) -> None:
        t = msg.stamp.sec + msg.stamp.nanosec * 1e-9
        z = float(msg.robot_z)
        yaw = float(msg.robot_yaw)
        with self._lock:
            self._last_z = z
            if self._collecting and t > 0.0:
                self._pose_samples.append((t, z, yaw))

    def _flow_cb(self, msg: Vector3Stamped) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        resp = float(msg.vector.z)
        if t <= 0.0 or resp < self._min_flow_response:
            return
        with self._lock:
            if self._collecting:
                self._flow_samples.append(
                    (t, float(msg.vector.x), float(msg.vector.y), resp)
                )

    def _begin_capture(self) -> None:
        with self._lock:
            self._pose_samples.clear()
            self._flow_samples.clear()
            self._collecting = True

    def _end_capture(self):
        with self._lock:
            self._collecting = False
            poses = list(self._pose_samples)
            flows = list(self._flow_samples)
        return poses, flows

    def _current_depth(self) -> float:
        with self._lock:
            if self._last_z is not None:
                return self._last_z
        pose = getattr(self._node, '_robot_pose', None)
        if pose is not None and len(pose) >= 3:
            return float(pose[2])
        return float(getattr(self._node, '_cmd_z', 0.0))

    def _solve_segment(self, poses, flows, axis: str) -> Optional[tuple[float, float]]:
        """axis='dive' -> (vz, dv); axis='yaw' -> (wz, du)."""
        if len(poses) < 8 or len(flows) < self._min_flow_samples:
            return None
        pt = np.array([p[0] for p in poses], dtype=np.float64)
        # Keep strictly increasing pose timestamps
        keep = np.concatenate(([True], np.diff(pt) > 1e-4))
        pt = pt[keep]
        if len(pt) < 8:
            return None
        if axis == 'dive':
            vals = np.array([p[1] for p in poses], dtype=np.float64)[keep]
            vel = np.gradient(vals, pt)
            ft = np.array([f[0] for f in flows], dtype=np.float64)
            fval = np.array([f[2] for f in flows], dtype=np.float64)  # dv
        else:
            yaws = np.array([p[2] for p in poses], dtype=np.float64)[keep]
            vel = np.gradient(_unwrap_angles_deg(yaws), pt)
            ft = np.array([f[0] for f in flows], dtype=np.float64)
            fval = np.array([f[1] for f in flows], dtype=np.float64)  # du

        fkeep = np.concatenate(([True], np.diff(ft) > 1e-4))
        ft = ft[fkeep]
        fval = fval[fkeep]
        if len(ft) < self._min_flow_samples:
            return None

        return estimate_time_offset_ncc(
            pt,
            vel,
            ft,
            fval,
            resample_hz=self._resample_hz,
            min_offset_s=self._min_offset_s,
            max_offset_s=self._max_offset_s,
        )

    def _publish_offset(self, offset_s: float) -> None:
        self._pub_offset.publish(Float64(data=float(offset_s)))
        if hasattr(self._node, '_camera_time_offset_s'):
            self._node._camera_time_offset_s = float(offset_s)

    def execute(self) -> bool:
        """执行下沉（严格 <= target_depth）+ 可选下沉校准 + 微摆头校准并发布偏置。"""
        start_z = self._current_depth()
        safe_z = self._target_depth
        dive_delta = safe_z - start_z

        # ── 阶段 A：下沉到 target_depth（绝不超出 safe_z）────────────────────
        run_dive_calib = self._dive_calib_enabled and (dive_delta >= self._min_dive_delta_m)
        if self._dive_calib_enabled and not run_dive_calib:
            self._logger.warn(
                f'TimeSyncCalibrator: dive_delta={dive_delta:.2f}m < '
                f'min_dive_delta={self._min_dive_delta_m:.2f}m -> '
                f'降级跳过下沉校准（防触底/信号不足），仅下沉至 z={safe_z:.2f}m'
            )

        dive_result: Optional[tuple[float, float]] = None
        if run_dive_calib:
            self._begin_capture()

        ok, msg = self._node._send_action_goal(
            BasicMotion.Goal.SET,
            [
                float(getattr(self._node, '_cmd_x', 0.0)),
                float(getattr(self._node, '_cmd_y', 0.0)),
                safe_z,
                float(getattr(self._node, '_cmd_yaw', 0.0)),
            ],
            'z',
            timeout=self._dive_timeout,
        )
        if run_dive_calib:
            poses_a, flows_a = self._end_capture()
            dive_result = self._solve_segment(poses_a, flows_a, 'dive')
            self._logger.info(
                f'TimeSyncCalibrator [Stage A dive]: poses={len(poses_a)}, '
                f'flows={len(flows_a)}, result={dive_result}'
            )

        if not ok:
            self._logger.error(f'TimeSyncCalibrator: dive to z={safe_z:.2f}m failed: {msg}')
            self._publish_offset(self._default_offset_s)
            return False

        self._node._cmd_z = safe_z
        if self._is_cancelled():
            return False

        if self._settle_after_dive_s > 0.0:
            self._sleep(self._settle_after_dive_s)

        # ── 阶段 B：保持 safe_z 不变，原地微摆头校准 ─────────────────────────
        yaw_result: Optional[tuple[float, float]] = None
        if self._yaw_calib_enabled and self._yaw_sweep_deg > 1.0 and not self._is_cancelled():
            self._begin_capture()
            sweep_targets = (
                self._target_yaw + self._yaw_sweep_deg,
                self._target_yaw - self._yaw_sweep_deg,
                self._target_yaw,
            )
            for yaw_cmd in sweep_targets:
                if self._is_cancelled():
                    break
                try:
                    ok_y, msg_y = self._node._send_action_goal(
                        BasicMotion.Goal.SET,
                        [
                            float(getattr(self._node, '_cmd_x', 0.0)),
                            float(getattr(self._node, '_cmd_y', 0.0)),
                            safe_z,
                            yaw_cmd,
                        ],
                        'zrz',
                        timeout=self._yaw_step_timeout,
                        tolerance=(0.50, 0.50, 0.15, 3.0),
                    )
                except TypeError:
                    ok_y, msg_y = self._node._send_action_goal(
                        BasicMotion.Goal.SET,
                        [
                            float(getattr(self._node, '_cmd_x', 0.0)),
                            float(getattr(self._node, '_cmd_y', 0.0)),
                            safe_z,
                            yaw_cmd,
                        ],
                        'zrz',
                        timeout=self._yaw_step_timeout,
                    )
                if ok_y:
                    self._node._cmd_yaw = yaw_cmd
                else:
                    self._logger.warn(f'TimeSyncCalibrator: yaw sweep {yaw_cmd:.1f}° failed: {msg_y}')
            poses_b, flows_b = self._end_capture()
            yaw_result = self._solve_segment(poses_b, flows_b, 'yaw')
            self._logger.info(
                f'TimeSyncCalibrator [Stage B yaw]: poses={len(poses_b)}, '
                f'flows={len(flows_b)}, result={yaw_result}'
            )

        # ── 融合与安全门限 ──────────────────────────────────────────────────
        valid_terms: list[tuple[float, float, str]] = []  # (offset_s, weight, label)
        if dive_result is not None and dive_result[1] >= self._min_corr:
            valid_terms.append((dive_result[0], self._dive_weight * (dive_result[1] ** 2), 'dive'))
        if yaw_result is not None and yaw_result[1] >= self._min_corr:
            valid_terms.append((yaw_result[0], self._yaw_weight * (yaw_result[1] ** 2), 'yaw'))

        if valid_terms:
            w_sum = sum(w for _, w, _ in valid_terms)
            final_offset = sum(o * w for o, w, _ in valid_terms) / max(w_sum, 1e-9)
            final_offset = float(np.clip(final_offset, self._min_offset_s, self._max_offset_s))
            sources = '+'.join(lbl for _, _, lbl in valid_terms)
            self._logger.info(
                f'TimeSyncCalibrator: CALIBRATED camera_time_offset_s = '
                f'{final_offset * 1000.0:+.1f} ms (sources={sources})'
            )
        else:
            final_offset = self._default_offset_s
            self._logger.warn(
                f'TimeSyncCalibrator: correlation below min_corr={self._min_corr:.2f} '
                f'(dive={dive_result}, yaw={yaw_result}) -> fallback offset='
                f'{final_offset * 1000.0:+.1f} ms'
            )

        self._publish_offset(final_offset)
        return True

    def destroy(self) -> None:
        self._stopped = True
        for sub in self._subs:
            self._node.destroy_subscription(sub)
        self._subs.clear()
        self._logger.info('TimeSyncCalibrator destroyed')
