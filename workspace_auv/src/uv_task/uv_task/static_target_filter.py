"""静止目标 3D 位置逆方差加权卡尔曼滤波器（含新息门限与野值簇重置）。

专为水下双目测距场景设计：
- 目标（如导航门、蓝桶、立标）在世界系下静止，状态转移 ``x_{k+1} = x_k``，零滞后；
- 双目测距标准差近似 ``σ_Z ∝ Z^2``，故观测方差建模为 ``R(d) = σ_0^2 + c * d^4``：
  远距（如 10 m）观测方差大、权重小；近距（如 3 m）看清后权重自动放大百倍覆盖远距粗值；
- 新息门限（Innovation Gate）直接丢弃浑水偶发误检/离群跳点；
  若连续 ``reset_streak`` 次出现离群观测，则认为早期锁定了误检，自动重置为新观测。

零 ROS 依赖，线程安全，可直接被 ``gate_passer`` / ``drum_approacher`` / ``flare_bumper`` 复用。
"""

from __future__ import annotations

import math
import threading


class StaticTargetFilter:
    """静止 3D 目标的轻量逆方差加权卡尔曼估计器。"""

    def __init__(
        self,
        *,
        base_std_m: float = 0.08,
        dist_coeff: float = 1e-4,
        gate_min_m: float = 0.80,
        gate_sigma: float = 3.0,
        reset_streak: int = 5,
    ):
        self._base_var = max(1e-6, float(base_std_m) ** 2)
        self._dist_coeff = max(0.0, float(dist_coeff))
        self._gate_min_m = max(0.10, float(gate_min_m))
        self._gate_sigma = max(1.0, float(gate_sigma))
        self._reset_streak = max(1, int(reset_streak))
        self._lock = threading.RLock()
        self.reset()

    def reset(self) -> None:
        with self._lock:
            self._x: float | None = None
            self._y: float | None = None
            self._z: float | None = None
            self._var: float | None = None
            self._count: int = 0
            self._rejected: int = 0
            self._outlier_streak: int = 0

    def _obs_var(self, distance_m: float) -> float:
        d = max(0.0, float(distance_m))
        return self._base_var + self._dist_coeff * (d ** 4)

    def update(
        self,
        xyz: tuple[float, float, float],
        distance_m: float,
    ) -> bool:
        """融合一次 3D 观测；返回 True 表示被接受，False 表示被新息门限拒绝。"""
        mx, my, mz = float(xyz[0]), float(xyz[1]), float(xyz[2])
        if not (math.isfinite(mx) and math.isfinite(my) and math.isfinite(mz)):
            return False
        r_var = self._obs_var(distance_m)

        with self._lock:
            if self._x is None or self._var is None:
                self._x, self._y, self._z = mx, my, mz
                self._var = r_var
                self._count = 1
                self._outlier_streak = 0
                return True

            innov = math.hypot(mx - self._x, my - self._y)
            gate = max(self._gate_min_m, self._gate_sigma * math.sqrt(self._var + r_var))
            if innov > gate:
                self._rejected += 1
                self._outlier_streak += 1
                if self._outlier_streak >= self._reset_streak:
                    # 连续多次一致偏离旧估计，说明早期可能是远距误检，重置到新簇
                    self._x, self._y, self._z = mx, my, mz
                    self._var = r_var
                    self._count = 1
                    self._outlier_streak = 0
                    return True
                return False

            # 标量逆方差加权卡尔曼更新
            self._outlier_streak = 0
            k_gain = self._var / (self._var + r_var)
            self._x += k_gain * (mx - self._x)
            self._y += k_gain * (my - self._y)
            self._z += k_gain * (mz - self._z)
            self._var = (1.0 - k_gain) * self._var
            self._count += 1
            return True

    @property
    def estimate(self) -> tuple[float, float, float] | None:
        with self._lock:
            if self._x is None:
                return None
            return (self._x, self._y, self._z)

    @property
    def std_m(self) -> float:
        with self._lock:
            if self._var is None:
                return float('inf')
            return math.sqrt(max(0.0, self._var))

    @property
    def count(self) -> int:
        with self._lock:
            return self._count

    @property
    def rejected(self) -> int:
        with self._lock:
            return self._rejected

    def is_reliable(self, min_count: int = 3, max_std_m: float = 0.25) -> bool:
        with self._lock:
            return (
                self._x is not None
                and self._var is not None
                and self._count >= max(1, int(min_count))
                and math.sqrt(max(0.0, self._var)) <= float(max_std_m)
            )
