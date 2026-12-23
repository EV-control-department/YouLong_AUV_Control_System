"""感知观测时间窗缓存（可复用的轻量环形缓冲区）。

用于在浑水/闪断/横移惯性导致目标暂时丢失时，回溯“在哪个时间戳、机器人位于何处
看到了目标（及其可选的 3D 世界坐标）”，从而支持：
1. 折返回上次清晰看到目标的位姿重试观测与对准；
2. 利用缓存窗口内的中位数 3D 坐标或最后一次观测位置做受控盲冲兜底。

零 ROS 依赖，线程安全，可直接被 ``gate_passer`` / ``drum_approacher`` / ``flare_bumper`` 复用。
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import statistics
import threading
import time


@dataclass(frozen=True)
class Sighting:
    """单条带时间戳的感知观测快照。"""

    stamp: float
    label: str
    pose: tuple[float, float, float, float]
    world_xyz: tuple[float, float, float] | None = None
    pixel_x: float | None = None
    confidence: float = 0.0


class PerceptionMemoryWindow:
    """按时间窗口和条数上限缓存目标观测的线程安全环形缓冲区。"""

    def __init__(
        self,
        max_entries: int = 120,
        max_age_s: float = 30.0,
        *,
        clock=time.monotonic,
    ):
        self._max_entries = max(1, int(max_entries))
        self._max_age_s = max(0.1, float(max_age_s))
        self._clock = clock
        self._lock = threading.RLock()
        self._items: deque[Sighting] = deque(maxlen=self._max_entries)

    def clear(self) -> None:
        with self._lock:
            self._items.clear()

    def record(
        self,
        label: str,
        pose: tuple[float, float, float, float],
        *,
        world_xyz: tuple[float, float, float] | None = None,
        pixel_x: float | None = None,
        confidence: float = 0.0,
        stamp: float | None = None,
    ) -> None:
        ts = float(self._clock() if stamp is None else stamp)
        p = (float(pose[0]), float(pose[1]), float(pose[2]), float(pose[3]))
        w = (
            (float(world_xyz[0]), float(world_xyz[1]), float(world_xyz[2]))
            if world_xyz is not None
            else None
        )
        item = Sighting(
            stamp=ts,
            label=str(label),
            pose=p,
            world_xyz=w,
            pixel_x=float(pixel_x) if pixel_x is not None else None,
            confidence=float(confidence),
        )
        with self._lock:
            self._items.append(item)

    def recent(
        self,
        label: str | None = None,
        *,
        max_age_s: float | None = None,
        now: float | None = None,
    ) -> list[Sighting]:
        cur = float(self._clock() if now is None else now)
        age = self._max_age_s if max_age_s is None else max(0.1, float(max_age_s))
        with self._lock:
            return [
                s for s in self._items
                if (cur - s.stamp) <= age and (label is None or s.label == label)
            ]

    def best_pose(
        self,
        label: str | None = None,
        *,
        max_age_s: float | None = None,
        now: float | None = None,
    ) -> tuple[float, float, float, float] | None:
        """优先返回最近带 3D 坐标观测的机器人位姿；其次返回最近任意观测位姿。"""
        items = self.recent(label=label, max_age_s=max_age_s, now=now)
        if not items:
            return None
        with_xyz = [s for s in items if s.world_xyz is not None]
        chosen = with_xyz[-1] if with_xyz else items[-1]
        return chosen.pose

    def median_world_xyz(
        self,
        label: str | None = None,
        *,
        max_age_s: float | None = None,
        now: float | None = None,
    ) -> tuple[float, float, float] | None:
        """返回窗口内有效 3D 观测的中位数坐标 (x, y, z)，抑制单帧离群点。"""
        items = [
            s.world_xyz
            for s in self.recent(label=label, max_age_s=max_age_s, now=now)
            if s.world_xyz is not None
        ]
        if not items:
            return None
        return (
            float(statistics.median(p[0] for p in items)),
            float(statistics.median(p[1] for p in items)),
            float(statistics.median(p[2] for p in items)),
        )
