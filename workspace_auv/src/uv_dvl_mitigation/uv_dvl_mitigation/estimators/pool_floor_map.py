"""Online 2D spatial pool-floor depth map learned from depth + DVL altitude."""

from __future__ import annotations

import collections
import math

import numpy as np


class PoolFloorMap:
    """Maintains an online 2D grid of absolute floor depth ``Z_floor(x, y) = depth + alt_vert``.

    Silently learns the pool bathymetry during healthy DVL operation and supplies
    a DVL-independent altitude estimate ``h_map = Z_floor(x, y) - depth`` during
    DVL lock-loss, altitude clamping, blind-zone false-locks, or INS dropouts.
    """

    def __init__(
        self,
        cell_size_m: float = 1.0,
        max_cell_samples: int = 80,
        max_global_samples: int = 400,
        floor_percentile: float = 65.0,
    ) -> None:
        self.cell_size_m = float(cell_size_m)
        self.max_cell_samples = int(max_cell_samples)
        self.max_global_samples = int(max_global_samples)
        self.floor_percentile = float(floor_percentile)
        self.cells: dict[tuple[int, int], collections.deque[float]] = {}
        self.global_buf: collections.deque[float] = collections.deque(maxlen=self.max_global_samples)
        self._last_raw_alt: float | None = None

    def reset(self) -> None:
        self.cells.clear()
        self.global_buf.clear()
        self._last_raw_alt = None

    def _cell_key(self, x: float, y: float) -> tuple[int, int]:
        return (int(math.floor(x / self.cell_size_m)), int(math.floor(y / self.cell_size_m)))

    @property
    def has_map(self) -> bool:
        return len(self.global_buf) >= 10

    def query_floor_z(self, x: float, y: float) -> float | None:
        """Return estimated absolute floor depth at ``(x, y)`` or ``None`` before warmup."""
        if not self.has_map:
            return None
        key = self._cell_key(x, y)
        buf = self.cells.get(key)
        if buf is not None and len(buf) >= 5:
            return float(np.percentile(buf, self.floor_percentile))
        neighbors: list[float] = []
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nb = self.cells.get((key[0] + dx, key[1] + dy))
                if nb is not None and len(nb) >= 5:
                    neighbors.append(float(np.percentile(nb, self.floor_percentile)))
        if neighbors:
            return float(np.median(neighbors))
        return float(np.percentile(self.global_buf, self.floor_percentile))

    def predict_altitude(self, x: float, y: float, depth_m: float | None) -> float | None:
        """Predict height above floor from ``Z_floor(x, y) - depth_m``."""
        if depth_m is None or not math.isfinite(depth_m):
            return None
        z_floor = self.query_floor_z(x, y)
        if z_floor is None:
            return None
        return z_floor - depth_m

    def update(
        self,
        x: float,
        y: float,
        depth_m: float | None,
        alt_dvl_m: float,
        roll_rad: float = 0.0,
        pitch_rad: float = 0.0,
    ) -> bool:
        """Update map from a verified healthy DVL sample. Returns ``True`` if accepted."""
        if depth_m is None or not (math.isfinite(depth_m) and math.isfinite(alt_dvl_m)):
            return False
        if alt_dvl_m < 0.35 or alt_dvl_m > 3.5:
            return False
        if abs(alt_dvl_m - 1.00) < 1e-3:  # known 0x0d clamp sentinel
            return False
        if abs(roll_rad) > math.radians(15.0) or abs(pitch_rad) > math.radians(15.0):
            return False
        prev_alt = self._last_raw_alt
        self._last_raw_alt = alt_dvl_m
        if prev_alt is not None and abs(alt_dvl_m - prev_alt) > 0.25:
            return False

        alt_vert = alt_dvl_m * math.cos(roll_rad) * math.cos(pitch_rad)
        z_floor = depth_m + alt_vert
        if self.has_map:
            z_global = float(np.median(self.global_buf))
            if abs(z_floor - z_global) > 0.80:
                return False

        key = self._cell_key(x, y)
        if key not in self.cells:
            self.cells[key] = collections.deque(maxlen=self.max_cell_samples)
        self.cells[key].append(z_floor)
        self.global_buf.append(z_floor)
        return True
