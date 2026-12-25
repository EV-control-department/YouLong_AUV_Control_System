"""Harmonic Potential Field (HPF) 2D local receding-horizon path planner.

Pure Python + NumPy port of ``pre-research/harmonic_potential_field_sim.py`` and
``pre-research/harmonic_sauvc_online_sim.py`` for online AUV navigation.

Key properties:
  - Solves Laplace's equation ``nabla^2 psi = 0`` with Dirichlet boundary conditions
    (``psi = 1`` at goal, ``psi = 0`` on obstacles/walls), guaranteed free of local
    minima in any connected 2D free space.
  - Vectorized Red-Black SOR + Gauss-Seidel post-smoothing (~25-45 ms on a 65x65
    local sliding window).
  - Traces smooth paths along ``+grad(log psi) / ||grad||`` via RK2 midpoint
    integration, avoiding IEEE-754 underflow far behind narrow passages.
  - Supports uncertainty-adaptive obstacle inflation driven by
    ``uv_msgs/ObjectPosition`` quality/residual fields.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Optional, Sequence

import numpy as np

from .tangent_planner import plan_tangent_visibility_path


@dataclass(frozen=True)
class FieldObstacle:
    """2D obstacle in the navigation frame (mission/odom XY)."""

    x: float
    y: float
    radius: float = 0.15
    quality: float = 1.0       # [0, 1] from ObjectPosition.localization_quality
    residual_m: float = 0.0    # [m] from ObjectPosition.ray_residual_m
    class_id: int = -1
    label: str = ''

    def estimated_sigma(self) -> float:
        """Convert quality/residual heuristic into an isotropic uncertainty sigma [m]."""
        q = max(0.05, min(1.0, float(self.quality)))
        # Inverse of quality = 1 / (1 + 1.8 * sigma) from pre-research online sim
        sigma_from_q = (1.0 / q - 1.0) / 1.8
        return float(max(sigma_from_q, max(0.0, float(self.residual_m))))


@dataclass
class LocalHpfGrid:
    """Sliding local occupancy grid centered near the AUV."""

    x0: float
    y0: float
    width: float
    height: float
    resolution: float
    xs: np.ndarray
    ys: np.ndarray
    obstacles: np.ndarray
    goal_local_xy: tuple[float, float]
    goal_idx: tuple[int, int]
    goal_world_xy: tuple[float, float]

    @property
    def ny(self) -> int:
        return len(self.ys)

    @property
    def nx(self) -> int:
        return len(self.xs)

    def local_to_grid(self, lx: float, ly: float) -> tuple[int, int]:
        ix = int(np.clip(round(lx / self.resolution), 0, self.nx - 1))
        iy = int(np.clip(round(ly / self.resolution), 0, self.ny - 1))
        return ix, iy


def build_local_hpf_grid(
    robot_xy: tuple[float, float],
    goal_xy: tuple[float, float],
    obstacles: Sequence[FieldObstacle],
    *,
    win_size: float = 16.0,
    resolution: float = 0.25,
    robot_radius: float = 0.45,
    adaptive_inflation: bool = True,
    k_sigma: float = 1.8,
    max_extra_inflate: float = 0.90,
    bounds_xy: Optional[tuple[float, float, float, float]] = None,
) -> LocalHpfGrid:
    """Build a sliding local HPF grid in navigation/odom XY coordinates.

    Args:
        robot_xy: current AUV (x, y) [m].
        goal_xy: global target (x, y) [m].
        obstacles: perceived obstacles in the same frame as robot_xy / goal_xy.
        win_size: side length of the square local window [m].
        resolution: grid cell size [m].
        robot_radius: base AUV safety inflation radius [m].
        adaptive_inflation: expand uncertain obstacles by ``k_sigma * sigma``.
        k_sigma: multiplier on estimated position uncertainty sigma.
        max_extra_inflate: cap on extra uncertainty inflation [m].
        bounds_xy: optional ``(xmin, xmax, ymin, ymax)`` hard workspace walls [m].
    """
    half = 0.5 * win_size
    if bounds_xy is not None:
        bxmin, bxmax, bymin, bymax = bounds_xy
        w = min(win_size, max(2.0 * resolution, bxmax - bxmin))
        h = min(win_size, max(2.0 * resolution, bymax - bymin))
        x0 = float(np.clip(robot_xy[0] - half, bxmin, max(bxmin, bxmax - w)))
        y0 = float(np.clip(robot_xy[1] - half, bymin, max(bymin, bymax - h)))
    else:
        w = win_size
        h = win_size
        x0 = float(robot_xy[0] - half)
        y0 = float(robot_xy[1] - half)

    nx = max(9, int(round(w / resolution)) + 1)
    ny = max(9, int(round(h / resolution)) + 1)
    xs = np.linspace(0.0, w, nx)
    ys = np.linspace(0.0, h, ny)
    X, Y = np.meshgrid(xs, ys)

    obs = np.zeros((ny, nx), dtype=bool)
    # Outer window boundary acts as repulsive Dirichlet wall
    obs[0, :] = obs[-1, :] = True
    obs[:, 0] = obs[:, -1] = True

    if bounds_xy is not None:
        bxmin, bxmax, bymin, bymax = bounds_xy
        Xw = X + x0
        Yw = Y + y0
        obs |= (
            (Xw <= bxmin + robot_radius)
            | (Xw >= bxmax - robot_radius)
            | (Yw <= bymin + robot_radius)
            | (Yw >= bymax - robot_radius)
        )

    for ob in obstacles:
        extra = (
            min(k_sigma * ob.estimated_sigma(), max_extra_inflate)
            if adaptive_inflation
            else 0.0
        )
        r_inf = max(0.05, float(ob.radius)) + robot_radius + extra
        lx = float(ob.x) - x0
        ly = float(ob.y) - y0
        if lx < -r_inf or lx > w + r_inf or ly < -r_inf or ly > h + r_inf:
            continue
        obs |= ((X - lx) ** 2 + (Y - ly) ** 2) <= (r_inf ** 2)

    # Guarantee current robot neighborhood is free (prevents lockup if noisy
    # inflation briefly overlaps the vehicle).
    rx = float(np.clip(robot_xy[0] - x0, resolution, w - resolution))
    ry = float(np.clip(robot_xy[1] - y0, resolution, h - resolution))
    rxi = int(np.clip(round(rx / resolution), 1, nx - 2))
    ryi = int(np.clip(round(ry / resolution), 1, ny - 2))
    obs[max(1, ryi - 1):min(ny - 1, ryi + 2), max(1, rxi - 1):min(nx - 1, rxi + 2)] = False

    # Project global goal into the interior of the local window
    gx_w = float(np.clip(goal_xy[0], x0 + 2.0 * resolution, x0 + w - 2.0 * resolution))
    gy_w = float(np.clip(goal_xy[1], y0 + 2.0 * resolution, y0 + h - 2.0 * resolution))
    gx_l = gx_w - x0
    gy_l = gy_w - y0
    gxi = int(np.clip(round(gx_l / resolution), 1, nx - 2))
    gyi = int(np.clip(round(gy_l / resolution), 1, ny - 2))

    # Snap projected goal to nearest free cell if it fell inside an inflated disk
    if obs[gyi, gxi]:
        free_y, free_x = np.nonzero(~obs[1:-1, 1:-1])
        free_y += 1
        free_x += 1
        if len(free_x) > 0:
            d2 = (free_x - gxi) ** 2 + (free_y - gyi) ** 2
            best = int(np.argmin(d2))
            gxi, gyi = int(free_x[best]), int(free_y[best])
            gx_l, gy_l = float(xs[gxi]), float(ys[gyi])
            gx_w, gy_w = gx_l + x0, gy_l + y0

    return LocalHpfGrid(
        x0=x0,
        y0=y0,
        width=w,
        height=h,
        resolution=resolution,
        xs=xs,
        ys=ys,
        obstacles=obs,
        goal_local_xy=(gx_l, gy_l),
        goal_idx=(gxi, gyi),
        goal_world_xy=(gx_w, gy_w),
    )


def solve_harmonic_potential(
    grid: LocalHpfGrid,
    *,
    omega: Optional[float] = None,
    max_iter: int = 1200,
    tol: float = 1e-6,
    check_every: int = 40,
    smooth_sweeps: int = 40,
) -> tuple[np.ndarray, int, float]:
    """Solve ``nabla^2 psi = 0`` via vectorized Red-Black SOR + GS smoothing.

    Returns ``(psi, iterations, elapsed_ms)``.
    """
    t0 = time.perf_counter()
    ny, nx = grid.ny, grid.nx
    gx, gy = grid.goal_idx

    if omega is None:
        n_eff = max(nx, ny)
        omega = min(1.92, 2.0 / (1.0 + math.sin(math.pi / n_eff)))

    psi = np.full((ny, nx), 1e-6, dtype=np.float64)
    psi[grid.obstacles] = 0.0
    psi[gy, gx] = 1.0

    fixed = grid.obstacles.copy()
    fixed[gy, gx] = True

    jj, ii = np.indices((ny - 2, nx - 2))
    red_mask = ((jj + ii) % 2 == 0) & (~fixed[1:-1, 1:-1])
    black_mask = ((jj + ii) % 2 == 1) & (~fixed[1:-1, 1:-1])
    interior = psi[1:-1, 1:-1]
    free_int = ~fixed[1:-1, 1:-1]

    iters = 0
    for it in range(1, max_iter + 1):
        iters = it
        prev = interior.copy() if (it % check_every == 0 or it == 1) else None

        avg_r = 0.25 * (
            psi[:-2, 1:-1] + psi[2:, 1:-1] + psi[1:-1, :-2] + psi[1:-1, 2:]
        )
        interior[red_mask] += omega * (avg_r[red_mask] - interior[red_mask])

        avg_b = 0.25 * (
            psi[:-2, 1:-1] + psi[2:, 1:-1] + psi[1:-1, :-2] + psi[1:-1, 2:]
        )
        interior[black_mask] += omega * (avg_b[black_mask] - interior[black_mask])

        if prev is not None:
            diff = np.abs(interior - prev)
            abs_res = float(np.max(diff))
            denom = np.maximum(np.abs(interior), 1e-300)
            rel_res = float(np.max(np.where(free_int, diff / denom, 0.0)))
            if abs_res < tol and rel_res < 1e-3:
                break

    for _ in range(max(0, int(smooth_sweeps))):
        avg_r = 0.25 * (
            psi[:-2, 1:-1] + psi[2:, 1:-1] + psi[1:-1, :-2] + psi[1:-1, 2:]
        )
        interior[red_mask] = avg_r[red_mask]
        avg_b = 0.25 * (
            psi[:-2, 1:-1] + psi[2:, 1:-1] + psi[1:-1, :-2] + psi[1:-1, 2:]
        )
        interior[black_mask] = avg_b[black_mask]

    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    return psi, iters, elapsed_ms


def _bilinear_sample(arr: np.ndarray, x: float, y: float, res: float) -> float:
    ny, nx = arr.shape
    fx = float(np.clip(x / res, 0.0, nx - 1.000001))
    fy = float(np.clip(y / res, 0.0, ny - 1.000001))
    ix = int(fx)
    iy = int(fy)
    tx = fx - ix
    ty = fy - iy
    return float(
        (1.0 - tx) * (1.0 - ty) * arr[iy, ix]
        + tx * (1.0 - ty) * arr[iy, ix + 1]
        + (1.0 - tx) * ty * arr[iy + 1, ix]
        + tx * ty * arr[iy + 1, ix + 1]
    )


def trace_local_hpf_path(
    grid: LocalHpfGrid,
    psi: np.ndarray,
    start_local_xy: tuple[float, float],
    *,
    step_size: Optional[float] = None,
    max_steps: int = 400,
    goal_tol: float = 0.25,
) -> tuple[np.ndarray, bool]:
    """Trace a path in local coordinates via RK2 along ``+grad(log psi)``."""
    res = grid.resolution
    if step_size is None:
        step_size = 0.45 * res

    free_pos = psi[(~grid.obstacles) & (psi > 0.0)]
    min_free = float(np.min(free_pos)) if free_pos.size else 1e-12
    obs_floor = max(min_free * 0.25, 1e-300)
    psi_safe = np.where(grid.obstacles, obs_floor, np.maximum(psi, obs_floor))
    log_psi = np.log(psi_safe)
    gy_arr, gx_arr = np.gradient(log_psi, res, res)

    def unit_pos_grad(x: float, y: float) -> Optional[np.ndarray]:
        vx = _bilinear_sample(gx_arr, x, y, res)
        vy = _bilinear_sample(gy_arr, x, y, res)
        norm = float(math.hypot(vx, vy))
        if norm < 1e-15:
            return None
        return np.array([vx / norm, vy / norm], dtype=np.float64)

    pos = np.array(start_local_xy, dtype=np.float64)
    path = [pos.copy()]
    goal = np.array(grid.goal_local_xy, dtype=np.float64)
    reached = False

    # Break exact geometric symmetry (e.g. start, obstacle, goal strictly collinear):
    # on a 1D symmetry ridge, +grad(log psi) can point straight backward away from
    # the obstacle. A tiny lateral perturbation slides off the unstable saddle into
    # the smooth harmonic flow around the obstacle.
    to_goal = goal - pos
    to_goal_norm = float(np.linalg.norm(to_goal))
    if to_goal_norm > 1e-6:
        g_dir = to_goal / to_goal_norm
        d0 = unit_pos_grad(float(pos[0]), float(pos[1]))
        if d0 is not None and float(np.dot(d0, g_dir)) < -0.85:
            perp = np.array([-g_dir[1], g_dir[0]], dtype=np.float64)
            nudged = pos + (0.35 * res) * perp
            nudged[0] = np.clip(nudged[0], 0.0, grid.width)
            nudged[1] = np.clip(nudged[1], 0.0, grid.height)
            nix, niy = grid.local_to_grid(float(nudged[0]), float(nudged[1]))
            if not grid.obstacles[niy, nix]:
                pos = nudged

    for _ in range(max_steps):
        if float(np.linalg.norm(pos - goal)) <= goal_tol:
            path.append(goal.copy())
            reached = True
            break

        d1 = unit_pos_grad(float(pos[0]), float(pos[1]))
        if d1 is None:
            break

        mid = pos + 0.5 * step_size * d1
        mid[0] = np.clip(mid[0], 0.0, grid.width)
        mid[1] = np.clip(mid[1], 0.0, grid.height)
        d2 = unit_pos_grad(float(mid[0]), float(mid[1]))
        if d2 is None:
            d2 = d1

        nxt = pos + step_size * d2
        nxt[0] = np.clip(nxt[0], 0.0, grid.width)
        nxt[1] = np.clip(nxt[1], 0.0, grid.height)

        ix, iy = grid.local_to_grid(float(nxt[0]), float(nxt[1]))
        if grid.obstacles[iy, ix]:
            nxt = pos + 0.25 * step_size * d1
            nxt[0] = np.clip(nxt[0], 0.0, grid.width)
            nxt[1] = np.clip(nxt[1], 0.0, grid.height)
            ix2, iy2 = grid.local_to_grid(float(nxt[0]), float(nxt[1]))
            if grid.obstacles[iy2, ix2]:
                break

        pos = nxt
        path.append(pos.copy())

    return np.asarray(path, dtype=np.float64), reached


def _inflated_radius(
    ob: FieldObstacle,
    robot_radius: float,
    adaptive_inflation: bool,
    k_sigma: float,
    max_extra_inflate: float,
) -> float:
    extra = (
        min(k_sigma * ob.estimated_sigma(), max_extra_inflate)
        if adaptive_inflation
        else 0.0
    )
    return max(0.05, float(ob.radius)) + robot_radius + extra


def _segment_clear(
    ax: float,
    ay: float,
    bx: float,
    by: float,
    disks: Sequence[tuple[float, float, float]],
    margin: float = 0.0,
) -> bool:
    dx, dy = bx - ax, by - ay
    seg_len2 = dx * dx + dy * dy
    for ox, oy, r in disks:
        if seg_len2 < 1e-12:
            if math.hypot(ox - ax, oy - ay) < r + margin:
                return False
        else:
            t = max(0.0, min(1.0, ((ox - ax) * dx + (oy - ay) * dy) / seg_len2))
            px, py = ax + t * dx, ay + t * dy
            if math.hypot(ox - px, oy - py) < r + margin:
                return False
    return True


def _effective_disk_radius(
    robot_xy: tuple[float, float],
    ob: FieldObstacle,
    *,
    robot_radius: float,
    adaptive_inflation: bool,
    k_sigma: float,
    max_extra_inflate: float,
) -> float:
    """Compute inflated obstacle radius while shrinking extra halo if robot starts inside it."""
    r_inf = _inflated_radius(ob, robot_radius, adaptive_inflation, k_sigma, max_extra_inflate)
    d = math.hypot(float(ob.x) - robot_xy[0], float(ob.y) - robot_xy[1])
    if d < r_inf + 0.10:
        min_r = max(0.05, float(ob.radius)) + 0.15
        r_inf = max(min_r, min(r_inf, d - 0.10))
    return r_inf


def _point_inside_walls(
    x: float,
    y: float,
    bounds_xy: Optional[tuple[float, float, float, float]],
    margin: float,
) -> bool:
    if bounds_xy is None:
        return True
    bxmin, bxmax, bymin, bymax = bounds_xy
    return (
        (bxmin + margin) <= x <= (bxmax - margin)
        and (bymin + margin) <= y <= (bymax - margin)
    )


def _clamp_to_walls(
    x: float,
    y: float,
    goal_xy: tuple[float, float],
    bounds_xy: Optional[tuple[float, float, float, float]],
    margin: float,
) -> tuple[float, float]:
    if bounds_xy is None:
        return x, y
    bxmin, bxmax, bymin, bymax = bounds_xy
    lo_x = min(bxmin + margin, goal_xy[0])
    hi_x = max(bxmax - margin, goal_xy[0])
    lo_y = min(bymin + margin, goal_xy[1])
    hi_y = max(bymax - margin, goal_xy[1])
    if lo_x > hi_x:
        lo_x, hi_x = bxmin, bxmax
    if lo_y > hi_y:
        lo_y, hi_y = bymin, bymax
    return (
        float(min(max(x, lo_x), hi_x)),
        float(min(max(y, lo_y), hi_y)),
    )


def _try_short_range_quartic_or_straight(
    robot_xy: tuple[float, float],
    goal_xy: tuple[float, float],
    obstacles: Sequence[FieldObstacle],
    *,
    step_dist: float,
    robot_radius: float,
    adaptive_inflation: bool,
    k_sigma: float,
    max_extra_inflate: float,
    bounds_xy: Optional[tuple[float, float, float, float]] = None,
    repulsion_power: float = 4.0,
    repulsion_range_m: float = 1.6,
    wall_repulsion_range_m: float = 1.4,
    repulsion_gain: float = 0.55,
    clear_margin: float = 0.15,
) -> Optional[dict]:
    """Straight-hugging local planner with compact quartic ((1 - s/d0)^4 / s^2) repulsion.

    - Outside ``repulsion_range_m`` (and ``wall_repulsion_range_m`` for walls), repulsion is
      identically zero so the AUV travels in a razor-straight line toward ``goal_xy``.
    - Inside the compact range, a steep 4th-power repulsive barrier + goal-biased tangential
      slip smoothly bends around obstacles and keeps the AUV off pool walls.
    - Obstacles already behind the AUV do not pull it into backward C-shaped detours.
    - Returns ``None`` if trapped (e.g. U-shaped obstacle cluster), delegating to the full
      Laplace HPF solver so local-minima-free completeness is preserved.
    """
    rx, ry = float(robot_xy[0]), float(robot_xy[1])
    gx, gy = float(goal_xy[0]), float(goal_xy[1])
    dx, dy = gx - rx, gy - ry
    dist = math.hypot(dx, dy)
    if dist < 1e-6:
        return None
    ux, uy = dx / dist, dy / dist

    disks = [
        (
            float(ob.x),
            float(ob.y),
            _effective_disk_radius(
                robot_xy,
                ob,
                robot_radius=robot_radius,
                adaptive_inflation=adaptive_inflation,
                k_sigma=k_sigma,
                max_extra_inflate=max_extra_inflate,
            ),
        )
        for ob in obstacles
    ]

    # If multiple obstacles form a clustered barrier / U-trap ahead along [robot, goal],
    # hand off directly to full Laplace HPF so we never walk into a local-minimum pocket.
    corridor_blockers = 0
    for ox, oy, r_eff in disks:
        vx, vy = ox - rx, oy - ry
        proj = vx * ux + vy * uy
        if 0.05 < proj < dist + 0.5:
            s_perp = abs(vx * (-uy) + vy * ux)
            if s_perp < r_eff + 0.65:
                corridor_blockers += 1
    if corridor_blockers >= 2:
        return None

    # Sum short-range quartic repulsion from obstacles + 4 pool walls
    fx_rep = 0.0
    fy_rep = 0.0
    p_exp = max(2.0, float(repulsion_power))
    r_range = max(0.3, float(repulsion_range_m))
    w_range = max(0.3, float(wall_repulsion_range_m))
    k_rep = max(0.0, float(repulsion_gain))

    for ox, oy, r_eff in disks:
        vx, vy = ox - rx, oy - ry
        d = math.hypot(vx, vy)
        if d < 1e-6:
            continue
        proj = vx * ux + vy * uy
        s = d - r_eff
        # Ignore obstacles outside compact influence range, or already behind the AUV
        if s >= r_range:
            continue
        if proj <= -0.05 and s > 0.05:
            continue

        u_norm = max(0.0, min(1.0, 1.0 - max(0.0, s) / r_range))
        mag = k_rep * (u_norm ** p_exp) / (max(s, 0.12) ** 2)
        # Radial unit vector away from obstacle
        rad_x, rad_y = -vx / d, -vy / d
        # Goal-biased tangential slip breaks dead-on symmetry and hugs the nearer side
        s_perp = vx * (-uy) + vy * ux
        side = -1.0 if s_perp >= 0.0 else 1.0
        # Tangential vector perpendicular to radial, pointing toward the clearer side of goal
        tan_x, tan_y = -uy * side, ux * side
        if proj > 0.0:
            fx_rep += mag * (0.55 * rad_x + 0.85 * tan_x)
            fy_rep += mag * (0.55 * rad_y + 0.85 * tan_y)
        else:
            fx_rep += mag * rad_x
            fy_rep += mag * rad_y

    if bounds_xy is not None:
        bxmin, bxmax, bymin, bymax = bounds_xy
        # Four axis-aligned inner pool walls: push inward with quartic cutoff
        wall_pushes = (
            (rx - (bxmin + robot_radius), +1.0, 0.0),
            ((bxmax - robot_radius) - rx, -1.0, 0.0),
            (ry - (bymin + robot_radius), 0.0, +1.0),
            ((bymax - robot_radius) - ry, 0.0, -1.0),
        )
        for s_w, nx_w, ny_w in wall_pushes:
            if s_w < w_range:
                u_w = max(0.0, min(1.0, 1.0 - max(0.0, s_w) / w_range))
                mag_w = k_rep * (u_w ** p_exp) / (max(s_w, 0.12) ** 2)
                fx_rep += mag_w * nx_w
                fy_rep += mag_w * ny_w

    s_step = min(dist, step_dist)

    # Pure straight fast-path when no short-range repulsion is active and segment is clear
    if math.hypot(fx_rep, fy_rep) < 1e-6:
        nx, ny = _clamp_to_walls(rx + ux * s_step, ry + uy * s_step, goal_xy, bounds_xy, robot_radius)
        if _segment_clear(rx, ry, nx, ny, disks, margin=clear_margin):
            # Also verify no near-ahead blocking obstacle within r_range + s_step
            ahead_clear = _segment_clear(
                rx,
                ry,
                rx + ux * min(dist, s_step + 0.6),
                ry + uy * min(dist, s_step + 0.6),
                disks,
                margin=clear_margin * 0.5,
            )
            if ahead_clear:
                return {
                    'next_xy': (float(nx), float(ny)),
                    'tangent_yaw_deg': float(math.degrees(math.atan2(ny - ry, nx - rx))),
                    'path_world': np.asarray([[rx, ry], [nx, ny]], dtype=np.float64),
                    'solve_ms': 0.0,
                    'iterations': 0,
                    'reached_local': True,
                    'dist_to_goal': float(dist),
                }

    # Combine attraction + quartic short-range repulsion
    vx_tot = ux + fx_rep
    vy_tot = uy + fy_rep
    v_norm = math.hypot(vx_tot, vy_tot)
    if v_norm > 1e-6:
        dir_x, dir_y = vx_tot / v_norm, vy_tot / v_norm
        # Reject if fighting goal (e.g. U-trap pocket) -> let full Laplace HPF escape!
        if (dir_x * ux + dir_y * uy) > 0.20:
            nx, ny = _clamp_to_walls(
                rx + dir_x * s_step, ry + dir_y * s_step, goal_xy, bounds_xy, robot_radius
            )
            if _segment_clear(rx, ry, nx, ny, disks, margin=0.05):
                return {
                    'next_xy': (float(nx), float(ny)),
                    'tangent_yaw_deg': float(math.degrees(math.atan2(ny - ry, nx - rx))),
                    'path_world': np.asarray([[rx, ry], [nx, ny]], dtype=np.float64),
                    'solve_ms': 0.0,
                    'iterations': 0,
                    'reached_local': True,
                    'dist_to_goal': float(dist),
                }

    # Fallback to wall-aware tight single-obstacle tangent before full Laplace PDE
    block_idx = -1
    best_proj = dist
    best_signed_perp = 0.0
    for i, (ox, oy, r) in enumerate(disks):
        vx, vy = ox - rx, oy - ry
        proj = vx * ux + vy * uy
        if proj <= 0.10 or proj >= dist + 0.1:
            continue
        s_perp = vx * (-uy) + vy * ux
        if abs(s_perp) < r + clear_margin and proj < best_proj:
            best_proj = proj
            block_idx = i
            best_signed_perp = s_perp
    if block_idx >= 0:
        ox, oy, r = disks[block_idx]
        other_disks = [d for j, d in enumerate(disks) if j != block_idx]
        preferred_side = -1.0 if best_signed_perp >= 0.0 else 1.0
        for side in (preferred_side, -preferred_side):
            nx_dir, ny_dir = -uy * side, ux * side
            wx = ox + nx_dir * (r + clear_margin)
            wy = oy + ny_dir * (r + clear_margin)
            if not _point_inside_walls(wx, wy, bounds_xy, robot_radius):
                continue
            if _segment_clear(rx, ry, wx, wy, other_disks, margin=clear_margin * 0.5) and _segment_clear(
                wx, wy, gx, gy, other_disks, margin=clear_margin * 0.5
            ):
                ddx, ddy = wx - rx, wy - ry
                dn = math.hypot(ddx, ddy)
                if dn < 1e-4:
                    continue
                tx, ty = _clamp_to_walls(
                    rx + (ddx / dn) * s_step, ry + (ddy / dn) * s_step, goal_xy, bounds_xy, robot_radius
                )
                return {
                    'next_xy': (float(tx), float(ty)),
                    'tangent_yaw_deg': float(math.degrees(math.atan2(ty - ry, tx - rx))),
                    'path_world': np.asarray([[rx, ry], [wx, wy], [gx, gy]], dtype=np.float64),
                    'solve_ms': 0.0,
                    'iterations': 0,
                    'reached_local': True,
                    'dist_to_goal': float(dist),
                }
    return None


def plan_next_waypoint(
    robot_xy: tuple[float, float],
    goal_xy: tuple[float, float],
    obstacles: Sequence[FieldObstacle],
    *,
    step_dist: float = 0.65,
    win_size: float = 16.0,
    resolution: float = 0.25,
    robot_radius: float = 0.45,
    adaptive_inflation: bool = True,
    k_sigma: float = 1.8,
    max_extra_inflate: float = 0.45,
    bounds_xy: Optional[tuple[float, float, float, float]] = None,
    max_iter: int = 1200,
    prefer_direct_tangent: bool = True,
    planner_mode: str = 'tangent_graph',
    repulsion_power: float = 4.0,
    repulsion_range_m: float = 1.6,
    wall_repulsion_range_m: float = 1.4,
    repulsion_gain: float = 0.55,
) -> dict:
    """Solve one receding-horizon step: Tangent Visibility Graph / Quartic APF + HPF fallback."""
    mode = str(planner_mode or 'tangent_graph').strip().lower()
    if prefer_direct_tangent and mode == 'tangent_graph':
        disks = [
            (
                float(ob.x),
                float(ob.y),
                _effective_disk_radius(
                    robot_xy,
                    ob,
                    robot_radius=robot_radius,
                    adaptive_inflation=adaptive_inflation,
                    k_sigma=k_sigma,
                    max_extra_inflate=max_extra_inflate,
                ),
            )
            for ob in obstacles
        ]
        tplan = plan_tangent_visibility_path(
            robot_xy,
            goal_xy,
            disks,
            step_dist=step_dist,
            bounds_xy=bounds_xy,
            wall_margin=robot_radius,
            clear_margin=0.12,
        )
        if tplan is not None:
            return tplan
    elif prefer_direct_tangent and mode == 'quartic':
        sleek = _try_short_range_quartic_or_straight(
            robot_xy,
            goal_xy,
            obstacles,
            step_dist=step_dist,
            robot_radius=robot_radius,
            adaptive_inflation=adaptive_inflation,
            k_sigma=k_sigma,
            max_extra_inflate=max_extra_inflate,
            bounds_xy=bounds_xy,
            repulsion_power=repulsion_power,
            repulsion_range_m=repulsion_range_m,
            wall_repulsion_range_m=wall_repulsion_range_m,
            repulsion_gain=repulsion_gain,
        )
        if sleek is not None:
            return sleek
    dist_to_goal = math.hypot(goal_xy[0] - robot_xy[0], goal_xy[1] - robot_xy[1])
    grid = build_local_hpf_grid(
        robot_xy,
        goal_xy,
        obstacles,
        win_size=win_size,
        resolution=resolution,
        robot_radius=robot_radius,
        adaptive_inflation=adaptive_inflation,
        k_sigma=k_sigma,
        max_extra_inflate=max_extra_inflate,
        bounds_xy=bounds_xy,
    )
    psi, iters, solve_ms = solve_harmonic_potential(grid, max_iter=max_iter)
    start_local = (
        float(np.clip(robot_xy[0] - grid.x0, resolution, grid.width - resolution)),
        float(np.clip(robot_xy[1] - grid.y0, resolution, grid.height - resolution)),
    )
    path_local, reached_local = trace_local_hpf_path(
        grid, psi, start_local, goal_tol=max(0.25, resolution)
    )
    path_world = path_local + np.array([grid.x0, grid.y0], dtype=np.float64)

    # Walk along the traced polyline by ``step_dist`` to pick the lookahead waypoint
    if len(path_world) < 2:
        next_xy = (float(goal_xy[0]), float(goal_xy[1]))
    else:
        acc = 0.0
        chosen = path_world[-1]
        for i in range(1, len(path_world)):
            seg = path_world[i] - path_world[i - 1]
            seg_len = float(np.linalg.norm(seg))
            if acc + seg_len >= step_dist and seg_len > 1e-9:
                t = (step_dist - acc) / seg_len
                chosen = path_world[i - 1] + t * seg
                break
            acc += seg_len
        next_xy = (float(chosen[0]), float(chosen[1]))

    # If very close to final global goal, snap straight to goal_xy
    if dist_to_goal <= step_dist:
        next_xy = (float(goal_xy[0]), float(goal_xy[1]))

    dx = next_xy[0] - robot_xy[0]
    dy = next_xy[1] - robot_xy[1]
    tangent_yaw_deg = math.degrees(math.atan2(dy, dx)) if math.hypot(dx, dy) > 1e-4 else 0.0

    return {
        'next_xy': next_xy,
        'tangent_yaw_deg': float(tangent_yaw_deg),
        'path_world': path_world,
        'solve_ms': float(solve_ms),
        'iterations': int(iters),
        'reached_local': bool(reached_local),
        'dist_to_goal': float(dist_to_goal),
    }
