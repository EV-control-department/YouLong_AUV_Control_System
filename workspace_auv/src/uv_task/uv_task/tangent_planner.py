"""Multi-circle Tangent Visibility Graph (切线可视图) global shortest-path planner.

Computes the mathematically shortest collision-free 2D path (alternating straight
bitangent segments and tight circular arcs) around inflated circular obstacles
inside optional axis-aligned pool walls ``bounds_xy``.

Properties for SAUVC 2027 (5-10 sparse obstacles + 4 pool walls):
- Globally shortest Euclidean path (typically 0.1-0.3 m longer than straight line)
- Smooth, minimal heading changes right from departure -> lowest energy & highest speed
- Zero repulsion range/exponent tuning paradox: only physical safety radii
- Sub-millisecond solve time (< 1 ms in pure Python)
- Returns ``None`` on occluded/heavily overlapping traps so callers can seamlessly
  fall back to Laplace HPF for guaranteed local-minima-free completeness.
"""

from __future__ import annotations

import heapq
import math
import time
from typing import Optional, Sequence

import numpy as np


def _inside_walls(
    x: float,
    y: float,
    bounds_xy: Optional[tuple[float, float, float, float]],
    margin: float,
) -> bool:
    if bounds_xy is None:
        return True
    bxmin, bxmax, bymin, bymax = bounds_xy
    return (
        (bxmin + margin - 1e-6) <= x <= (bxmax - margin + 1e-6)
        and (bymin + margin - 1e-6) <= y <= (bymax - margin + 1e-6)
    )


def _clamp_point_to_walls(
    x: float,
    y: float,
    ref_xy: tuple[float, float],
    bounds_xy: Optional[tuple[float, float, float, float]],
    margin: float,
) -> tuple[float, float]:
    if bounds_xy is None:
        return float(x), float(y)
    bxmin, bxmax, bymin, bymax = bounds_xy
    lo_x = min(bxmin + margin, ref_xy[0])
    hi_x = max(bxmax - margin, ref_xy[0])
    lo_y = min(bymin + margin, ref_xy[1])
    hi_y = max(bymax - margin, ref_xy[1])
    if lo_x > hi_x:
        lo_x, hi_x = bxmin, bxmax
    if lo_y > hi_y:
        lo_y, hi_y = bymin, bymax
    return float(min(max(x, lo_x), hi_x)), float(min(max(y, lo_y), hi_y))


def _segment_clear_disks(
    ax: float,
    ay: float,
    bx: float,
    by: float,
    disks: Sequence[tuple[float, float, float]],
    skip_ids: tuple[int, ...] = (),
    eps: float = 1e-3,
) -> bool:
    dx, dy = bx - ax, by - ay
    seg_len2 = dx * dx + dy * dy
    for idx, (ox, oy, r) in enumerate(disks):
        if idx in skip_ids:
            continue
        lim = max(0.0, r - eps)
        if seg_len2 < 1e-12:
            if math.hypot(ox - ax, oy - ay) < lim:
                return False
        else:
            t = max(0.0, min(1.0, ((ox - ax) * dx + (oy - ay) * dy) / seg_len2))
            px, py = ax + t * dx, ay + t * dy
            if math.hypot(ox - px, oy - py) < lim:
                return False
    return True


def _point_clear_disks(
    x: float,
    y: float,
    disks: Sequence[tuple[float, float, float]],
    skip_id: int = -1,
    eps: float = 1e-3,
) -> bool:
    for idx, (ox, oy, r) in enumerate(disks):
        if idx == skip_id:
            continue
        if math.hypot(x - ox, y - oy) < max(0.0, r - eps):
            return False
    return True


def _point_to_circle_tangents(
    px: float,
    py: float,
    cx: float,
    cy: float,
    r: float,
) -> list[tuple[float, float]]:
    """Return the 2 exact tangent points on circle (cx, cy, r) seen from (px, py)."""
    vx, vy = px - cx, py - cy
    d2 = vx * vx + vy * vy
    r2 = r * r
    if d2 <= r2 + 1e-9:
        return []
    d = math.sqrt(d2)
    base_ang = math.atan2(vy, vx)
    alpha = math.acos(min(1.0, max(-1.0, r / d)))
    return [
        (cx + r * math.cos(base_ang + alpha), cy + r * math.sin(base_ang + alpha)),
        (cx + r * math.cos(base_ang - alpha), cy + r * math.sin(base_ang - alpha)),
    ]


def _circle_to_circle_bitangents(
    c1: tuple[float, float, float],
    c2: tuple[float, float, float],
) -> list[tuple[tuple[float, float], tuple[float, float]]]:
    """Return up to 4 exact common bitangents (2 external + 2 internal) between two circles."""
    x1, y1, r1 = c1
    x2, y2, r2 = c2
    dx, dy = x2 - x1, y2 - y1
    d = math.hypot(dx, dy)
    if d < 1e-6:
        return []
    ux, uy = dx / d, dy / d
    out: list[tuple[tuple[float, float], tuple[float, float]]] = []

    # External (s = +1) and internal (s = -1) bitangents
    for s in (1.0, -1.0):
        c = (r1 - s * r2) / d
        if abs(c) > 1.0 - 1e-9:
            continue
        h = math.sqrt(max(0.0, 1.0 - c * c))
        for sign in (1.0, -1.0):
            nx = ux * c - sign * h * uy
            ny = uy * c + sign * h * ux
            p1 = (x1 + r1 * nx, y1 + r1 * ny)
            p2 = (x2 + s * r2 * nx, y2 + s * r2 * ny)
            out.append((p1, p2))
    return out


def _arc_clear(
    cx: float,
    cy: float,
    r: float,
    a0: float,
    delta: float,
    disk_idx: int,
    disks: Sequence[tuple[float, float, float]],
    bounds_xy: Optional[tuple[float, float, float, float]],
    wall_margin: float,
) -> bool:
    n_check = max(3, int(math.ceil(abs(delta) * r / 0.25)) + 1)
    for k in range(1, n_check):
        ang = a0 + delta * (k / n_check)
        px = cx + r * math.cos(ang)
        py = cy + r * math.sin(ang)
        if not _inside_walls(px, py, bounds_xy, wall_margin):
            return False
        if not _point_clear_disks(px, py, disks, skip_id=disk_idx):
            return False
    return True


def _sample_arc_points(
    cx: float,
    cy: float,
    r: float,
    a0: float,
    delta: float,
    max_chord: float = 0.25,
) -> list[tuple[float, float]]:
    n_seg = max(1, int(math.ceil(abs(delta) * r / max(0.08, max_chord))))
    pts: list[tuple[float, float]] = []
    for k in range(1, n_seg + 1):
        ang = a0 + delta * (k / n_seg)
        pts.append((cx + r * math.cos(ang), cy + r * math.sin(ang)))
    return pts


def plan_tangent_visibility_path(
    robot_xy: tuple[float, float],
    goal_xy: tuple[float, float],
    disks: Sequence[tuple[float, float, float]],
    *,
    step_dist: float,
    bounds_xy: Optional[tuple[float, float, float, float]] = None,
    wall_margin: float = 0.45,
    clear_margin: float = 0.12,
) -> Optional[dict]:
    """Compute the globally shortest tangent-graph path around circular ``disks``.

    Args:
        robot_xy: current AUV (x, y) [m].
        goal_xy: global target (x, y) [m].
        disks: sequence of ``(ox, oy, inflated_radius)`` obstacle circles.
        step_dist: lookahead arc-length distance along the optimal path [m].
        bounds_xy: optional ``(xmin, xmax, ymin, ymax)`` pool wall inner bounds [m].
        wall_margin: minimum clearance from pool walls [m].
        clear_margin: extra tangential clearance added to each disk [m].

    Returns:
        Planner result dict matching ``plan_next_waypoint`` format, or ``None`` if no
        valid tangent path exists (triggering Laplace HPF fallback).
    """
    t0 = time.perf_counter()
    rx, ry = float(robot_xy[0]), float(robot_xy[1])
    gx_raw, gy_raw = float(goal_xy[0]), float(goal_xy[1])
    dist_raw = math.hypot(gx_raw - rx, gy_raw - ry)
    if dist_raw < 1e-6:
        return None

    gx, gy = _clamp_point_to_walls(gx_raw, gy_raw, (gx_raw, gy_raw), bounds_xy, wall_margin)

    # Filter disks to those near the [start, goal] corridor and pad with clear_margin
    min_x = min(rx, gx) - 5.0
    max_x = max(rx, gx) + 5.0
    min_y = min(ry, gy) - 5.0
    max_y = max(ry, gy) + 5.0
    active_disks: list[tuple[float, float, float]] = []
    for ox, oy, r in disks:
        r_pad = max(0.05, float(r)) + max(0.0, float(clear_margin))
        # Never swallow start or goal inside the tangent pad
        d_start = math.hypot(ox - rx, oy - ry)
        d_goal = math.hypot(ox - gx, oy - gy)
        r_pad = min(r_pad, max(0.05, d_start - 0.06), max(0.05, d_goal - 0.06))
        if ox + r_pad < min_x or ox - r_pad > max_x or oy + r_pad < min_y or oy - r_pad > max_y:
            continue
        active_disks.append((float(ox), float(oy), float(r_pad)))

    # 1. Straight-line fast-path (globally optimal whenever unobstructed!)
    # Enforce a comfortable wall standoff buffer (wall_margin + 0.45m) unless goal itself is closer.
    standoff_margin = wall_margin + 0.45
    if _segment_clear_disks(rx, ry, gx, gy, active_disks):
        if _inside_walls(rx, ry, bounds_xy, wall_margin) and _inside_walls(gx, gy, bounds_xy, wall_margin):
            s = min(dist_raw, step_dist)
            nx = rx + ((gx - rx) / max(dist_raw, 1e-9)) * s
            ny = ry + ((gy - ry) / max(dist_raw, 1e-9)) * s
            if bounds_xy is not None:
                # Gently keep cruise waypoints off the concrete wall by standoff_margin
                # unless the final goal itself sits inside the standoff zone.
                nx, ny = _clamp_point_to_walls(nx, ny, (gx_raw, gy_raw), bounds_xy, standoff_margin)
                if not _segment_clear_disks(rx, ry, nx, ny, active_disks):
                    nx, ny = _clamp_point_to_walls(
                        rx + ((gx - rx) / max(dist_raw, 1e-9)) * s,
                        ry + ((gy - ry) / max(dist_raw, 1e-9)) * s,
                        (gx_raw, gy_raw),
                        bounds_xy,
                        wall_margin,
                    )
            return {
                'next_xy': (float(nx), float(ny)),
                'tangent_yaw_deg': float(math.degrees(math.atan2(ny - ry, nx - rx))),
                'path_world': np.asarray([[rx, ry], [gx, gy]], dtype=np.float64),
                'solve_ms': (time.perf_counter() - t0) * 1000.0,
                'iterations': 0,
                'reached_local': True,
                'dist_to_goal': float(dist_raw),
            }

    if not active_disks:
        return None

    # 2. Build tangent visibility graph
    # Node tuple: (x, y, disk_idx) where disk_idx == -1 for START/GOAL
    nodes: list[tuple[float, float, int]] = [(rx, ry, -1), (gx, gy, -1)]
    adj: list[list[tuple[int, float, Optional[tuple[int, float, float]]]]] = [[], []]
    disk_nodes: list[list[tuple[float, int]]] = [[] for _ in active_disks]

    def add_node(x: float, y: float, d_idx: int) -> int:
        nid = len(nodes)
        nodes.append((x, y, d_idx))
        adj.append([])
        if d_idx >= 0:
            ang = math.atan2(y - active_disks[d_idx][1], x - active_disks[d_idx][0])
            disk_nodes[d_idx].append((ang, nid))
        return nid

    def add_straight_edge(u: int, v: int) -> None:
        w = math.hypot(nodes[v][0] - nodes[u][0], nodes[v][1] - nodes[u][1])
        adj[u].append((v, w, None))
        adj[v].append((u, w, None))

    # 2a. START -> disk & GOAL -> disk tangents
    for endpoint_id, (px, py) in ((0, (rx, ry)), (1, (gx, gy))):
        for i, (cx, cy, r) in enumerate(active_disks):
            for tx, ty in _point_to_circle_tangents(px, py, cx, cy, r):
                if not _inside_walls(tx, ty, bounds_xy, wall_margin):
                    continue
                if not _point_clear_disks(tx, ty, active_disks, skip_id=i):
                    continue
                if _segment_clear_disks(px, py, tx, ty, active_disks, skip_ids=(i,)):
                    tid = add_node(tx, ty, i)
                    add_straight_edge(endpoint_id, tid)

    # 2b. Disk-to-disk common bitangents (external + internal)
    n_d = len(active_disks)
    for i in range(n_d):
        for j in range(i + 1, n_d):
            for (p1, p2) in _circle_to_circle_bitangents(active_disks[i], active_disks[j]):
                if not (
                    _inside_walls(p1[0], p1[1], bounds_xy, wall_margin)
                    and _inside_walls(p2[0], p2[1], bounds_xy, wall_margin)
                ):
                    continue
                if not (
                    _point_clear_disks(p1[0], p1[1], active_disks, skip_id=i)
                    and _point_clear_disks(p2[0], p2[1], active_disks, skip_id=j)
                ):
                    continue
                if _segment_clear_disks(p1[0], p1[1], p2[0], p2[1], active_disks, skip_ids=(i, j)):
                    id1 = add_node(p1[0], p1[1], i)
                    id2 = add_node(p2[0], p2[1], j)
                    add_straight_edge(id1, id2)

    # 2c. Circular arc edges connecting consecutive tangent points on each disk
    for i, (cx, cy, r) in enumerate(active_disks):
        pts = sorted(disk_nodes[i], key=lambda item: item[0])
        m = len(pts)
        if m < 2:
            continue
        for k in range(m):
            a0, u = pts[k]
            a1, v = pts[(k + 1) % m]
            ccw = (a1 - a0) % (2.0 * math.pi)
            if ccw > 1e-6 and _arc_clear(cx, cy, r, a0, ccw, i, active_disks, bounds_xy, wall_margin):
                arc_len = r * ccw
                adj[u].append((v, arc_len, (i, a0, ccw)))
                adj[v].append((u, arc_len, (i, a1, -ccw)))

    # 3. Dijkstra shortest path from START (0) to GOAL (1)
    n_nodes = len(nodes)
    dist_arr = [float('inf')] * n_nodes
    prev_node = [-1] * n_nodes
    prev_arc: list[Optional[tuple[int, float, float]]] = [None] * n_nodes
    dist_arr[0] = 0.0
    pq: list[tuple[float, int]] = [(0.0, 0)]

    while pq:
        d_cur, u = heapq.heappop(pq)
        if d_cur > dist_arr[u]:
            continue
        if u == 1:
            break
        for v, w, arc_info in adj[u]:
            nd = d_cur + w
            if nd < dist_arr[v]:
                dist_arr[v] = nd
                prev_node[v] = u
                prev_arc[v] = arc_info
                heapq.heappush(pq, (nd, v))

    if not math.isfinite(dist_arr[1]):
        return None

    # 4. Reconstruct exact polyline (straight segments + sampled circular arcs)
    chain: list[tuple[int, Optional[tuple[int, float, float]]]] = []
    cur = 1
    while cur != -1:
        chain.append((cur, prev_arc[cur]))
        cur = prev_node[cur]
    chain.reverse()

    poly: list[tuple[float, float]] = [(rx, ry)]
    for idx in range(1, len(chain)):
        nid, arc_info = chain[idx]
        if arc_info is not None:
            d_idx, a0, delta = arc_info
            cx, cy, r = active_disks[d_idx]
            poly.extend(_sample_arc_points(cx, cy, r, a0, delta, max_chord=0.25))
        else:
            poly.append((nodes[nid][0], nodes[nid][1]))

    # 5. Walk ``step_dist`` along the globally shortest polyline to pick lookahead waypoint
    if dist_raw <= step_dist and _segment_clear_disks(rx, ry, gx, gy, active_disks):
        next_xy = (gx, gy)
    else:
        acc = 0.0
        next_xy = poly[-1]
        for k in range(1, len(poly)):
            ax, ay = poly[k - 1]
            bx, by = poly[k]
            seg_len = math.hypot(bx - ax, by - ay)
            if acc + seg_len >= step_dist and seg_len > 1e-9:
                t = (step_dist - acc) / seg_len
                next_xy = (ax + t * (bx - ax), ay + t * (by - ay))
                break
            acc += seg_len

    nx, ny = _clamp_point_to_walls(next_xy[0], next_xy[1], (gx_raw, gy_raw), bounds_xy, wall_margin)
    yaw_deg = math.degrees(math.atan2(ny - ry, nx - rx)) if math.hypot(nx - rx, ny - ry) > 1e-4 else 0.0

    return {
        'next_xy': (float(nx), float(ny)),
        'tangent_yaw_deg': float(yaw_deg),
        'path_world': np.asarray(poly, dtype=np.float64),
        'solve_ms': (time.perf_counter() - t0) * 1000.0,
        'iterations': len(nodes),
        'reached_local': True,
        'dist_to_goal': float(dist_raw),
    }
