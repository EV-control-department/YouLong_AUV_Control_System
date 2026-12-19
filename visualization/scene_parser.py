"""Stonefish ``.scn`` -> top-down scene description for the dashboard/workbench.

Parses static arena geometry, Blender ``type="model"`` visual OBJ bounding boxes
(SAUVC 2027 Mac-imported arena), parameterized ``<include><arg .../></include>``
fragments, and dynamic arena props.  Vehicle includes (``xunyun``, ``girona``,
``robot``) are skipped because the live AUV pose is drawn from
``/basic_motion/pose_info``.

Pure Python / no ROS, so it is unit-testable and can run in a plain shell.
"""

from __future__ import annotations

import ast
import math
import operator
import os
import re
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Iterable


#: Include files that describe the vehicle, not the arena.
ROBOT_INCLUDE_MARKERS = ("xunyun", "girona", "robot")

DEFAULT_ARENA = {"x_min": 0.0, "x_max": 50.0,
                 "y_min": -12.5, "y_max": 12.5,
                 "z_min": 0.0, "z_max": 2.0}

_CATEGORIES = (
    ("poolwall", "wall"), ("pool", "wall"), ("wall", "wall"),
    ("deck", "deck"), ("coping", "deck"),
    ("surfacingsquare", "surfacing"), ("surfacing", "surfacing"), ("squareframe", "surfacing"),
    ("qualgate", "qual_gate"), ("qualificationgate", "qual_gate"),
    ("qualificationstart", "qual_start"), ("qualification", "qual_gate"),
    ("navigationgate", "gate"), ("navgate", "gate"), ("gate", "gate"), ("door", "gate"),
    ("targetmat", "target"), ("target", "target"),
    ("drum", "drum"), ("drump", "drum"),
    ("pinger", "pinger"),
    ("orangeobstacle", "flare"), ("flare", "flare"),
    ("golf", "ball"), ("ball", "ball"),
    ("startframe", "zone"), ("start", "zone"), ("zone", "zone"),
    ("line", "line"),
)

_COLOR_WORDS = ("red", "green", "blue", "yellow", "orange", "magenta",
                "cyan", "white", "black")

_ARG_RE = re.compile(r"\$\(\s*arg\s+([A-Za-z0-9_]+)\s*\)")
_EXPR_RE = re.compile(r"\$\{([^}]+)\}")
_SAFE_OPS = {
    ast.Add: operator.add,
    ast.Sub: operator.sub,
    ast.Mult: operator.mul,
    ast.Div: operator.truediv,
    ast.USub: operator.neg,
    ast.UAdd: operator.pos,
}

_OBJ_BBOX_CACHE: dict[Path, list[float]] = {}


def _eval_expr(expr: str) -> str:
    try:
        node = ast.parse(expr.strip(), mode="eval").body

        def _walk(n):
            if isinstance(n, ast.Constant) and isinstance(n.value, (int, float)):
                return float(n.value)
            if isinstance(n, ast.UnaryOp) and type(n.op) in _SAFE_OPS:
                return _SAFE_OPS[type(n.op)](_walk(n.operand))
            if isinstance(n, ast.BinOp) and type(n.op) in _SAFE_OPS:
                return _SAFE_OPS[type(n.op)](_walk(n.left), _walk(n.right))
            raise ValueError("unsupported expr")

        return f"{_walk(node):.6g}"
    except Exception:
        return expr


def _substitute(text: str | None, args: dict[str, str]) -> str:
    if not text:
        return ""
    out = _ARG_RE.sub(lambda m: args.get(m.group(1), m.group(0)), text)
    out = _EXPR_RE.sub(lambda m: _eval_expr(m.group(1)), out)
    return out


def _f(value: Any, default: float = 0.0) -> float:
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def _xyz(text: str | None) -> list[float]:
    values = [_f(v) for v in (text or "").replace(",", " ").split()]
    values += [0.0] * (3 - len(values))
    return values[:3]


def _category(name: str) -> str:
    low = name.lower().replace("_", "").replace("-", "")
    if "poolbottom" in low or "poolfloor" in low or low in ("bottom", "floor"):
        return "floor"
    for needle, category in _CATEGORIES:
        if needle in low:
            return category
    return "prop"


def _color(name: str, look: str) -> str:
    blob = f"{name} {look}".lower()
    if "targetmat" in blob.replace("_", "") or "target_mat" in blob:
        return "green"
    if "squareframe" in blob.replace("_", ""):
        return "white"
    if "startframe" in blob.replace("_", ""):
        return "white"
    if "qualificationstart" in blob.replace("_", ""):
        return "yellow"
    if "qualificationgate" in blob.replace("_", ""):
        return "orange"
    for color in _COLOR_WORDS:
        if color in blob:
            return color
    return "gray"


def _rotate_dims_by_rpy(dims: list[float], rpy: list[float]) -> list[float]:
    dx, dy, dz = abs(dims[0]), abs(dims[1]), abs(dims[2])
    if (abs(rpy[0]) < 1e-3 and abs(rpy[1]) < 1e-3 and abs(rpy[2]) < 1e-3) or (
        dx == 0.0 and dy == 0.0 and dz == 0.0
    ):
        return dims
    cr, sr = math.cos(rpy[0]), math.sin(rpy[0])
    cp, sp = math.cos(rpy[1]), math.sin(rpy[1])
    cy, sy = math.cos(rpy[2]), math.sin(rpy[2])
    r00 = cy * cp
    r01 = cy * sp * sr - sy * cr
    r02 = cy * sp * cr + sy * sr
    r10 = sy * cp
    r11 = sy * sp * sr + cy * cr
    r12 = sy * sp * cr - cy * sr
    r20 = -sp
    r21 = cp * sr
    r22 = cp * cr
    wx = abs(r00) * dx + abs(r01) * dy + abs(r02) * dz
    wy = abs(r10) * dx + abs(r11) * dy + abs(r12) * dz
    wz = abs(r20) * dx + abs(r21) * dy + abs(r22) * dz
    return [round(wx, 4), round(wy, 4), round(wz, 4)]


def _obj_dims(mesh_path: Path, scale: float = 1.0) -> list[float]:
    resolved = mesh_path.resolve()
    cached = _OBJ_BBOX_CACHE.get(resolved)
    if cached is not None:
        return [round(v * scale, 4) for v in cached]
    if not resolved.is_file():
        return [0.0, 0.0, 0.0]
    xmin = ymin = zmin = float("inf")
    xmax = ymax = zmax = float("-inf")
    try:
        with resolved.open("r", encoding="utf-8", errors="ignore") as fh:
            for line in fh:
                if line.startswith("v "):
                    parts = line.split()
                    if len(parts) >= 4:
                        x, y, z = float(parts[1]), float(parts[2]), float(parts[3])
                        if x < xmin: xmin = x
                        if x > xmax: xmax = x
                        if y < ymin: ymin = y
                        if y > ymax: ymax = y
                        if z < zmin: zmin = z
                        if z > zmax: zmax = z
    except OSError:
        return [0.0, 0.0, 0.0]
    if xmin == float("inf"):
        return [0.0, 0.0, 0.0]
    raw = [xmax - xmin, ymax - ymin, zmax - zmin]
    _OBJ_BBOX_CACHE[resolved] = raw
    return [round(v * scale, 4) for v in raw]


def _dims_from_elem(elem: ET.Element, args: dict[str, str], root_dir: Path) -> list[float]:
    dim_el = elem.find("dimensions")
    if dim_el is not None:
        if dim_el.get("xyz"):
            return _xyz(_substitute(dim_el.get("xyz"), args))
        if dim_el.get("radius"):
            r = _f(_substitute(dim_el.get("radius"), args))
            h = _f(_substitute(dim_el.get("height"), args), 2.0 * r)
            return [2.0 * r, 2.0 * r, h]
    # Fallback for type="model": read visual mesh OBJ bounding box
    mesh_el = elem.find("./visual/mesh")
    if mesh_el is None:
        mesh_el = elem.find("./physical/mesh")
    if mesh_el is not None and mesh_el.get("filename"):
        fname = _substitute(mesh_el.get("filename"), args)
        scale = _f(_substitute(mesh_el.get("scale"), args), 1.0)
        return _obj_dims(root_dir / fname, scale)
    return [0.0, 0.0, 0.0]


def _arena_from_walls(objects: Iterable[dict]) -> dict:
    xs: list[float] = []
    ys: list[float] = []
    z_max = 2.0
    floor_tops: list[float] = []
    for obj in objects:
        if obj["category"] == "floor":
            dims = obj.get("dimensions") or [0.0, 0.0, 0.0]
            floor_top = obj["z"] - abs(dims[2]) / 2.0
            if 0.5 < floor_top <= 4.0:
                floor_tops.append(round(floor_top, 2))
        if obj["category"] != "wall":
            continue
        dims = obj.get("dimensions") or [0.0, 0.0, 0.0]
        dx, dy = abs(dims[0]) / 2.0, abs(dims[1]) / 2.0
        if max(dx, dy) < 0.1:
            continue
        xs.extend((obj["x"] - dx, obj["x"] + dx))
        ys.extend((obj["y"] - dy, obj["y"] + dy))
    if floor_tops:
        z_max = max(floor_tops)
    if abs(z_max - 2.0) < 0.2:
        z_max = 2.0
    if not xs or not ys:
        return dict(DEFAULT_ARENA)
    arena = {"x_min": round(min(xs), 2), "x_max": round(max(xs), 2),
             "y_min": round(min(ys), 2), "y_max": round(max(ys), 2),
             "z_min": 0.0, "z_max": z_max}
    # Snap small wall-thickness overshoots (0..25, 0..50, -8..8, -12.5..12.5, -25..25)
    if abs(arena["x_min"]) < 0.5:
        arena["x_min"] = 0.0
    for x_hi in (25.0, 50.0):
        if abs(arena["x_max"] - x_hi) < 0.5:
            arena["x_max"] = x_hi
    for half_y in (8.0, 12.5, 25.0):
        if abs(arena["y_min"] + half_y) < 0.5:
            arena["y_min"] = -half_y
        if abs(arena["y_max"] - half_y) < 0.5:
            arena["y_max"] = half_y
    return arena


def _parse_file(
    path: Path,
    seen: set[tuple[Path, tuple[tuple[str, str], ...]]],
    skip_robot: bool,
    args: dict[str, str] | None = None,
    base_dir: Path | None = None,
) -> list[dict]:
    args = dict(args or {})
    path = path.resolve()
    key = (path, tuple(sorted(args.items())))
    if key in seen or not path.is_file():
        return []
    seen.add(key)
    root_dir = base_dir if base_dir is not None else path.parent

    objects: list[dict] = []
    try:
        raw_text = path.read_text(encoding="utf-8")
        substituted = _substitute(raw_text, args) if args else raw_text
        root = ET.fromstring(substituted)
    except (ET.ParseError, OSError):
        return []

    for tag in ("static", "object", "dynamic"):
        for elem in root.findall(f".//{tag}"):
            name = _substitute(elem.get("name") or tag, args)
            world = elem.find("world_transform")
            if world is None:
                continue
            pos = _xyz(_substitute(world.get("xyz"), args))
            rpy = _xyz(_substitute(world.get("rpy"), args))
            dims = _rotate_dims_by_rpy(_dims_from_elem(elem, args, root_dir), rpy)
            look_elem = elem.find("look")
            look = _substitute(look_elem.get("name", ""), args) if look_elem is not None else ""
            cat = _category(name)
            if cat == "deck":
                continue
            if "squareframe" in name.lower().replace("_", ""):
                # Mesh includes tether to wall; frame outer size is 2.0 x 2.0 m
                dims = [2.0, 2.0, 0.325]
            objects.append({
                "name": name,
                "category": cat,
                "color": _color(name, look),
                "x": pos[0], "y": pos[1], "z": pos[2],
                "rpy": rpy,
                "dimensions": dims,
                "shape": elem.get("type", "box"),
            })

    for elem in root.findall(".//robot"):
        name = _substitute(elem.get("name") or "", args)
        low_name = name.lower()
        if any(m in low_name for m in ROBOT_INCLUDE_MARKERS):
            continue
        world = elem.find("world_transform")
        if world is None:
            continue
        pos = _xyz(_substitute(world.get("xyz"), args))
        rpy = _xyz(_substitute(world.get("rpy"), args))
        look = ""
        for lk in elem.findall(".//look"):
            cand = _substitute(lk.get("name", ""), args)
            if cand and cand.lower() not in ("black", "white"):
                look = cand
                break
        objects.append({
            "name": name,
            "category": _category(name),
            "color": _color(name, look),
            "x": pos[0], "y": pos[1], "z": pos[2],
            "rpy": rpy,
            "dimensions": [0.20, 0.20, 0.80],
            "shape": "cylinder",
        })

    for include in root.findall(".//include"):
        filename = _substitute(include.get("file", ""), args)
        low = filename.lower()
        if skip_robot and any(marker in low for marker in ROBOT_INCLUDE_MARKERS):
            continue
        child_args = dict(args)
        for arg_el in include.findall("arg"):
            aname = arg_el.get("name")
            aval = arg_el.get("value")
            if aname is not None and aval is not None:
                child_args[aname] = _substitute(aval, args)
        child = (path.parent / filename)
        if not child.is_file():
            child = (root_dir / filename)
        if child.is_file():
            objects.extend(_parse_file(child, seen, skip_robot, child_args, base_dir=root_dir))
    return objects


def parse_scene(scene_path: str | os.PathLike,
                *, skip_robot: bool = True) -> dict:
    """Return ``{arena, objects, source}`` for a Stonefish scenario."""
    path = Path(scene_path)
    objects = _parse_file(path, set(), skip_robot, base_dir=path.parent)
    unique: dict[tuple, dict] = {}
    for obj in objects:
        key = (obj["name"], round(obj["x"], 3), round(obj["y"], 3),
               round(obj["z"], 3))
        unique.setdefault(key, obj)
    objects = list(unique.values())
    return {
        "source": str(path),
        "arena": _arena_from_walls(objects),
        "objects": objects,
    }


def odom_to_map(odom_pose, origin) -> tuple[float, float, float, float]:
    """Convert a 4-DOF odom pose to map coordinates."""
    x, y, z = float(odom_pose[0]), float(odom_pose[1]), float(odom_pose[2])
    yaw = float(odom_pose[3]) if len(odom_pose) > 3 else 0.0
    ox, oy, oz, oyaw = [float(v) for v in origin[:4]]
    cy, sy = math.cos(math.radians(oyaw)), math.sin(math.radians(oyaw))
    return (ox + cy * x - sy * y,
            oy + sy * x + cy * y,
            oz + z,
            (oyaw + yaw + 180.0) % 360.0 - 180.0)


def summarize_scene(scene: dict) -> dict:
    counts: dict[str, int] = {}
    for obj in scene.get("objects", []):
        counts[obj.get("category", "prop")] = counts.get(
            obj.get("category", "prop"), 0) + 1
    return counts


if __name__ == "__main__":
    import json
    import sys
    print(json.dumps(parse_scene(sys.argv[1]), ensure_ascii=False, indent=1))
