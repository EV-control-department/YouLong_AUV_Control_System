"""Stonefish ``.scn`` -> top-down scene description for the dashboard.

The dashboard only needs static, top-down geometry: pool bounds and the named
props (gate posts, flares, drums, target mat, starting zone).  Both camera and
robot includes are skipped: the robot is drawn from live ``/basic_motion`` pose
and the camera meshes would just clutter the map.

Pure Python / no ROS, so it is unit-testable and can run in a plain shell.
"""

from __future__ import annotations

import math
import os
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Any, Iterable


#: Include files that describe the vehicle, not the arena.  They contain dozens
#: of mesh parts and their `<world_transform>` is robot-local, not pool-global.
ROBOT_INCLUDE_MARKERS = ("xunyun", "girona", "robot")

DEFAULT_ARENA = {"x_min": 0.0, "x_max": 25.0,
                 "y_min": -8.0, "y_max": 8.0,
                 "z_min": 0.0, "z_max": 1.6}

_CATEGORIES = (
    ("poolwall", "wall"), ("pool", "wall"), ("wall", "wall"),
    ("gate", "gate"), ("door", "gate"),
    ("targetmat", "target"), ("target", "target"),
    ("flare", "flare"),
    ("drum", "drum"), ("drump", "drum"),
    ("golf", "ball"), ("ball", "ball"),
    ("start", "zone"), ("zone", "zone"),
    ("line", "line"),
)

_COLOR_WORDS = ("red", "green", "blue", "yellow", "orange", "magenta",
                "cyan", "white", "black")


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
    if "poolbottom" in low or low.endswith("bottom"):
        return "floor"
    for needle, category in _CATEGORIES:
        if needle in low:
            return category
    return "prop"


def _color(name: str, look: str) -> str:
    blob = f"{name} {look}".lower()
    for color in _COLOR_WORDS:
        if color in blob:
            return color
    return "gray"


def _arena_from_walls(objects: Iterable[dict]) -> dict:
    xs: list[float] = []
    ys: list[float] = []
    for obj in objects:
        if obj["category"] != "wall":
            continue
        dims = obj.get("dimensions") or [0.0, 0.0, 0.0]
        dx, dy = abs(dims[0]) / 2.0, abs(dims[1]) / 2.0
        # Ignore thin/odd walls that are not arena boundaries.
        if max(dx, dy) < 0.1:
            continue
        xs.extend((obj["x"] - dx, obj["x"] + dx))
        ys.extend((obj["y"] - dy, obj["y"] + dy))
    if not xs or not ys:
        return dict(DEFAULT_ARENA)
    arena = {"x_min": min(xs), "x_max": max(xs),
             "y_min": min(ys), "y_max": max(ys),
             "z_min": 0.0, "z_max": 1.6}
    # Snap small wall-thickness overshoots (e.g. -0.2..25.2 -> 0..25).
    if abs(arena["x_min"]) < 0.5:
        arena["x_min"] = 0.0
    if abs(arena["x_max"] - 25.0) < 0.5:
        arena["x_max"] = 25.0
    if abs(arena["y_min"] + 8.0) < 0.5:
        arena["y_min"] = -8.0
    if abs(arena["y_max"] - 8.0) < 0.5:
        arena["y_max"] = 8.0
    return arena


def _parse_file(path: Path, seen: set[Path], skip_robot: bool) -> list[dict]:
    path = path.resolve()
    if path in seen or not path.is_file():
        return []
    seen.add(path)
    objects: list[dict] = []
    try:
        root = ET.parse(path).getroot()
    except ET.ParseError:
        return []

    for tag in ("static", "object"):
        for elem in root.findall(f".//{tag}"):
            name = elem.get("name") or tag
            world = elem.find("world_transform")
            if world is None:
                continue
            pos = _xyz(world.get("xyz"))
            rpy = _xyz(world.get("rpy"))
            dims = _xyz(elem.find("dimensions").get("xyz")) if elem.find(
                "dimensions") is not None else [0.0, 0.0, 0.0]
            look_elem = elem.find("look")
            look = look_elem.get("name", "") if look_elem is not None else ""
            objects.append({
                "name": name,
                "category": _category(name),
                "color": _color(name, look),
                "x": pos[0], "y": pos[1], "z": pos[2],
                "rpy": rpy,
                "dimensions": dims,
            })

    # Inline includes can carry arena props (but never robot files).
    for include in root.findall(".//include"):
        filename = include.get("file", "")
        low = filename.lower()
        if skip_robot and any(marker in low for marker in ROBOT_INCLUDE_MARKERS):
            continue
        child = (path.parent / filename)
        if child.is_file():
            objects.extend(_parse_file(child, seen, skip_robot))
    return objects


def parse_scene(scene_path: str | os.PathLike,
                *, skip_robot: bool = True) -> dict:
    """Return ``{arena, objects, source}`` for a Stonefish scenario."""
    path = Path(scene_path)
    objects = _parse_file(path, set(), skip_robot)
    # De-duplicate by (name, xyz) to survive diamond includes.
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


def odom_to_map(odom_pose, origin) -> tuple[float, float, float]:
    """Convert a 4-DOF odom pose to map coordinates.

    ``origin`` is ``(x, y, z, yaw_deg)`` of odom in map; yaw is clockwise
    (NED, same convention as ``Coordinate.body_to_world``).
    """
    x, y, z = float(odom_pose[0]), float(odom_pose[1]), float(odom_pose[2])
    yaw = float(odom_pose[3]) if len(odom_pose) > 3 else 0.0
    ox, oy, oz, oyaw = [float(v) for v in origin[:4]]
    cy, sy = math.cos(math.radians(oyaw)), math.sin(math.radians(oyaw))
    return (ox + cy * x - sy * y,
            oy + sy * x + cy * y,
            oz + z,
            (oyaw + yaw + 180.0) % 360.0 - 180.0)


def summarize_scene(scene: dict) -> dict:
    """Counts by category (used by the dashboard's legend + tests)."""
    counts: dict[str, int] = {}
    for obj in scene.get("objects", []):
        counts[obj.get("category", "prop")] = counts.get(
            obj.get("category", "prop"), 0) + 1
    return counts


if __name__ == "__main__":  # tiny CLI for a quick look
    import json
    import sys
    print(json.dumps(parse_scene(sys.argv[1]), ensure_ascii=False, indent=1))
