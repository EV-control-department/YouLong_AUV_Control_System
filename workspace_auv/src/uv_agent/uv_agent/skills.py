"""Skill registry + executor for the YouLong AUV agent (MVP).

The executor is deliberately the *only* place that talks to ``/basic_motion`` and
``/task/execute``.  The LLM never sees raw BasicMotion fields (absolute vs body,
axes masks, START semantics, velocity commands); it only sees the normalized
skills in :data:`SKILL_SPECS`.

MVP scope (see docs/agent/mvp_interfaces.md):
  start, move_to_point, move_body, nudge_body, hold, wait,
  run_task, run_macro, approach_object
  (align_to_class / get_snapshot are declared but hidden from the model until
  their backends exist -- see ``SkillSpec.available``).

Round-2 hardening (2026-10-20, review findings 1/2/7/9):
  * every numeric parameter must be finite (NaN/Inf rejected before dispatch);
  * :class:`SafetyLimits` (``config/safety_limits.yaml``) is **enforced** here:
    single-step distance, relative/absolute depth, odom fence, pose freshness;
    motion is also monitored *while* the BasicMotion goal runs, and a violation
    cancels the goal + latches ``/basic_motion/hold``;
  * ``run_task`` uses :data:`TASK_ALLOWLIST`: only position/body/wait/stay/
    navigate tasks are reachable by the model -- force/velocity and irreversible
    manipulator tasks are not;
  * ``approach_object`` selects the instance nearest to the *current* AUV pose
    and keeps the requested stand-off distance instead of driving to the object
    centre.
"""

from __future__ import annotations

import copy
import json
import math
import os
import threading
import time
from dataclasses import dataclass, field, fields
from typing import Callable, Mapping, Optional

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_srvs.srv import Trigger

from uv_msgs.action import BasicMotion, ExecuteSkill

# The core team owns timeout.py; keep the import defensive so the package still
# imports while modules are landing (the fallback mirrors the frozen formula).
try:  # pragma: no cover - exercised via import path in integration
    from uv_agent.timeout import TimeoutConfig, estimate_timeout
except Exception:  # pragma: no cover
    @dataclass
    class TimeoutConfig:
        overhead_s: float = 4.5
        k_safety: float = 1.8
        v_xy_mps: float = 0.20
        v_z_mps: float = 0.12
        omega_yaw_dps: float = 12.0
        step_eff_m: float = 0.4
        step_period_s: float = 0.2
        min_timeout_s: float = 10.0
        max_timeout_s: float = 120.0
        timeout_scale: float = 1.0

    def estimate_timeout(cmd_type, current, target, axes="", cfg=None):
        cfg = cfg or TimeoutConfig()
        dx, dy = target[0] - current[0], target[1] - current[1]
        dz = target[2] - current[2]
        dxy, dz = math.hypot(dx, dy), abs(dz)
        t_lin = max(dxy / cfg.v_xy_mps, dz / cfg.v_z_mps)
        t = cfg.overhead_s + cfg.k_safety * t_lin
        return float(max(cfg.min_timeout_s, min(cfg.max_timeout_s,
                                                t * cfg.timeout_scale)))


#: Added margin on top of the configured limits while *monitoring* a motion.
#: The static check is exact; the live check must not abort on one noisy pose
#: sample, so it trips only once the vehicle is clearly outside.
LIVE_MARGIN_M = 0.25
LIVE_FENCE_MARGIN_M = 0.5


class SkillError(Exception):
    """A skill failed with a human-readable reason (goes into result.message)."""


class SkillSafetyAbort(Exception):
    """Live safety monitor tripped while a motion goal was running."""


@dataclass
class SkillSpec:
    name: str
    description: str
    params: dict            # name -> {"type","required","default","min","max","desc"}
    motion: bool = False    # requires actuation_enabled + fresh pose
    timeout_s: float = 30.0
    available: bool = True  # False => hidden from the LLM prompt/catalog
    unavailable_reason: str = ""


@dataclass
class SkillResult:
    success: bool
    message: str = ""
    data: dict = field(default_factory=dict)


# ─────────────────────────────────────────────────────────────────────────────
# Safety limits (single source: config/safety_limits.yaml)
# ─────────────────────────────────────────────────────────────────────────────

@dataclass
class SafetyLimits:
    """Safety envelope enforced by :class:`SkillExecutor`.

    ``max_depth_m`` / ``min_relative_z`` are in **odom** z (relative to START,
    positive down).  ``max_abs_depth_m`` is checked against
    ``origin_z + odom_z`` (the map z of the origin is treated as depth below the
    surface) and can be disabled with ``0`` -- the field is ``0`` by default in
    the shipped YAML for sites where map z is not a depth.
    """

    max_goal_timeout_s: float = 180.0
    max_step_m: float = 5.0
    max_nudge_step_m: float = 0.5
    max_nudge_yaw_deg: float = 30.0
    max_depth_m: float = 5.0
    min_relative_z: float = -1.0
    max_abs_depth_m: float = 0.0
    fence_radius_m: float = 15.0
    pose_max_age_s: float = 0.5
    objects_max_age_s: float = 2.0
    max_mission_steps: int = 40
    mission_timeout_s: float = 300.0

    @classmethod
    def from_mapping(cls, mapping: Optional[Mapping]) -> "SafetyLimits":
        cfg = cls()
        if not mapping:
            return cfg
        known = {f.name for f in fields(cls)}
        for key, value in dict(mapping).items():
            if key not in known or value is None:
                continue
            try:
                if key == 'max_mission_steps':
                    setattr(cfg, key, int(value))
                else:
                    setattr(cfg, key, float(value))
            except (TypeError, ValueError):
                continue
        return cfg

    def to_dict(self) -> dict:
        return {f.name: getattr(self, f.name) for f in fields(self)}


# ─────────────────────────────────────────────────────────────────────────────
# Catalog (rendered into the LLM system prompt; also used for validation)
# ─────────────────────────────────────────────────────────────────────────────

SKILL_SPECS: dict[str, SkillSpec] = {
    "start": SkillSpec(
        "start", "初始化 odom 原点（每个 episode 只能一次，mission 开头调用；重复调用幂等）",
        {}, motion=False, timeout_s=10.0),
    "move_to_point": SkillSpec(
        "move_to_point",
        "移动到 odom 绝对点（单次位移受 max_step_m 限制）；mode=auto 时近点直接走(SET)、"
        "远点先转向再直线(WTRAVEL)",
        {
            "x": {"type": "number", "required": True, "desc": "odom x [m]"},
            "y": {"type": "number", "required": True, "desc": "odom y [m]"},
            "z": {"type": "number", "required": False,
                  "desc": "odom z，默认保持当前（正=更深）"},
            "yaw": {"type": "number", "required": False, "min": -180.0, "max": 180.0,
                    "desc": "目标 yaw [deg]，默认保持当前"},
            "mode": {"type": "str", "required": False, "default": "auto",
                     "enum": ["auto", "direct", "straight"]},
        },
        motion=True, timeout_s=60.0),
    "move_body": SkillSpec(
        "move_body", "Body displacement increments: dx forward, dy right, dz down, dyaw clockwise degrees. dyaw=0 preserves heading.",
        {
            "dx": {"type": "number", "required": True},
            "dy": {"type": "number", "required": True},
            "dz": {"type": "number", "required": True},
            "dyaw": {"type": "number", "required": False, "default": 0.0,
                     "min": -180.0, "max": 180.0},
        },
        motion=True, timeout_s=60.0),
    "bump_flare": SkillSpec(
        "bump_flare", "Contact the currently authorized colored flare using a bounded map target; hold immediately on actual simulator contact. Does not certify a ball drop.",
        {"class":{"type":"str","required":True,"enum":["blue_stick","red_stick","yellow_stick"]},
         "x":{"type":"number","required":True},"y":{"type":"number","required":True},
         "z":{"type":"number","required":True},"permit_id":{"type":"str","default":""}},
        motion=True,timeout_s=15.),
    "travel_world": SkillSpec(
        "travel_world", "Travel to an absolute map or odom position using WTRAVEL: turn toward the route, then translate. Never interpret the target as a body increment.",
        {"x":{"type":"number","required":True},
         "y":{"type":"number","required":True},
         "z":{"type":"number","required":True},
         "frame":{"type":"str","default":"map","enum":["map","odom"]}},
        motion=True, timeout_s=90.0),
    "travel_body": SkillSpec(
        "travel_body",
        "机体系直线移动（BTRAVEL）：先转向行进方向、再直线走；dx 前、dy 右、dz 下。"
        "用于已确认航向的水平转移；保朝向横移/纯下潜请用 move_body",
        {
            "dx": {"type": "number", "required": True,
                   "desc": "机体系前进距离 [m]，负=后退"},
            "dy": {"type": "number", "required": False, "default": 0.0,
                   "desc": "机体系右移距离 [m]"},
            "dz": {"type": "number", "required": False, "default": 0.0,
                   "desc": "机体系下潜距离 [m]"},
        },
        motion=True, timeout_s=60.0),
    "nudge_body": SkillSpec(
        "nudge_body", "Small body-frame correction, displacement <=0.5 m and relative yaw <=30 degrees.",
        {
            "dx": {"type": "number", "required": True,
                   "min": -0.5, "max": 0.5},
            "dy": {"type": "number", "required": True,
                   "min": -0.5, "max": 0.5},
            "dz": {"type": "number", "required": True,
                   "min": -0.5, "max": 0.5},
            "dyaw": {"type": "number", "required": False, "default": 0.0,
                     "min": -30.0, "max": 30.0},
        },
        motion=True, timeout_s=20.0),
    "hold": SkillSpec("hold", "Hold the current measured pose.", {}, motion=True,
                      timeout_s=10.0),
    "wait": SkillSpec(
        "wait", "Wait briefly at the current pose.",
        {"duration_s": {"type": "number", "required": True, "min": 0.0, "max": 30.0}},
        motion=False, timeout_s=35.0),
    "run_task": SkillSpec(
        "run_task", "执行 task_runner 的一个**安全子集**任务（位置/机体系/等待；白名单见参数）",
        {
            "name": {"type": "str", "required": True},
            "params": {"type": "object", "required": False, "default": {}},
            "timeout_s": {"type": "number", "required": False, "default": 0.0},
        },
        motion=True, timeout_s=180.0),
    "run_macro": SkillSpec(
        "run_macro", "执行静态宏（config/skills/*.json；只组合既有技能）",
        {
            "name": {"type": "str", "required": True},
            "args": {"type": "object", "required": False, "default": {}},
        },
        motion=True, timeout_s=180.0),
    "align_to_class": SkillSpec(
        "align_to_class", "Track a confirmed blue drum with 200 continuous stereo-based position target updates. Does not wait for each target to be reached or require exact pixel centring. Success directly accepts the drum checkpoint.",
        {"class":{"type":"str","required":True,"enum":["blue_drump"]},
         "camera":{"type":"str","default":"down_left","enum":["down_left"]},
         "timeout_s":{"type":"number","default":60.,"min":10.,"max":90.},
         "permit_id":{"type":"str","default":"","internal":True}},
        motion=True, timeout_s=90.0),
    "approach_object": SkillSpec(
        "approach_object", "接近距 AUV 最近的某类物体，并在 target_distance_m 处停住"
                           "（只做 SET 粗接近）",
        {
            "class": {"type": "str", "required": True},
            "target_distance_m": {"type": "number", "required": False, "default": 0.3,
                                  "min": 0.0, "max": 3.0},
        },
        motion=True, timeout_s=40.0),
    "turn_body": SkillSpec(
        "turn_body",
        "Rotate in place: positive dyaw turns right, negative turns left. No translation; bounded scanning "
        "or heading correction. Maintain obstacle clearance.",
        {
            "dyaw": {"type": "number", "required": True, "min": -180.0, "max": 180.0},
        },
        motion=True, timeout_s=60.0),
    "look_at_gate": SkillSpec(
        "look_at_gate",
        "转向门柱/门中点：优先使用 position 给出的 gate_red_stick / gate_green_stick，"
        "取两柱中点为看向目标；只有一根就用该柱；不产生位移",
        {
            "mode": {"type": "str", "required": False, "default": "midpoint",
                     "enum": ["midpoint", "red", "green"]},
        },
        motion=True, timeout_s=20.0),
    "look_at_point": SkillSpec(
        "look_at_point",
        "Look toward an absolute point without translation. map uses surveyed/object map coordinates; odom is relative to START. allow_behind requires an explicitly authorized phase target, such as gate look-back or measured flare aiming.",
        {
            "x": {"type": "number", "required": True},
            "y": {"type": "number", "required": True},
            "frame": {"type": "str", "required": False, "default": "odom",
                      "enum": ["odom", "map"]},
            "allow_behind":{"type":"bool","default":False},
        },
        motion=True, timeout_s=80.0),
    "remember": SkillSpec(
        "remember",
        "Store a note or estimated map object position without moving the vehicle. "
        "Use only for a milestone or changed estimate, not every step.",
        {
            "note": {"type": "str", "required": False, "default": ""},
            "class": {"type": "str", "required": False, "default": ""},
            "x": {"type": "number", "required": False},
            "y": {"type": "number", "required": False},
            "z": {"type": "number", "required": False},
            "confidence": {"type": "number", "required": False, "default": 0.5},
        },
        motion=False, timeout_s=5.0),
    "get_snapshot": SkillSpec(
        "get_snapshot", "抓取一帧当前相机图（需要 image_source 可用）",
        {"camera": {"type": "str", "required": False, "default": "front",
                    "enum": ["front", "down"]}},
        motion=False, timeout_s=5.0, available=False,
        unavailable_reason='skill_server 没有相机 provider；agent 每步已把图像放进观测'),
}


# ─────────────────────────────────────────────────────────────────────────────
# run_task allowlist (round-2 review finding 2)
# ─────────────────────────────────────────────────────────────────────────────
#
# Only *position* motion (absolute SET / WMOVE / WTRAVEL, body BMOVE / BTRAVEL),
# single-point navigation, `stay` and `wait` are reachable through the LLM.
# Deliberately excluded:
#   * `start`                    -- lifecycle owned by the `start` skill;
#   * bforce / wforce / bvelocity / wvelocity -- direct thrust/velocity, which
#     the prompt promises the model cannot command;
#   * irreversible competition handlers (drop_beacon / take_water_sample /
#     get_sample / release_sampler / follow_line / arrow_surface) -- v1 keeps the
#     model on the motion envelope; a human runs the competition scripts.
#
# Param values are checked as *kinds* whose ranges come from SafetyLimits, so
# the YAML file stays the single source of truth.

#: kind -> (description).  ``x``/``y`` are fenced coordinates, ``z`` is odom
#: depth, ``yaw`` is degrees, ``step`` is a body-frame offset, ``duration`` and
#: ``timeout`` are seconds.
TASK_PARAM_KINDS = {
    'x': 'fence-x',
    'y': 'fence-y',
    'z': 'depth-z',
    'rz': 'yaw',
    'dx': 'step',
    'dy': 'step',
    'dz': 'step',
    'drz': 'yaw',
    'duration': 'duration',
    'timeout': 'timeout',
    'time_out': 'timeout',
}

#: task name -> (frame, {param: kind}); frame is 'abs', 'body' or 'none'.
TASK_DEFS: dict[str, tuple[str, dict]] = {
    'setx': ('abs', {'x': 'x'}),
    'sety': ('abs', {'y': 'y'}),
    'setz': ('abs', {'z': 'z'}),
    'setrz': ('abs', {'rz': 'rz'}),
    'setxy': ('abs', {'x': 'x', 'y': 'y'}),
    'setxyz': ('abs', {'x': 'x', 'y': 'y', 'z': 'z'}),
    'setxyzrz': ('abs', {'x': 'x', 'y': 'y', 'z': 'z', 'rz': 'rz'}),
    'setxyrz': ('abs', {'x': 'x', 'y': 'y', 'rz': 'rz'}),
    'bmovex': ('body', {'dx': 'dx'}),
    'bmovey': ('body', {'dy': 'dy'}),
    'bmovez': ('body', {'dz': 'dz'}),
    'bmoverz': ('body', {'drz': 'drz'}),
    'bmovexy': ('body', {'dx': 'dx', 'dy': 'dy'}),
    'bmovexyz': ('body', {'dx': 'dx', 'dy': 'dy', 'dz': 'dz'}),
    'wmovex': ('abs', {'x': 'x'}),
    'wmovey': ('abs', {'y': 'y'}),
    'wmovez': ('abs', {'z': 'z'}),
    'wmoverz': ('abs', {'rz': 'rz'}),
    'wmovexy': ('abs', {'x': 'x', 'y': 'y'}),
    'wmovexyz': ('abs', {'x': 'x', 'y': 'y', 'z': 'z'}),
    'wtravelx': ('abs', {'x': 'x'}),
    'wtravely': ('abs', {'y': 'y'}),
    'wtravelz': ('abs', {'z': 'z'}),
    'wtravelxy': ('abs', {'x': 'x', 'y': 'y', 'timeout': 'timeout',
                          'time_out': 'timeout'}),
    'wtravelxyz': ('abs', {'x': 'x', 'y': 'y', 'z': 'z'}),
    'btravelx': ('body', {'dx': 'dx'}),
    'btravely': ('body', {'dy': 'dy'}),
    'btravelz': ('body', {'dz': 'dz'}),
    'btravelxy': ('body', {'dx': 'dx', 'dy': 'dy'}),
    'btravelxyz': ('body', {'dx': 'dx', 'dy': 'dy', 'dz': 'dz'}),
    'navigate': ('abs', {'x': 'x', 'y': 'y', 'z': 'z', 'rz': 'rz'}),
    'stay': ('none', {}),
    'wait': ('none', {'duration': 'duration'}),
}

#: Read-only view used by tests / docs.
ALLOWED_TASK_NAMES = tuple(sorted(TASK_DEFS))

#: Tasks explicitly not reachable by the LLM (diagnostics only).
UNSAFE_TASK_NAMES = (
    'start', 'bforce', 'wforce', 'bvelocity', 'wvelocity',
    'follow_line', 'arrow_surface', 'drop_beacon', 'take_water_sample',
    'get_sample', 'release_sampler',
)

_OPTIONAL_TASK_PARAMS = frozenset({'timeout', 'time_out'})


def build_catalog(available_only: bool = True) -> list[dict]:
    """Return a JSON-serializable skill catalog for the system prompt.

    ``available_only`` is the production default: skills whose backend is not
    implemented yet must not be advertised to the model. Alignment is available
    with a host-issued visual permit; get_snapshot still has no camera backend.
    """
    out = []
    for spec in SKILL_SPECS.values():
        if available_only and not spec.available:
            continue
        params = {k:copy.deepcopy(v) for k,v in spec.params.items() if not v.get("internal")}
        if spec.name == 'run_task':
            params['name']['enum'] = list(ALLOWED_TASK_NAMES)
            params['name']['desc'] = '允许的 task 名（白名单）'
        entry = {
            "name": spec.name,
            "description": spec.description,
            "params": params,
            "available": bool(spec.available),
        }
        if not spec.available:
            entry["unavailable_reason"] = spec.unavailable_reason
        out.append(entry)
    return out


def capability_report() -> dict:
    """Machine-readable capability list (docs/tests): all specs + availability."""
    return {
        "skills": {
            spec.name: {
                "motion": bool(spec.motion),
                "available": bool(spec.available),
                "unavailable_reason": spec.unavailable_reason,
            }
            for spec in SKILL_SPECS.values()
        },
        "allowed_tasks": list(ALLOWED_TASK_NAMES),
        "unsafe_tasks": list(UNSAFE_TASK_NAMES),
    }


def _coerce_number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise SkillError(f"param {name} must be number, got {type(value).__name__}")
    number = float(value)
    if not math.isfinite(number):
        raise SkillError(f"param {name} must be finite, got {value!r}")
    return number


def _check_json_numbers(value, path: str) -> None:
    """Reject NaN/Inf hidden inside object/list params (JSON.parse permits NaN)."""
    if isinstance(value, bool) or value is None or isinstance(value, str):
        return
    if isinstance(value, (int, float)):
        if not math.isfinite(float(value)):
            raise SkillError(f"param {path} contains non-finite number")
        return
    if isinstance(value, Mapping):
        for key, item in value.items():
            if not isinstance(key, str):
                raise SkillError(f"param {path} keys must be strings")
            _check_json_numbers(item, f'{path}.{key}')
        return
    if isinstance(value, (list, tuple)):
        for index, item in enumerate(value):
            _check_json_numbers(item, f'{path}[{index}]')
        return
    raise SkillError(f"param {path} is not JSON-serializable ({type(value).__name__})")


def validate_skill_params(name: str, params: dict) -> dict:
    """Validate + normalize params for one skill. Raises SkillError."""
    spec = SKILL_SPECS.get(name)
    if spec is None:
        raise SkillError(f"unknown skill: {name}")
    if not isinstance(params, dict):
        raise SkillError("params must be a JSON object")
    unknown = set(params) - set(spec.params)
    if unknown:
        raise SkillError(f"unknown params for {name}: {sorted(unknown)}")
    out = {}
    for pname, pspec in spec.params.items():
        if pname in params:
            val = params[pname]
        elif pspec.get("required"):
            raise SkillError(f"missing required param: {pname}")
        elif "default" in pspec:
            out[pname] = pspec["default"]
            continue
        else:
            continue
        ptype = pspec.get("type", "number")
        if ptype == "number":
            val = _coerce_number(val, pname)
            if "min" in pspec and val < pspec["min"]:
                raise SkillError(f"{pname}={val} < min {pspec['min']}")
            if "max" in pspec and val > pspec["max"]:
                raise SkillError(f"{pname}={val} > max {pspec['max']}")
        elif ptype == "bool":
            if type(val) is not bool:raise SkillError(f"param {pname} must be bool")
        elif ptype == "int":
            if isinstance(val, bool) or not isinstance(val, int):
                raise SkillError(f"param {pname} must be int")
        elif ptype == "str":
            if not isinstance(val, str):
                raise SkillError(f"param {pname} must be string")
            if "enum" in pspec and val not in pspec["enum"]:
                raise SkillError(f"{pname}={val!r} not in {pspec['enum']}")
        elif ptype == "object":
            if not isinstance(val, dict):
                raise SkillError(f"param {pname} must be object")
            _check_json_numbers(val, pname)
        out[pname] = val
    return out


# ─────────────────────────────────────────────────────────────────────────────
# Safety-envelope helpers (pure functions; unit-tested without ROS)
# ─────────────────────────────────────────────────────────────────────────────

def _wrap_deg(angle: float) -> float:
    return (float(angle) + 180.0) % 360.0 - 180.0


def _as_pose(pose) -> Optional[tuple]:
    if pose is None:
        return None
    try:
        values = [float(pose[i]) for i in range(4)]
    except (TypeError, KeyError, IndexError):
        return None
    if not all(math.isfinite(v) for v in values):
        return None
    return tuple(values)


def body_to_world(pose, dx: float, dy: float, dz: float = 0.0,
                  dyaw: float = 0.0) -> tuple:
    """Body-frame offset -> absolute odom target (same convention as uv_control)."""
    x, y, z, yaw = _as_pose(pose)
    yaw_rad = math.radians(yaw)
    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
    return (
        x + cy * dx - sy * dy,
        y + sy * dx + cy * dy,
        z + dz,
        _wrap_deg(yaw + dyaw),
    )


def _axes_indices(axes) -> list[int]:
    if not axes:
        return [0, 1, 2, 3]
    mapping = {'x': 0, 'y': 1, 'z': 2, 'rz': 3, 'yaw': 3, 'dx': 0, 'dy': 1,
               'dz': 2, 'drz': 3}
    out = []
    for token in str(axes).replace(',', ' ').split():
        index = mapping.get(token.strip().lower())
        if index is not None and index not in out:
            out.append(index)
    return out or [0, 1, 2, 3]


def check_motion_limits(limits: SafetyLimits, current, target, axes="",
                        origin_z: Optional[float] = None) -> None:
    """Raise SkillError if ``target`` violates the static safety envelope.

    Only the active axes contribute to the single-step distance, matching what
    BasicMotion actually moves (``axes`` fusion semantics).
    """
    cur = _as_pose(current)
    if cur is None:
        raise SkillError('no fresh pose for safety check')
    try:
        tgt = [float(target[i]) for i in range(4)]
    except (TypeError, KeyError, IndexError) as exc:
        raise SkillError(f'invalid target: {exc}') from exc
    if not all(math.isfinite(v) for v in tgt):
        raise SkillError('target contains non-finite value')

    active = _axes_indices(axes)
    distance = math.sqrt(sum((tgt[i] - cur[i]) ** 2 for i in active if i < 3))
    if distance > float(limits.max_step_m) + 1e-6:
        raise SkillError(
            f'target displacement {distance:.2f} m > max_step_m '
            f'{float(limits.max_step_m):.2f} m')

    if tgt[2] > float(limits.max_depth_m) + 1e-6:
        raise SkillError(
            f'target depth {tgt[2]:.2f} m > max_depth_m '
            f'{float(limits.max_depth_m):.2f} m')
    if tgt[2] < float(limits.min_relative_z) - 1e-6:
        raise SkillError(
            f'target z {tgt[2]:.2f} m < min_relative_z '
            f'{float(limits.min_relative_z):.2f} m (surfacing too far)')

    fence = math.hypot(tgt[0], tgt[1])
    if fence > float(limits.fence_radius_m) + 1e-6:
        raise SkillError(
            f'target {fence:.2f} m from origin > fence_radius_m '
            f'{float(limits.fence_radius_m):.2f} m')

    if origin_z is not None and float(limits.max_abs_depth_m) > 0.0:
        abs_depth = float(origin_z) + tgt[2]
        if abs_depth > float(limits.max_abs_depth_m) + 1e-6:
            raise SkillError(
                f'absolute depth {abs_depth:.2f} m > max_abs_depth_m '
                f'{float(limits.max_abs_depth_m):.2f} m')
        if abs_depth < -0.05:
            raise SkillError(
                f'absolute depth {abs_depth:.2f} m above water surface')


def validate_task_request(name: str, params: Mapping, limits: SafetyLimits) -> dict:
    """Validate a ``run_task`` request against the allowlist + safety bounds."""
    if name not in TASK_DEFS:
        allowed = ', '.join(ALLOWED_TASK_NAMES)
        raise SkillError(
            f'task {name!r} is not on the agent allowlist (allowed: {allowed})')
    if not isinstance(params, Mapping):
        raise SkillError('task params must be a JSON object')
    _frame, specs = TASK_DEFS[name]
    unknown = set(params) - set(specs)
    if unknown:
        raise SkillError(f'unknown params for task {name}: {sorted(unknown)}')
    normalized = {}
    for pname, kind in specs.items():
        if pname in params:
            value = params[pname]
        elif pname in _OPTIONAL_TASK_PARAMS:
            continue
        else:
            raise SkillError(f'missing required task param: {pname}')
        number = _coerce_number(value, pname)
        kind = TASK_PARAM_KINDS.get(kind, kind)
        if kind == 'fence-x':
            low, high = -float(limits.fence_radius_m), float(limits.fence_radius_m)
        elif kind == 'fence-y':
            low, high = -float(limits.fence_radius_m), float(limits.fence_radius_m)
        elif kind == 'depth-z':
            low, high = float(limits.min_relative_z), float(limits.max_depth_m)
        elif kind == 'yaw':
            low, high = -180.0, 180.0
        elif kind == 'step':
            low, high = -float(limits.max_step_m), float(limits.max_step_m)
        elif kind == 'duration':
            low, high = 0.0, 30.0
        elif kind == 'timeout':
            low, high = 0.0, float(limits.max_goal_timeout_s)
        else:  # pragma: no cover - schema bug
            raise SkillError(f'internal: unknown param kind {kind!r}')
        if number < low or number > high:
            raise SkillError(
                f'task param {pname}={number} outside [{low}, {high}]')
        normalized[pname] = number
    # Combined body step must still respect the single-step envelope.
    if _frame == 'body':
        step = math.sqrt(sum(normalized.get(k, 0.0) ** 2
                             for k in ('dx', 'dy', 'dz')))
        if step > float(limits.max_step_m) + 1e-6:
            raise SkillError(
                f'task body step {step:.2f} m > max_step_m '
                f'{float(limits.max_step_m):.2f} m')
    return normalized


def predict_task_target(name: str, params: Mapping, current) -> Optional[tuple]:
    """Predict the absolute odom target of a whitelisted task.

    Returns ``(target_list, axes)`` for motion tasks, ``None`` for wait/stay.
    Used to run the *same* static envelope as the native skills before the
    request is forwarded to task_runner (task_runner itself only tracks
    ``_cmd_*`` and has no safety config).
    """
    frame, specs = TASK_DEFS[name]
    if frame == 'none':
        return None
    cur = _as_pose(current)
    if cur is None:
        raise SkillError('no fresh pose for safety check')
    if frame == 'abs':
        target = list(cur)
        axes = []
        for pname, _kind in specs.items():
            if pname in ('timeout', 'time_out'):
                continue
            X = {'x': 0, 'y': 1, 'z': 2, 'rz': 3}[pname]
            target[X] = float(params[pname])
            axes.append(X)
        return target, axes
    dx = float(params.get('dx', 0.0))
    dy = float(params.get('dy', 0.0))
    dz = float(params.get('dz', 0.0))
    dyaw = float(params.get('drz', 0.0))
    target = body_to_world(cur, dx, dy, dz, dyaw)
    axes = [i for i, key in ((0, 'dx'), (1, 'dy'), (2, 'dz'), (3, 'drz'))
            if key in params]
    return list(target), axes


def make_pose_monitor(limits: SafetyLimits,
                      pose_provider: Optional[Callable],
                      origin_provider: Optional[Callable] = None,
                      monotonic: Callable = time.monotonic) -> Optional[Callable]:
    """Build the live monitor passed to :meth:`SkillExecutor._call_action`.

    Returns ``None`` when no pose provider exists (nothing to monitor).  The
    monitor returns a reason string when the envelope is violated; the caller
    then cancels the goal and latches ``/basic_motion/hold``.
    """
    if pose_provider is None:
        return None
    state = {'last_fresh': monotonic()}

    def monitor() -> Optional[str]:
        now = monotonic()
        pose = _as_pose(pose_provider())
        if pose is None:
            if now - state['last_fresh'] > max(1.0, 2.0 * limits.pose_max_age_s):
                return 'pose lost during motion'
            return None
        state['last_fresh'] = now
        x, y, z, _yaw = pose
        if z > float(limits.max_depth_m) + LIVE_MARGIN_M:
            return (f'live depth {z:.2f} m > max_depth_m '
                    f'{float(limits.max_depth_m):.2f} m')
        if z < float(limits.min_relative_z) - LIVE_FENCE_MARGIN_M:
            return (f'live z {z:.2f} m < min_relative_z '
                    f'{float(limits.min_relative_z):.2f} m')
        fence = math.hypot(x, y)
        if fence > float(limits.fence_radius_m) + LIVE_FENCE_MARGIN_M:
            return (f'live {fence:.2f} m from origin > fence_radius_m '
                    f'{float(limits.fence_radius_m):.2f} m')
        if origin_provider is not None and float(limits.max_abs_depth_m) > 0.0:
            origin = origin_provider()
            if origin is not None:
                try:
                    origin_z = float(origin[2])
                except (TypeError, IndexError):
                    origin_z = None
                if origin_z is not None:
                    abs_depth = origin_z + z
                    if abs_depth > float(limits.max_abs_depth_m) + LIVE_MARGIN_M:
                        return (f'live absolute depth {abs_depth:.2f} m > '
                                f'max_abs_depth_m '
                                f'{float(limits.max_abs_depth_m):.2f} m')
        return None

    return monitor


# ─────────────────────────────────────────────────────────────────────────────
# Executor
# ─────────────────────────────────────────────────────────────────────────────

class SkillExecutor:
    """Serial skill execution against ``/basic_motion`` and ``/task/execute``."""

    def __init__(self, node: Node, scope: str = '',
                 limits: Optional[SafetyLimits] = None):
        self.node = node
        self.scope = scope
        self.limits = limits or SafetyLimits()
        self.basic = ActionClient(node, BasicMotion, 'basic_motion')
        self.task = ActionClient(node, ExecuteSkill, 'task/execute')
        self._macro_dir = node.get_parameter('macro_dir').value if node.has_parameter(
            'macro_dir') else ''
        self._last_cancel = threading.Event()
        #: Used by the live safety monitor (round-2, finding 1).  It is only
        #: reached on a violation or a client-side timeout, never in normal
        #: operation (basic_motion remains the single setpoint writer).
        self._hold_client = node.create_client(Trigger, '/basic_motion/hold')

    # ---- helpers -----------------------------------------------------------
    @staticmethod
    def _now() -> float:
        return time.monotonic()

    def _wait_future(self, future, timeout_s: float, cancel: Optional[threading.Event]):
        deadline = self._now() + timeout_s
        while not future.done():
            if cancel is not None and cancel.is_set():
                return False, 'cancelled'
            if not rclpy.ok():
                return False, 'shutdown'
            if self._now() > deadline:
                return False, 'timeout'
            time.sleep(0.01)
        return True, ''

    def hold_now(self, timeout_s: float = 2.0) -> bool:
        """Latch /basic_motion/hold (safe, idempotent, not an estop)."""
        try:
            if not self._hold_client.wait_for_service(timeout_sec=1.0):
                self.node.get_logger().error(
                    'safety: /basic_motion/hold service not available')
                return False
            future = self._hold_client.call_async(Trigger.Request())
            return bool(self._wait_future(future, timeout_s, None)[0]
                        and future.result() is not None
                        and future.result().success)
        except Exception as exc:  # noqa: BLE001 - safety path must not raise
            self.node.get_logger().error(f'safety: hold call failed: {exc}')
            return False

    def _call_action(self, client, goal, timeout_s: float,
                     cancel: Optional[threading.Event], monitor=None):
        """Send a goal, wait for result, respecting cancel/monitor.

        Returns ``(ok,msg,result)``.  Raises :class:`SkillSafetyAbort` when the
        live monitor trips: the goal is cancelled, the vehicle is latched to
        hold, and the caller turns that into a failed SkillResult.
        """
        if not client.wait_for_server(timeout_sec=3.0):
            return False, 'action server not available', None
        send_future = client.send_goal_async(goal)
        ok, why = self._wait_future(send_future, 5.0, cancel)
        if not ok:
            return False, why, None
        handle = send_future.result()
        if handle is None or not handle.accepted:
            return False, 'goal rejected', None
        result_future = handle.get_result_async()
        deadline = self._now() + max(1.0, timeout_s + 5.0)
        cancelled = False
        last_monitor = self._now()
        while not result_future.done():
            if cancel is not None and cancel.is_set() and not cancelled:
                handle.cancel_goal_async()
                cancelled = True
            if not rclpy.ok():
                return False, 'shutdown', None
            now = self._now()
            if now > deadline:
                handle.cancel_goal_async()
                self._wait_future(result_future, 3.0, None)   # terminal first
                self.hold_now()
                return False, 'timeout', None
            if monitor is not None and now - last_monitor >= 0.1:
                last_monitor = now
                reason = monitor()
                if reason:
                    self.node.get_logger().error(f'safety monitor: {reason}')
                    handle.cancel_goal_async()
                    self._wait_future(result_future, 2.0, None)  # terminal first
                    self.hold_now()
                    raise SkillSafetyAbort(reason)
            time.sleep(0.01)
        wrapped = result_future.result()
        return True, '', wrapped.result if wrapped is not None else None

    def _basic_goal(self, cmd_type: int, target, timeout_s: float, *,
                    axes: str = '', duration: float = 0.0,update_only: bool = False):
        goal = BasicMotion.Goal()
        goal.cmd_type = cmd_type
        goal.axes = axes
        goal.target = [float(v) for v in target]
        goal.timeout = float(timeout_s)
        goal.duration = float(duration)
        goal.update_only=bool(update_only)
        try:
            goal.hold_on_timeout = True      # added by MVP interface
        except AttributeError:               # older uv_msgs
            pass
        return goal

    def _execute_basic(self, cmd_type: int, target, timeout_s: float,
                       cancel: Optional[threading.Event], *,
                       axes: str = '', label: str = '', monitor=None,update_only=False):
        goal = self._basic_goal(cmd_type, target, timeout_s, axes=axes,update_only=update_only)
        ok, why, result = self._call_action(self.basic, goal, timeout_s, cancel,
                                            monitor=monitor)
        if not ok:
            return SkillResult(False, why)
        if result is None:
            return SkillResult(False, 'no result')
        data = {
            'success': bool(result.success),
            'message': str(result.message),
            'elapsed_s': float(getattr(result, 'elapsed_s', 0.0) or 0.0),
        }
        try:
            data['code'] = int(getattr(result, 'code', 0))
        except Exception:
            data['code'] = 0
        try:
            fp = list(getattr(result, 'final_pose', []) or [])
            if fp:
                data['final_pose'] = [float(v) for v in fp]
        except Exception:
            pass
        if result.success:
            return SkillResult(True, '', data)
        return SkillResult(False, str(result.message) or 'failed', data)

    # ---- public entry ------------------------------------------------------
    def execute(self, name: str, params: dict, timeout_s: float = 0.0,
                cancel: Optional[threading.Event] = None,
                pose_provider: Optional[Callable] = None,
                objects_provider: Optional[Callable] = None,
                camera_provider: Optional[Callable] = None,
                depth: int = 0,
                origin_provider: Optional[Callable] = None) -> SkillResult:
        try:
            p = validate_skill_params(name, params)
        except SkillError as exc:
            return SkillResult(False, f'rejected: {exc}')
        if cancel is None:
            cancel = self._last_cancel
        try:
            return self._dispatch(name, p, float(timeout_s or SKILL_SPECS[name].timeout_s),
                                  cancel, pose_provider, objects_provider,
                                  camera_provider, depth, origin_provider)
        except SkillSafetyAbort as exc:
            return SkillResult(False, f'safety: {exc}',
                               {'code': 'SAFETY_ABORT'})
        except SkillError as exc:
            return SkillResult(False, str(exc))
        except Exception as exc:  # noqa: BLE001 - never kill the action server
            self.node.get_logger().error(f'skill {name} exception: {exc}')
            return SkillResult(False, f'failed:{type(exc).__name__}:{exc}')

    def _bump_flare(self,p,timeout_s,cancel,pose_provider,origin_provider):
        permits=getattr(self,'flare_permit_provider',None)
        contacts=getattr(self,'flare_contact_provider',None)
        permit=permits(p) if permits else None
        if not permit or contacts is None:return SkillResult(False,'fresh flare permit required')
        current=_as_pose(pose_provider() if pose_provider else None)
        origin=_as_pose(origin_provider() if origin_provider else None)
        if current is None or origin is None:return SkillResult(False,'fresh pose/origin required')
        a=math.radians(origin[3]);dx=p['x']-origin[0];dy=p['y']-origin[1]
        target=(math.cos(a)*dx+math.sin(a)*dy,-math.sin(a)*dx+math.cos(a)*dy,p['z']-origin[2],current[3])
        self._safety_check(current,target,'xyz',origin_provider)
        began=time.time()
        result=self._execute_basic(BasicMotion.Goal.SET,target,2.,cancel,
                                   axes='xyzrz',label='bump_flare',update_only=True)
        if not result.success:
            self.hold_now();return result
        deadline=time.monotonic()+min(timeout_s,15.)
        monitor=make_pose_monitor(self.limits,pose_provider,origin_provider)
        try:
            while time.monotonic()<deadline:
                if cancel is not None and cancel.is_set():return SkillResult(False,'cancelled')
                reason=monitor() if monitor else None
                if reason:return SkillResult(False,reason)
                event=contacts(p['class'],began)
                if event:return SkillResult(True,'CONTACT',{'contact':event,'ball_drop_verified':False})
                time.sleep(.025)
            return SkillResult(False,'NO_CONTACT',{'ball_drop_verified':False})
        finally:self.hold_now()

    def _align_to_class(self,p,timeout_s,cancel,pose_provider,origin_provider):
        from uv_task.alignment import align_down
        permits=getattr(self,'alignment_permit_provider',None)
        targets=getattr(self,'alignment_target_provider',None)
        permit=permits(p) if permits else None
        if not permit or targets is None:
            return SkillResult(False,'not_ready: fresh confirmed down-view permit required',{'code':'NO_VISUAL_PERMIT'})
        current=_as_pose(pose_provider() if pose_provider else None)
        origin=_as_pose(origin_provider() if origin_provider else None)
        if current is None or origin is None:return SkillResult(False,'not_ready: fresh pose/origin required')
        depth=float(permit['depth_m'])-origin[2]
        def checked(cur,target):
            try:self._safety_check(cur,target,'xyz',origin_provider)
            except SkillError as exc:return str(exc)
            checker=getattr(self,'alignment_path_check',None)
            return checker(cur,target,permit) if checker else 'alignment path checker unavailable'
        def move(target,remaining):
            return self._execute_basic(BasicMotion.Goal.SET,target,min(remaining,2.),cancel,
                                       axes='xyzrz',label='align_to_class',update_only=True).success
        data=align_down(lambda:targets(p,permit),pose_provider,move,self.hold_now,
                        cancelled=lambda:cancel is not None and cancel.is_set(),
                        check_target=checked,timeout_s=min(timeout_s,p['timeout_s']),
                        updates=200,depth=depth)
        return SkillResult(data['success'],data['code'],data)

    def _safety_check(self, current, target, axes="", origin_provider=None):
        origin_z = None
        if origin_provider is not None:
            try:
                origin = origin_provider()
                if origin is not None:
                    origin_z = float(origin[2])
            except (TypeError, IndexError, ValueError):
                origin_z = None
        check_motion_limits(self.limits, current, target, axes,
                            origin_z=origin_z)

    def _dispatch(self, name, p, timeout_s, cancel, pose_provider,
                  objects_provider, camera_provider, depth, origin_provider):
        if name == 'start':
            if pose_provider is not None and pose_provider() is None:
                return SkillResult(False, 'not_ready: no fresh pose')
            return self._execute_basic(BasicMotion.Goal.START, [0, 0, 0, 0],
                                       min(timeout_s, 15.0), cancel, label='start')
        if name == 'hold':
            return self._execute_basic(BasicMotion.Goal.STAY, [0, 0, 0, 0],
                                       min(timeout_s, 15.0), cancel, label='hold')
        if name == 'wait':
            end = self._now() + float(p['duration_s'])
            while self._now() < end:
                if cancel is not None and cancel.is_set():
                    return SkillResult(False, 'cancelled')
                time.sleep(0.05)
            return SkillResult(True, '', {'duration_s': p['duration_s']})
        if name == 'get_snapshot':
            if camera_provider is None:
                return SkillResult(False, 'not_ready: no camera')
            img = camera_provider(p.get('camera', 'front'))
            if img is None:
                return SkillResult(False, 'not_ready: no frame')
            return SkillResult(True, '', {'camera': p.get('camera', 'front'),
                                          'bytes': len(img)})
        if name == 'run_task':
            return self._run_task(p, timeout_s, cancel, pose_provider,
                                  origin_provider)
        if name == 'run_macro':
            return self._run_macro(p, timeout_s, cancel, pose_provider,
                                   objects_provider, camera_provider, depth,
                                   origin_provider)
        if name == 'bump_flare':
            return self._bump_flare(p,timeout_s,cancel,pose_provider,origin_provider)
        if name == 'align_to_class':
            return self._align_to_class(p,timeout_s,cancel,pose_provider,origin_provider)
        if name == 'approach_object':
            return self._approach_object(p, timeout_s, cancel, pose_provider,
                                         objects_provider, origin_provider)
        if name == 'travel_world':
            pose = _as_pose(pose_provider() if pose_provider else None)
            if pose is None:return SkillResult(False,'not_ready: no fresh pose')
            target=[p['x'],p['y'],p['z'],pose[3]]
            if p.get('frame','map')=='map':
                origin=_as_pose(origin_provider() if origin_provider else None)
                if origin is None:return SkillResult(False,'not_ready: no valid odom origin')
                ox,oy,oz,oyaw=origin;a=math.radians(oyaw)
                dx,dy=target[0]-ox,target[1]-oy
                target=[math.cos(a)*dx+math.sin(a)*dy,-math.sin(a)*dx+math.cos(a)*dy,
                        target[2]-oz,pose[3]]
            try:self._safety_check(pose,target,'xyz',origin_provider)
            except SkillError as exc:return SkillResult(False,f'rejected: {exc}')
            t=min(max(20.,self._estimate(BasicMotion.Goal.WTRAVEL,pose,target)),120.,timeout_s)
            monitor=make_pose_monitor(self.limits,pose_provider,origin_provider)
            return self._execute_basic(BasicMotion.Goal.WTRAVEL,target,t,cancel,
                                       label='travel_world',monitor=monitor)
        if name == 'travel_body':
            pose = _as_pose(pose_provider() if pose_provider else None)
            if pose is None:
                return SkillResult(False, 'not_ready: no fresh pose')
            dx, dy, dz = p['dx'], p.get('dy', 0.0), p.get('dz', 0.0)
            predicted = body_to_world(pose, dx, dy, dz, 0.0)
            try:
                self._safety_check(pose, predicted, 'xyz', origin_provider)
            except SkillError as exc:
                return SkillResult(False, f'rejected: {exc}')
            body_target = [dx, dy, dz, 0.0]
            distance = math.sqrt(dx * dx + dy * dy + dz * dz)
            t = min(max(15.0, 10.0 + distance * 8.0), 120.0)
            monitor = make_pose_monitor(self.limits, pose_provider, origin_provider)
            return self._execute_basic(BasicMotion.Goal.BTRAVEL, body_target, t,
                                       cancel, label='travel_body',
                                       monitor=monitor)
        if name == 'turn_body':
            pose = _as_pose(pose_provider() if pose_provider else None)
            if pose is None:
                return SkillResult(False, 'not_ready: no fresh pose')
            dyaw = float(p['dyaw'])
            target = (pose[0], pose[1], pose[2], pose[3] + dyaw)
            try:
                self._safety_check(pose, target, 'rz', origin_provider)
            except SkillError as exc:
                return SkillResult(False, f'rejected: {exc}')
            t = min(max(8.0, abs(dyaw) * 0.35 + 3.0), 45.0, timeout_s)
            monitor = make_pose_monitor(self.limits, pose_provider, origin_provider)
            return self._execute_basic(BasicMotion.Goal.SET, target, t, cancel,
                                       axes='rz', label='turn_body',
                                       monitor=monitor)
        if name == 'look_at_gate':
            pose = _as_pose(pose_provider() if pose_provider else None)
            if pose is None:
                return SkillResult(False, 'not_ready: no fresh pose')
            if objects_provider is None:
                return SkillResult(False, 'not_ready: no perception/objects')
            origin = origin_provider() if origin_provider is not None else None
            if origin is None:
                return SkillResult(False, 'not_ready: no odom origin')
            objects = objects_provider() or []
            gate = {'red': None, 'green': None}
            for obj in objects:
                cls = str(obj.get('class', ''))
                age = obj.get('age_s')
                if age is not None and float(age) > float(self.limits.objects_max_age_s):
                    continue
                world = obj.get('world') or [None, None, None]
                if len(world) < 2 or world[0] is None or world[1] is None:
                    continue
                if cls == 'gate_red_stick':
                    gate['red'] = (float(world[0]), float(world[1]))
                elif cls == 'gate_green_stick':
                    gate['green'] = (float(world[0]), float(world[1]))
            mode = str(p.get('mode', 'midpoint'))
            if mode in ('red', 'green') and gate[mode] is not None:
                target_map = gate[mode]
            else:
                points = [v for v in gate.values() if v is not None]
                if not points:
                    return SkillResult(False, 'not_ready: no gate objects')
                target_map = (sum(v[0] for v in points) / len(points),
                              sum(v[1] for v in points) / len(points))
            try:
                ox, oy, _oz, oyaw = [float(v) for v in origin[:4]]
            except Exception:
                return SkillResult(False, 'not_ready: bad odom origin')
            xw, yw = target_map[0] - ox, target_map[1] - oy
            cy, sy = math.cos(math.radians(oyaw)), math.sin(math.radians(oyaw))
            tx = cy * xw + sy * yw
            ty = -sy * xw + cy * yw
            dx, dy = tx - pose[0], ty - pose[1]
            if math.hypot(dx, dy) < 0.05:
                return SkillResult(False, 'rejected: gate estimate too close')
            desired_yaw = math.degrees(math.atan2(dy, dx))
            delta_yaw = (desired_yaw - pose[3] + 180.0) % 360.0 - 180.0
            if abs(delta_yaw) > 110.0:
                return SkillResult(False,
                    f'rejected: gate target behind AUV ({delta_yaw:.0f} deg)')
            target = (pose[0], pose[1], pose[2], desired_yaw)
            try:
                self._safety_check(pose, target, 'rz', origin_provider)
            except SkillError as exc:
                return SkillResult(False, f'rejected: {exc}')
            t = min(max(10.0, abs(delta_yaw) * 0.35 + 4.0), 45.0, timeout_s)
            monitor = make_pose_monitor(self.limits, pose_provider, origin_provider)
            result = self._execute_basic(BasicMotion.Goal.SET, target, t, cancel,
                                        axes='rz', label='look_at_gate',
                                        monitor=monitor)
            if isinstance(result.data, dict):
                result.data.update({'mode': mode, 'target_map': [round(v, 3) for v in target_map]})
            return result
        if name == 'look_at_point':
            pose = _as_pose(pose_provider() if pose_provider else None)
            if pose is None:
                return SkillResult(False, 'not_ready: no fresh pose')
            tx, ty = float(p['x']), float(p['y'])
            if str(p.get('frame', 'odom')) == 'map':
                origin = origin_provider() if origin_provider is not None else None
                if origin is None:
                    return SkillResult(False, 'not_ready: no odom origin')
                try:
                    ox, oy, _oz, oyaw = [float(v) for v in origin[:4]]
                except Exception:
                    return SkillResult(False, 'not_ready: bad odom origin')
                xw, yw = tx - ox, ty - oy
                cy, sy = math.cos(math.radians(oyaw)), math.sin(math.radians(oyaw))
                tx = cy * xw + sy * yw
                ty = -sy * xw + cy * yw
            dx, dy = tx - pose[0], ty - pose[1]
            if math.hypot(dx, dy) < 0.05:
                return SkillResult(False, 'rejected: target too close to AUV')
            desired_yaw = math.degrees(math.atan2(dy, dx))
            target = (pose[0], pose[1], pose[2], desired_yaw)
            delta_yaw = (desired_yaw - pose[3] + 180.0) % 360.0 - 180.0
            # A position estimate behind the AUV is almost always stale/false
            # (e.g. a near false object while the gate is 16 m ahead).  Refuse
            # to spin 180 deg toward it; make the agent search forward instead.
            if abs(delta_yaw) > 110.0 and not p.get('allow_behind', False):
                return SkillResult(
                    False,
                    f'rejected: target behind AUV ({delta_yaw:.0f} deg); '
                    f'ignore stale/estimated object and search forward')
            try:
                self._safety_check(pose, target, 'rz', origin_provider)
            except SkillError as exc:
                return SkillResult(False, f'rejected: {exc}')
            t = min(max(10.0, abs(delta_yaw) * 0.35 + 4.0), 80.0, timeout_s)
            monitor = make_pose_monitor(self.limits, pose_provider, origin_provider)
            return self._execute_basic(BasicMotion.Goal.SET, target, t, cancel,
                                       axes='rz', label='look_at_point',
                                       monitor=monitor)
        # motion primitives
        pose = _as_pose(pose_provider() if pose_provider else None)
        if pose is None:
            return SkillResult(False, 'not_ready: no fresh pose')
        monitor = make_pose_monitor(self.limits, pose_provider, origin_provider)
        if name == 'move_to_point':
            x = p.get('x', pose[0]) if 'x' in p else pose[0]
            y = p.get('y', pose[1]) if 'y' in p else pose[1]
            z = p.get('z', pose[2]) if 'z' in p else pose[2]
            yaw = p.get('yaw', pose[3]) if 'yaw' in p else pose[3]
            mode = p.get('mode', 'auto')
            target = (x, y, z, yaw)
            dxy = math.hypot(x - pose[0], y - pose[1])
            cmd = BasicMotion.Goal.SET
            axes = ''
            if mode == 'straight' or (mode == 'auto' and dxy > 1.5
                                      and abs(z - pose[2]) < 0.5 and 'yaw' not in p):
                cmd = BasicMotion.Goal.WTRAVEL
            try:
                self._safety_check(pose, target, axes, origin_provider)
            except SkillError as exc:
                return SkillResult(False, f'rejected: {exc}')
            t = max(SKILL_SPECS[name].timeout_s if timeout_s <= 0 else timeout_s,
                    self._estimate(cmd, pose, target))
            return self._execute_basic(cmd, target, min(t, 120.0), cancel,
                                       axes=axes, label='move_to_point',
                                       monitor=monitor)
        if name in ('move_body', 'nudge_body'):
            target = (p['dx'], p['dy'], p['dz'], p.get('dyaw', 0.0))
            predicted = body_to_world(pose, target[0], target[1], target[2],
                                      target[3])
            try:
                self._safety_check(pose, predicted, 'xyz', origin_provider)
            except SkillError as exc:
                return SkillResult(False, f'rejected: {exc}')
            d = math.sqrt(p['dx'] ** 2 + p['dy'] ** 2 + p['dz'] ** 2)
            t = min(max(SKILL_SPECS[name].timeout_s, 10.0 + d * 8.0), 120.0, timeout_s)
            return self._execute_basic(BasicMotion.Goal.BMOVE, target, t, cancel,
                                       label=name, monitor=monitor)
        return SkillResult(False, f'rejected: skill {name} not executable')

    def _estimate(self, cmd, cur, target) -> float:
        try:
            return estimate_timeout('WTRAVEL' if cmd == BasicMotion.Goal.WTRAVEL else 'SET',
                                    cur, target)
        except Exception:
            return 30.0

    def _run_task(self, p, timeout_s, cancel, pose_provider=None,
                  origin_provider=None):
        name = str(p['name'])
        params = p.get('params') or {}
        if not isinstance(params, (dict, Mapping)):
            return SkillResult(False, 'rejected: task params must be an object')
        try:
            normalized = validate_task_request(name, params, self.limits)
        except SkillError as exc:
            return SkillResult(False, f'rejected: {exc}')

        timeout = float(p.get('timeout_s', 0.0) or 0.0)
        if timeout <= 0:
            timeout = timeout_s or SKILL_SPECS['run_task'].timeout_s
        timeout = min(max(timeout, 1.0), float(self.limits.max_goal_timeout_s))

        # Static envelope on the *predicted* target of the delegated task.
        cur = _as_pose(pose_provider() if pose_provider else None)
        if cur is not None:
            try:
                predicted = predict_task_target(name, normalized, cur)
                if predicted is not None:
                    target, axes = predicted
                    axis_text = ''.join(
                        ('x', 'y', 'z', 'rz')[i] for i in axes if i < 4)
                    self._safety_check(cur, target, axis_text, origin_provider)
            except SkillError as exc:
                return SkillResult(False, f'rejected: {exc}')

        goal = ExecuteSkill.Goal()
        goal.skill_name = name
        goal.params_json = json.dumps(normalized)
        goal.timeout = float(timeout)
        monitor = make_pose_monitor(self.limits, pose_provider, origin_provider)
        ok, why, result = self._call_action(self.task, goal, goal.timeout,
                                            cancel, monitor=monitor)
        if not ok:
            return SkillResult(False, why)
        if result is None:
            return SkillResult(False, 'no result')
        data = {}
        try:
            data = json.loads(result.data_json) if result.data_json else {}
        except Exception:
            data = {}
        if isinstance(data, dict):
            data.setdefault('task', name)
        return SkillResult(bool(result.success), str(result.message), data)

    # ---- macros ------------------------------------------------------------
    def _run_macro(self, p, timeout_s, cancel, pose_provider, objects_provider,
                   camera_provider, depth, origin_provider=None):
        if depth >= 2:
            return SkillResult(False, 'rejected: macro nesting too deep')
        name = p['name']
        path = os.path.join(self._macro_dir, f'{name}.json')
        if not os.path.isfile(path):
            return SkillResult(False, f'not_ready: macro {name} not found')
        try:
            with open(path, 'r', encoding='utf-8') as fh:
                spec = json.load(fh)
        except Exception as exc:
            return SkillResult(False, f'failed: bad macro file: {exc}')
        steps = spec.get('steps') or []
        if not isinstance(steps, list) or not steps:
            return SkillResult(False, 'failed: macro has no steps')
        if len(steps) > 20:
            return SkillResult(False, 'rejected: macro too long')
        args = p.get('args', {})
        results = []
        for i, step in enumerate(steps):
            if cancel is not None and cancel.is_set():
                return SkillResult(False, 'cancelled', {'steps': results})
            skill = step.get('skill')
            params = step.get('params', {})
            if not isinstance(params, dict):
                return SkillResult(False, f'failed: step {i} params not object')
            params = self._subst(params, args)
            step_timeout = float(step.get('timeout_s', 0.0) or 0.0)
            res = self.execute(skill, params, step_timeout, cancel,
                               pose_provider, objects_provider, camera_provider,
                               depth + 1, origin_provider)
            results.append({'skill': skill, 'success': res.success,
                            'message': res.message})
            if not res.success:
                return SkillResult(False,
                                   f'failed: macro step {i} {skill}: {res.message}',
                                   {'steps': results})
        return SkillResult(True, '', {'steps': results})

    @staticmethod
    def _subst(value, args):
        if isinstance(value, str) and value.startswith('$'):
            return args.get(value[1:], value)
        if isinstance(value, dict):
            return {k: SkillExecutor._subst(v, args) for k, v in value.items()}
        if isinstance(value, list):
            return [SkillExecutor._subst(v, args) for v in value]
        return value

    # ---- object approach ---------------------------------------------------
    def _approach_object(self, p, timeout_s, cancel, pose_provider,
                         objects_provider, origin_provider=None):
        if objects_provider is None:
            return SkillResult(False, 'not_ready: no perception/objects')
        pose = _as_pose(pose_provider() if pose_provider else None)
        if pose is None:
            return SkillResult(False, 'not_ready: no fresh pose')
        objects = objects_provider() or []
        cls = p['class']
        best = None
        for obj in objects:
            if obj.get('class') != cls and str(obj.get('class_id')) != str(cls):
                continue
            age = obj.get('age_s')
            if age is not None and float(age) > float(self.limits.objects_max_age_s):
                continue
            world = obj.get('world', [0, 0, 0])
            if len(world) < 2 or world[0] is None or world[1] is None:
                continue
            # Round-2 finding 9: distance is measured from the *current* AUV,
            # not from the odom origin.
            d = math.hypot(float(world[0]) - pose[0],
                           float(world[1]) - pose[1])
            if best is None or d < best[0]:
                best = (d, obj)
        if best is None:
            return SkillResult(False, f'not_ready: no fresh object class={cls}')
        distance, obj = best
        world = obj['world']
        standoff = float(p.get('target_distance_m', 0.3) or 0.0)
        if distance <= standoff + 0.05:
            return SkillResult(True, '', {'class': cls, 'distance_m': round(distance, 3),
                                          'standoff_m': standoff,
                                          'moved': False})
        ux = (pose[0] - float(world[0])) / distance
        uy = (pose[1] - float(world[1])) / distance
        target = (float(world[0]) + ux * standoff,
                  float(world[1]) + uy * standoff,
                  pose[2], pose[3])
        try:
            self._safety_check(pose, target, 'xyz', origin_provider)
        except SkillError as exc:
            return SkillResult(False, f'rejected: {exc}')
        monitor = make_pose_monitor(self.limits, pose_provider, origin_provider)
        t = min(max(30.0, self._estimate(BasicMotion.Goal.SET, pose, target)), 90.0)
        result = self._execute_basic(BasicMotion.Goal.SET, target, t, cancel,
                                     label='approach_object', monitor=monitor)
        if isinstance(result.data, dict):
            result.data.update({'class': cls, 'distance_m': round(distance, 3),
                                'standoff_m': standoff,
                                'target': [round(v, 3) for v in target]})
        return result
