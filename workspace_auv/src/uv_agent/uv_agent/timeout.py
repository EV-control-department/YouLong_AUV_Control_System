"""Timeout estimation for Agent-issued motion commands (MVP, v1 static formula).

The formula is frozen in ``docs/agent/auv_agent_plan.md`` §6.6.3 and is exported
through :func:`estimate_timeout` with the signature fixed in
``docs/agent/mvp_interfaces.md`` §5::

    T = clamp(ceil(overhead_s + k_safety * t_motion) * timeout_scale,
              min_timeout_s, max_timeout_s)

where ``t_motion`` accounts for translation, rotation and (for the step-based
commands) the step scheduler lower bound.  ``WTRAVEL``/``BTRAVEL`` are special:
their real semantics is "first turn to the bearing of the target, then drive
straight", so the turn time uses the bearing, *not* the target yaw (unless the
target is within 0.01 m, where the code applies the target yaw).

v1 deliberately does **not** self-calibrate from measured speeds (review
decision, plan §6.6.3): only ``timeout_scale`` is the human knob.

This module is pure Python: no ROS, no config-file IO.  The defaults mirror
``config/safety_limits.yaml`` / the frozen parameter table; callers may build a
:class:`TimeoutConfig` from YAML via :meth:`TimeoutConfig.from_mapping`.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, fields
from typing import Any, Mapping, Optional, Sequence, Union

__all__ = [
    "TimeoutConfig",
    "estimate_timeout",
    "wrap_deg",
    "active_axes",
    "normalize_cmd_type",
    "STEP_COMMANDS",
    "TRAVEL_COMMANDS",
    "IMMEDIATE_COMMANDS",
    "VELOCITY_COMMANDS",
]


# ---------------------------------------------------------------------------
# Command names (string form is the public API; ints are accepted for
# convenience because uv_msgs/action/BasicMotion uses numeric cmd_type).
# ---------------------------------------------------------------------------

STEP_COMMANDS = frozenset({"WMOVE", "BMOVE", "WTRAVEL", "BTRAVEL"})
TRAVEL_COMMANDS = frozenset({"WTRAVEL", "BTRAVEL"})
IMMEDIATE_COMMANDS = frozenset({"START", "STAY"})
VELOCITY_COMMANDS = frozenset(
    {"WVELOCITY", "BVELOCITY", "WFORCE", "BFORCE"}
)

#: Numeric values from ``uv_msgs/action/BasicMotion.action`` (Goal section).
_CMD_BY_INT = {
    1: "WMOVE",
    2: "BMOVE",
    3: "SET",
    4: "WTRAVEL",
    5: "BTRAVEL",
    6: "START",
    7: "WVELOCITY",
    8: "BVELOCITY",
    9: "WFORCE",
    10: "BFORCE",
    11: "STAY",
}
_CMD_NAMES = frozenset(_CMD_BY_INT.values())

#: Frame types accepted by the estimator (tuple / mapping / object with x,y,z,yaw).
PoseLike = Union[Sequence[float], Mapping[str, Any], Any]


@dataclass
class TimeoutConfig:
    """Parameters of the static timeout formula.

    Defaults are frozen in the MVP interface (plan §6.6.3); ``timeout_scale`` is
    the only knob meant to be tuned on site (e.g. 1.2~1.3 in a pool with flow).
    """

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

    # -- construction helpers ------------------------------------------------
    @classmethod
    def from_mapping(cls, mapping: Optional[Mapping[str, Any]]) -> "TimeoutConfig":
        """Build from a (YAML) mapping; unknown keys are ignored."""
        cfg = cls()
        if not mapping:
            return cfg
        known = {f.name for f in fields(cls)}
        for key, value in dict(mapping).items():
            if key not in known or value is None:
                continue
            try:
                setattr(cfg, key, float(value))
            except (TypeError, ValueError):
                continue
        return cfg

    def to_dict(self) -> dict:
        return asdict(self)

    def __post_init__(self) -> None:
        # Fail fast on unusable configs instead of silently returning nonsense.
        for name in ("v_xy_mps", "v_z_mps", "omega_yaw_dps"):
            if float(getattr(self, name)) <= 0.0:
                raise ValueError(f"TimeoutConfig.{name} must be > 0")
        if self.step_eff_m <= 0.0:
            raise ValueError("TimeoutConfig.step_eff_m must be > 0")
        if self.step_period_s < 0.0:
            raise ValueError("TimeoutConfig.step_period_s must be >= 0")
        if self.max_timeout_s < self.min_timeout_s:
            raise ValueError("TimeoutConfig.max_timeout_s < min_timeout_s")
        if self.timeout_scale <= 0.0:
            raise ValueError("TimeoutConfig.timeout_scale must be > 0")


def wrap_deg(angle_deg: float) -> float:
    """Wrap an angle in degrees to ``[-180, 180)``."""
    return (float(angle_deg) + 180.0) % 360.0 - 180.0


def normalize_cmd_type(cmd_type: Union[str, int]) -> str:
    """Return the canonical uppercase command name; raise ``ValueError`` if unknown."""
    if isinstance(cmd_type, bool):
        raise ValueError(f"invalid cmd_type: {cmd_type!r}")
    if isinstance(cmd_type, int):
        name = _CMD_BY_INT.get(cmd_type)
        if name is None:
            raise ValueError(f"unknown numeric cmd_type: {cmd_type}")
        return name
    if isinstance(cmd_type, str):
        name = cmd_type.strip().upper()
        # Tolerate a few spellings seen in task JSON.
        name = {"WMOVEZ": "WMOVE", "BMOVEZ": "BMOVE"}.get(name, name)
        if name == "SETZ":
            name = "SET"
        if name in _CMD_NAMES:
            return name
        raise ValueError(f"unknown cmd_type: {cmd_type!r}")
    raise ValueError(f"invalid cmd_type: {cmd_type!r}")


def _parse_axes(axes: Optional[str]) -> set:
    """Parse the BasicMotion ``axes`` string into a set of active axes.

    ``uv_control.fuse_target_axes`` treats ``axes`` as a substring test, so we do
    the same: ``"xy"``, ``"x,rz"`` and ``"x y rz"`` all work.  Empty/None means
    "all axes", which is also the BasicMotion convention.
    """
    if axes is None or (isinstance(axes, str) and not axes.strip()):
        return {"x", "y", "z", "rz"}
    if not isinstance(axes, str):
        raise ValueError(f"axes must be a string, got {type(axes).__name__}")
    raw = axes.lower()
    active = set()
    if "x" in raw:
        active.add("x")
    if "y" in raw:
        active.add("y")
    if "z" in raw:
        active.add("z")
    if "rz" in raw or "yaw" in raw or "r" in raw:
        active.add("rz")
    if not active:
        raise ValueError(f"axes={axes!r} does not select any axis")
    return active


def active_axes(cmd_type: Union[str, int], axes: Optional[str] = "") -> set:
    """Return the axes that participate in the motion for this command.

    * ``SET`` / ``WMOVE`` / ``WTRAVEL`` / velocity / force commands honour
      ``axes`` (``uv_control.fuse_target_axes``).
    * ``BMOVE`` / ``BTRAVEL`` are body offsets — ``axes`` does not participate —
      and ``START`` / ``STAY`` ignore targets entirely.
    """
    cmd = normalize_cmd_type(cmd_type)
    if cmd in ("START", "STAY"):
        return set()
    if cmd in ("BMOVE", "BTRAVEL"):
        return {"x", "y", "z", "rz"}
    return _parse_axes(axes)


def _get(pose: PoseLike, key: str) -> float:
    if pose is None:
        return 0.0
    if isinstance(pose, Mapping):
        # Accept the short names used by observation JSON as well as the
        # PoseInfo-style names.
        aliases = {
            "x": ("x", "robot_x", "target_x"),
            "y": ("y", "robot_y", "target_y"),
            "z": ("z", "robot_z", "target_z"),
            "yaw": ("yaw", "rz", "robot_yaw", "target_yaw"),
        }[key]
        for alias in aliases:
            if alias in pose and pose[alias] is not None:
                return float(pose[alias])
        return 0.0
    if isinstance(pose, Sequence) and not isinstance(pose, (str, bytes)):
        index = {"x": 0, "y": 1, "z": 2, "yaw": 3}[key]
        try:
            return float(pose[index])
        except (IndexError, TypeError):
            return 0.0
    for attr in {
        "x": ("x", "robot_x"),
        "y": ("y", "robot_y"),
        "z": ("z", "robot_z"),
        "yaw": ("yaw", "rz", "robot_yaw"),
    }[key]:
        if hasattr(pose, attr):
            value = getattr(pose, attr)
            if value is not None:
                return float(value)
    return 0.0


def _coerce_config(cfg: Union[TimeoutConfig, Mapping[str, Any], None]) -> TimeoutConfig:
    if cfg is None:
        return TimeoutConfig()
    if isinstance(cfg, TimeoutConfig):
        return cfg
    if isinstance(cfg, Mapping):
        return TimeoutConfig.from_mapping(cfg)
    raise ValueError(f"cfg must be TimeoutConfig/mapping/None, got {type(cfg).__name__}")


def estimate_timeout(
    cmd_type: str,
    current: Sequence[float],
    target: Sequence[float],
    axes: str = "",
    cfg: Optional[TimeoutConfig] = None,
) -> float:
    """Estimate a safe action timeout (seconds) for one motion command.

    Parameters
    ----------
    cmd_type:
        ``"SET" | "WMOVE" | "BMOVE" | "WTRAVEL" | "BTRAVEL" | "STAY" | "START" |
        "WVELOCITY" | "BVELOCITY" | "WFORCE" | "BFORCE"`` (an int from
        ``uv_msgs.action.BasicMotion.Goal`` is also accepted).
    current, target:
        Pose tuples ``(x, y, z, yaw_deg)`` in the **odom** frame, or mappings /
        objects exposing those names.  Body-frame commands (``BMOVE`` /
        ``BTRAVEL``) must be converted to odom absolute targets by the caller
        (skill_server owns that conversion); the formula follows the plan and
        always treats ``target`` as odom.
    axes:
        BasicMotion ``axes`` string (only used by SET/WMOVE/travel/speed
        commands; ``""`` means all axes).
    cfg:
        :class:`TimeoutConfig` (or a mapping accepted by
        :meth:`TimeoutConfig.from_mapping`).  ``None`` uses the frozen defaults.

    Returns
    -------
    float
        Clamped timeout in seconds (``min_timeout_s..max_timeout_s``).
    """
    cmd = normalize_cmd_type(cmd_type)
    conf = _coerce_config(cfg)

    if cmd in IMMEDIATE_COMMANDS or cmd in VELOCITY_COMMANDS:
        # START/STAY return immediately; velocity/force commands are bounded by
        # ``duration`` (the skill layer adds its own margin, plan §6.6.3).
        return float(conf.min_timeout_s)

    active = active_axes(cmd, axes)
    px, py, pz, pyaw = (_get(current, k) for k in ("x", "y", "z", "yaw"))
    tx, ty, tz, tyaw = (_get(target, k) for k in ("x", "y", "z", "yaw"))

    dx = (tx - px) if "x" in active else 0.0
    dy = (ty - py) if "y" in active else 0.0
    d_xy = math.hypot(dx, dy)
    d_z = abs(tz - pz) if "z" in active else 0.0
    d_yaw = abs(wrap_deg(tyaw - pyaw)) if "rz" in active else 0.0

    t_lin = max(d_xy / conf.v_xy_mps, d_z / conf.v_z_mps)

    t_step = 0.0
    if cmd in STEP_COMMANDS and d_xy > 0.0:
        # Step scheduler lower bound: each step costs at least step_period_s.
        t_step = math.ceil(d_xy / conf.step_eff_m) * conf.step_period_s

    if cmd in TRAVEL_COMMANDS:
        # Real semantics (uv_control._travel_world): turn to the bearing first,
        # then drive body-x; the target yaw only matters when already there.
        raw_dx = tx - px
        raw_dy = ty - py
        if math.hypot(raw_dx, raw_dy) > 0.01:
            bearing = math.degrees(math.atan2(raw_dy, raw_dx))
            t_turn = abs(wrap_deg(bearing - pyaw)) / conf.omega_yaw_dps
        else:
            t_turn = abs(wrap_deg(tyaw - pyaw)) / conf.omega_yaw_dps
        t_motion = t_turn + max(t_lin, t_step)
    else:
        t_motion = max(t_lin, d_yaw / conf.omega_yaw_dps, t_step)

    raw = conf.overhead_s + conf.k_safety * t_motion
    scaled = math.ceil(raw) * conf.timeout_scale
    return float(min(conf.max_timeout_s, max(conf.min_timeout_s, scaled)))
