"""Structured observation builder for the AUV agent (pure Python).

Turns the agent node's raw state dicts (pose/velocity/MCU/task/perceptions) into
the deterministic, JSON-serializable observation handed to the LLM (plan §5.2,
§7.3).  Pure functions only: no ROS imports, no IO, so it is fully unit-testable
and can be fed from recorded data.

Frozen API (Lead)::

    build_observation(state: dict) -> dict

``state`` keys (all optional; missing values are rendered as ``None``/safe
defaults): ``pose`` (x,y,z,roll,pitch,yaw,origin?,stamp_age_s?,stamp?,valid?),
``velocity``, ``mcu``, ``task``, ``objects`` (list), ``detections`` (dict),
``line``, ``aruco_ids``, ``last_skill``, ``mission``, ``safety``, ``camera_ok``.
Optional extension keys: ``now`` (epoch seconds, for deterministic tests) and
``image_size`` (camera -> (w, h), to normalize detection bounding boxes).

Freshness filtering (plan §7.3): objects/detections/lines older than their
configured max age are dropped; a stale pose marks ``pose.valid = false``.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Sequence

__all__ = [
    "ObservationConfig",
    "DEFAULT_LIMITS",
    "build_observation",
    "observation_digest",
    "default_limits",
    "pose_state_from_pose_info",
    "task_state_from_task_status",
    "objects_from_object_array",
    "detections_from_detection_array",
    "mcu_state_from_zit_status",
    "line_state_from_line_state",
]


#: Safety limits mirrored from ``config/safety_limits.yaml`` (safe defaults).
DEFAULT_LIMITS: dict = {
    "max_step_m": 5.0,
    "max_nudge_step_m": 0.5,
    "max_nudge_yaw_deg": 30.0,
    "max_depth_m": 5.0,
    "min_relative_z": -1.0,
    "max_abs_depth_m": 0.0,
    "fence_radius_m": 15.0,
}

#: Actions allowed when a critical observation item is invalid (plan §7.3).
RESTRICTED_SKILLS = ("hold", "get_snapshot")


@dataclass
class ObservationConfig:
    """Freshness thresholds (seconds), mirroring ``config/safety_limits.yaml``."""

    pose_max_age_s: float = 0.5
    objects_max_age_s: float = 2.0
    detections_max_age_s: float = 2.0
    line_max_age_s: float = 2.0
    mcu_max_age_s: float = 1.0
    task_max_age_s: float = 2.0

    @classmethod
    def from_mapping(cls, mapping: Optional[Mapping[str, Any]]) -> "ObservationConfig":
        cfg = cls()
        if not mapping:
            return cfg
        for name in ("pose_max_age_s", "objects_max_age_s", "detections_max_age_s",
                     "line_max_age_s", "mcu_max_age_s", "task_max_age_s"):
            value = mapping.get(name)
            if value is not None:
                try:
                    setattr(cfg, name, float(value))
                except (TypeError, ValueError):
                    continue
        return cfg


def default_limits() -> dict:
    return dict(DEFAULT_LIMITS)


# ---------------------------------------------------------------------------
# small coercers: every value must be JSON-safe (no NaN/Inf, no numpy types)
# ---------------------------------------------------------------------------

def _map(obj: Any) -> Mapping:
    return obj if isinstance(obj, Mapping) else {}


def _attr(obj: Any, *names: str, default: Any = None) -> Any:
    if isinstance(obj, Mapping):
        for name in names:
            if name in obj and obj[name] is not None:
                return obj[name]
        return default
    for name in names:
        value = getattr(obj, name, None)
        if value is not None:
            return value
    return default


def _num(value: Any) -> Optional[float]:
    if value is None or isinstance(value, bool):
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(number):
        return None
    return number


def _round(value: Any, digits: int = 3) -> Optional[float]:
    number = _num(value)
    return None if number is None else round(number, digits)


def _int(value: Any) -> Optional[int]:
    if value is None or isinstance(value, bool):
        return None
    try:
        return int(value)
    except (TypeError, ValueError, OverflowError):
        return None


def _bool(value: Any) -> Optional[bool]:
    if value is None:
        return None
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    if isinstance(value, str):
        lowered = value.strip().lower()
        if lowered in ("1", "true", "yes", "on"):
            return True
        if lowered in ("0", "false", "no", "off", ""):
            return False
    return None


def _str(value: Any, default: str = "") -> str:
    if value is None:
        return default
    if isinstance(value, str):
        return value
    return str(value)


def _age_from(entry: Any, now: float, *age_keys: str,
              stamp_keys: Sequence[str] = ("stamp",)) -> Optional[float]:
    """Resolve the age (s) of one entry from its **original timestamp**.

    Round-2 finding 10: a stored ``age_s``/``stamp_age_s`` is frozen at the
    moment the message was received; once the source stops updating it keeps
    looking fresh.  Therefore a real timestamp wins whenever present, and the
    agent node stores reception/observation epochs (``recv_epoch`` /
    ``last_seen_epoch``) precisely so this function can recompute the age on
    every observation build.  Explicit age remains as a legacy fallback for
    recorded data that has no timestamp.
    """
    stamp = _num(_attr(entry, *stamp_keys))
    if stamp is not None and stamp > 0:
        return max(0.0, now - stamp)
    explicit = _attr(entry, *age_keys)
    age = _num(explicit)
    if age is not None:
        return max(0.0, age)
    return None


def _fresh(age: Optional[float], max_age: float) -> bool:
    return age is None or age <= max_age


# ---------------------------------------------------------------------------
# Section builders
# ---------------------------------------------------------------------------

def _build_mission(raw: Any) -> dict:
    mission = _map(raw)
    plan = mission.get("plan")
    if isinstance(plan, (list, tuple)):
        plan = [_str(item) for item in plan]
    else:
        plan = []
    step = _int(_attr(mission, "step", "index"))
    result = {
        "id": _str(_attr(mission, "id", "mission_id")),
        "step": 0 if step is None else step,
        "goal": _str(_attr(mission, "goal", "description")),
        "plan": plan,
    }
    for key in ("remaining_steps", "remaining_time_s"):
        value = _num(mission.get(key))
        if value is not None:
            result[key] = (max(0, int(value)) if key == "remaining_steps"
                           else round(max(0.0, value), 1))
    return result


def _build_pose(raw: Any, now: float, cfg: ObservationConfig) -> dict:
    if raw is None:
        return {"x": None, "y": None, "z": None, "roll": None, "pitch": None,
                "yaw": None, "origin": None, "stamp_age_s": None, "valid": False}

    if isinstance(raw, Sequence) and not isinstance(raw, (str, bytes, Mapping)):
        values = list(raw) + [None] * 4
        raw = {"x": values[0], "y": values[1], "z": values[2], "yaw": values[3]}
    pose = _map(raw)
    age = _age_from(pose, now, "stamp_age_s", "age_s",
                    stamp_keys=("recv_epoch", "stamp"))
    origin = _attr(pose, "origin")
    if isinstance(origin, Sequence) and not isinstance(origin, (str, bytes)):
        origin = [_round(v) for v in list(origin)[:4]]
        if len(origin) < 4:
            origin = None
    else:
        # PoseInfo-style flat origin fields.
        ox = _num(_attr(pose, "origin_x"))
        if ox is None:
            origin = None
        else:
            origin = [_round(_num(_attr(pose, "origin_x"))),
                      _round(_num(_attr(pose, "origin_y"))),
                      _round(_num(_attr(pose, "origin_z"))),
                      _round(_num(_attr(pose, "origin_yaw")))]
    valid_flag = _bool(_attr(pose, "valid"))
    if valid_flag is None:
        valid_flag = True
    valid = bool(valid_flag) and _fresh(age, cfg.pose_max_age_s)
    return {
        "x": _round(_attr(pose, "x", "robot_x")),
        "y": _round(_attr(pose, "y", "robot_y")),
        "z": _round(_attr(pose, "z", "robot_z")),
        "roll": _round(_attr(pose, "roll", "robot_roll"), 2),
        "pitch": _round(_attr(pose, "pitch", "robot_pitch"), 2),
        "yaw": _round(_attr(pose, "yaw", "rz", "robot_yaw"), 2),
        "origin": origin,
        "stamp_age_s": None if age is None else round(age, 3),
        "valid": valid,
    }


def _build_velocity(raw: Any) -> dict:
    if isinstance(raw, Sequence) and not isinstance(raw, (str, bytes, Mapping)):
        values = list(raw) + [None] * 4
        raw = {"vx": values[0], "vy": values[1], "vz": values[2], "vyaw": values[3]}
    velocity = _map(raw)
    return {
        "vx": _round(_attr(velocity, "vx", "x"), 3),
        "vy": _round(_attr(velocity, "vy", "y"), 3),
        "vz": _round(_attr(velocity, "vz", "z"), 3),
        "vyaw": _round(_attr(velocity, "vyaw", "vyaw_rate", "yaw_rate"), 2),
    }


def _build_mcu(raw: Any, now: float, cfg: ObservationConfig) -> dict:
    mcu = _map(raw)
    age = _age_from(mcu, now, "stamp_age_s", "age_s",
                    stamp_keys=("recv_epoch", "stamp"))
    stale = (age is not None and age > cfg.mcu_max_age_s)
    return {
        "armed": _bool(_attr(mcu, "armed", "is_armed")),
        "control_level": _int(_attr(mcu, "control_level")),
        "navigation_ready": _bool(_attr(mcu, "navigation_ready")),
        "battery_v": _round(_attr(mcu, "battery_v", "battery_voltage"), 2),
        "error_flags": _int(_attr(mcu, "error_flags")),
        "stamp_age_s": None if age is None else round(age, 3),
        "stale": bool(stale),
    }


def _build_task(raw: Any) -> dict:
    task = _map(raw)
    return {
        "status": _int(_attr(task, "status", "status_code")),
        "index": _int(_attr(task, "index", "current_task_index")),
        "total": _int(_attr(task, "total", "total_tasks")),
        "name": _str(_attr(task, "name", "current_task_name")),
    }


def _object_world(obj: Mapping) -> Optional[list]:
    world = _attr(obj, "world", "world_xyz")
    if isinstance(world, Sequence) and not isinstance(world, (str, bytes)):
        values = list(world)[:3]
    else:
        values = [_attr(obj, "x", "world_x"),
                  _attr(obj, "y", "world_y"),
                  _attr(obj, "z", "world_z")]
    numbers = [_round(v) for v in values]
    if any(value is None for value in numbers) or len(numbers) < 3:
        return None
    return numbers


def _build_objects(raw: Any, now: float, cfg: ObservationConfig) -> list:
    if not isinstance(raw, (list, tuple)):
        return []
    out = []
    for item in raw:
        obj = _map(item)
        world = _object_world(obj)
        if world is None:
            continue
        # Per-instance last-observation time (agent node tracks it; the
        # message header stamp is only a broadcast time and would keep
        # unobserved objects looking fresh forever).
        age = _age_from(obj, now, "age_s", "stamp_age_s",
                        stamp_keys=("last_seen_epoch", "stamp"))
        if not _fresh(age, cfg.objects_max_age_s):
            continue
        class_name = _str(_attr(obj, "class", "class_name"))
        class_id = _int(_attr(obj, "class_id"))
        out.append({
            "class": class_name or (str(class_id) if class_id is not None else ""),
            "class_id": class_id,
            "instance": _int(_attr(obj, "instance", "instance_id")),
            "world": world,
            "confidence": _round(_attr(obj, "confidence"), 3),
            "num_obs": _int(_attr(obj, "num_obs", "num_observations")),
            "localization": _localization_fields(obj.get("localization", obj)),
            "age_s": None if age is None else round(age, 3),
        })
    # Collapse near-duplicates by (class, 0.5 m cell). Prefer geometry evidence;
    # a high detector score alone must not displace a better localized point.
    # This keeps the prompt bounded instead of showing 300 duplicate estimates.
    unique: dict = {}
    def evidence_rank(entry):
        return ((entry.get("localization") or {}).get("localization_quality") or 0.,
                entry.get("confidence") or 0.)
    for entry in out:
        world = entry.get("world") or [0.0, 0.0, 0.0]
        key = (entry.get("class"), round(float(world[0]) * 2.0),
               round(float(world[1]) * 2.0))
        previous = unique.get(key)
        if previous is None or evidence_rank(entry) > evidence_rank(previous):
            unique[key] = entry
    clean = sorted(unique.values(), key=evidence_rank, reverse=True)
    return clean[:16]


def _localization_fields(obj: Any) -> dict:
    """Geometry evidence, separate from the detector's class confidence."""
    fields = ("localization_quality", "baseline_m", "effective_baseline_m",
              "parallax_deg", "ray_residual_m", "support_ratio")
    result = {key: _round(_attr(obj, key), 3) for key in fields}
    result.update({key: _int(_attr(obj, key)) for key in
                   ("independent_views", "observation_frames")})
    return result


def track_object_updates(entries: list, seen: dict, now_epoch: float,
                         now_monotonic: float) -> list:
    """Use measurement timestamps; old messages retain a conservative fallback.

    A saturated ray buffer and a stationary estimate are not evidence that the
    perception stopped observing. Conversely, a fresh broadcast is not a fresh
    measurement. Source timestamps take precedence over both heuristics.
    """
    for entry in entries:
        source_time = _num(entry.get("last_seen_epoch"))
        if source_time is not None and source_time > 0:
            entry["last_seen_monotonic"] = now_monotonic - max(0., now_epoch-source_time)
        else:
            key = (entry.get("class_id"), entry.get("instance"))
            world = entry.get("world") or [0., 0., 0.]
            previous = seen.get(key)
            changed = (previous is None or previous["num_obs"] != entry.get("num_obs")
                       or max(abs(world[i]-previous["world"][i]) for i in range(3)) > .05)
            if changed:
                seen[key] = {"num_obs": entry.get("num_obs"), "world": list(world),
                             "epoch": now_epoch, "monotonic": now_monotonic}
            previous = seen[key]
            entry["last_seen_epoch"] = previous["epoch"]
            entry["last_seen_monotonic"] = previous["monotonic"]
        entry.pop("age_s", None)
    return entries


def _normalize_bbox(bbox: Any, image_size: Any) -> Optional[list]:
    if not isinstance(bbox, (list, tuple)) or len(bbox) != 4:
        return None
    values = [_num(v) for v in bbox]
    if any(value is None for value in values):
        return None
    x1, y1, x2, y2 = values  # type: ignore[misc]
    if image_size is not None:
        width = _num(image_size[0]) if len(image_size) >= 2 else None
        height = _num(image_size[1]) if len(image_size) >= 2 else None
        if width and height and width > 0 and height > 0:
            x1, x2 = x1 / width, x2 / width
            y1, y2 = y1 / height, y2 / height
    if not all(0.0 <= v <= 1.0 for v in (x1, y1, x2, y2)):
        return None
    return [round(v, 3) for v in (x1, y1, x2, y2)]


def _build_detections(raw: Any, now: float, cfg: ObservationConfig,
                      image_sizes: Mapping) -> dict:
    detections = _map(raw)
    if not detections:
        return {}
    out: dict = {}
    for camera, payload in detections.items():
        camera = _str(camera)
        if isinstance(payload, (list, tuple)):
            items = list(payload)
            age = None
        elif isinstance(payload, Mapping):
            items = _attr(payload, "detections", "items", "list") or []
            if not isinstance(items, (list, tuple)):
                items = []
            age = _age_from(payload, now, "age_s", "stamp_age_s")
        else:
            continue
        if not _fresh(age, cfg.detections_max_age_s):
            out[camera] = []
            continue
        image_size = image_sizes.get(camera) if isinstance(image_sizes, Mapping) else None
        entries = []
        for item in items:
            detection = _map(item)
            bbox = _normalize_bbox(_attr(detection, "bbox"), image_size)
            entry = {
                "class": _str(_attr(detection, "class", "class_name")),
                "class_id": _int(_attr(detection, "class_id")),
                "conf": _round(_attr(detection, "confidence", "conf"), 3),
            }
            if bbox is not None:
                entry["bbox"] = bbox
            entries.append(entry)
        out[camera] = entries
    return out


def _build_line(raw: Any, now: float, cfg: ObservationConfig) -> dict:
    lines = _map(raw)
    if "detected" in lines or "center_error" in lines:
        # Single LineState flattened by the caller: assume the down camera.
        lines = {"down": lines}
    out: dict = {}
    for camera, payload in lines.items():
        camera = _str(camera)
        line = _map(payload)
        if not line:
            continue
        age = _age_from(line, now, "age_s", "stamp_age_s")
        stale = not _fresh(age, cfg.line_max_age_s)
        out[camera] = {
            "detected": bool(_bool(_attr(line, "detected"))) and not stale,
            "center_error": _round(_attr(line, "center_error"), 3),
            "age_s": None if age is None else round(age, 3),
            "stale": bool(stale),
        }
    return out


def _build_aruco(raw: Any) -> list:
    if raw is None:
        return []
    if isinstance(raw, Mapping):
        values = _attr(raw, "ids", "aruco_ids")
        if isinstance(values, (list, tuple)):
            return [_int(v) for v in values if _int(v) is not None]
        # camera -> [ids]
        out = []
        for ids in raw.values():
            if isinstance(ids, (list, tuple)):
                for value in ids:
                    if _int(value) is not None and _int(value) not in out:
                        out.append(_int(value))
        return out
    if isinstance(raw, (list, tuple, set)):
        out = []
        for value in raw:
            number = _int(value)
            if number is not None and number not in out:
                out.append(number)
        return out
    return []


def _build_last_skill(raw: Any) -> dict:
    if not raw:
        return {"name": "", "ok": None, "message": "", "elapsed_s": None}
    skill = _map(raw)
    ok = _bool(_attr(skill, "ok", "success"))
    return {
        "name": _str(_attr(skill, "name", "skill")),
        "ok": ok,
        "message": _str(_attr(skill, "message", "reason")),
        "elapsed_s": _round(_attr(skill, "elapsed_s", "elapsed"), 2),
    }


def _build_memory(raw: Any) -> dict:
    """Compact memory snapshot for the LLM (notes + estimated object positions)."""
    memory = _map(raw)
    notes = memory.get("notes") if isinstance(memory, (Mapping,)) else None
    notes = notes if isinstance(notes, (list, tuple)) else []
    clean_notes = []
    for note in notes[-20:]:
        item = _map(note)
        text = _str(_attr(item, "text", "note"))
        if text:
            clean_notes.append({
                "t": _round(_attr(item, "t", "stamp"), 1),
                "text": text[:300],
            })
    objects = _map(memory.get("objects"))
    clean_objects = {}
    for name, value in objects.items():
        entry = _map(value)
        clean_objects[_str(name)] = {
            "x": _round(_attr(entry, "x")),
            "y": _round(_attr(entry, "y")),
            "z": _round(_attr(entry, "z")),
            "confidence": _round(_attr(entry, "confidence"), 2),
            "t": _round(_attr(entry, "t", "stamp"), 1),
        }
    return {"notes": clean_notes, "objects": clean_objects}


def _build_safety(raw: Any) -> dict:
    safety = _map(raw)
    limits = dict(DEFAULT_LIMITS)
    raw_limits = _attr(safety, "limits")
    for key in limits:
        value = None
        if isinstance(raw_limits, Mapping):
            value = _num(raw_limits.get(key))
        if value is None:
            # Tolerate flat `safety.<limit>` fields (agent_node state shape).
            value = _num(safety.get(key))
        if value is not None:
            limits[key] = value
    return {
        "estop": bool(_bool(_attr(safety, "estop", "estopped"))),
        "actuation_enabled": bool(_bool(_attr(safety, "actuation_enabled"))),
        "limits": limits,
    }


def _build_camera_ok(raw: Any) -> Any:
    if raw is None:
        return None
    if isinstance(raw, Mapping):
        return {_str(key): _bool(value) for key, value in raw.items()}
    return _bool(raw)


# ---------------------------------------------------------------------------
# Public entry point
# ---------------------------------------------------------------------------

def _build_gate_evidence(raw: Any, now: float) -> dict:
    out = {}
    for camera, payload in _map(raw).items():
        p = _map(payload)
        stamp = _num(p.get('stamp'))
        evidence = _map(p.get('evidence'))
        if (camera not in ('front_left', 'front_right') or stamp is None
                or not 0 <= now-stamp <= .75
                or evidence.get('source') != 'red_anchor_green_pixels_black_bands'):
            continue
        boxes = [_normalize_bbox(evidence.get(k), None) for k in ('red_bbox', 'green_bbox')]
        bands = _int(evidence.get('dark_bands'))
        fraction = _num(evidence.get('green_row_fraction'))
        if any(b is None for b in boxes) or bands is None or bands < 2 or fraction is None or fraction < .35:
            continue
        r, g = boxes
        out[camera] = {'stamp': stamp, 'source': evidence['source'],
                       'red_bbox': r, 'green_bbox': g,
                       'center_error': round((r[0]+r[2]+g[0]+g[2])/4-.5, 4),
                       'span': round((g[0]+g[2]-r[0]-r[2])/2, 4),
                       'dark_bands': bands, 'green_row_fraction': fraction,
                       'green_detector_class': _str(evidence.get('green_detector_class'))}
    return out


def build_observation(
    state: Optional[Mapping[str, Any]],
    *,
    now: Optional[float] = None,
    config: Optional[ObservationConfig] = None,
) -> dict:
    """Build the LLM observation dict from the agent node's state dict.

    The returned dict is guaranteed JSON-serializable (``float('nan')``/``inf``
    become ``None``) and key order is stable, so it can be hashed/compared in
    tests and replay.
    """
    state = _map(state)
    cfg = config or ObservationConfig()
    t = _num(now if now is not None else state.get("now"))
    current = float(t) if t is not None else time.time()
    image_sizes = state.get("image_size")
    if not isinstance(image_sizes, Mapping):
        image_sizes = {}

    return {
        "t": round(current, 3),
        "mission": _build_mission(state.get("mission")),
        "pose": _build_pose(state.get("pose"), current, cfg),
        "velocity": _build_velocity(state.get("velocity")),
        "mcu": _build_mcu(state.get("mcu"), current, cfg),
        "task": _build_task(state.get("task")),
        "objects": _build_objects(state.get("objects"), current, cfg),
        **({"flare_contacts": state["flare_contacts"]}
           if isinstance(state.get("flare_contacts"), Mapping)
           and 0 <= current-float(state["flare_contacts"].get("stamp",0)) <= 1. else {}),
        **({"camera_poses": state["camera_poses"]} if isinstance(state.get("camera_poses"),Mapping) else {}),
        "detection_stamps": {
            str(camera): _round(payload.get("stamp"), 6)
            for camera, payload in _map(state.get("detections")).items()
            if isinstance(payload, Mapping) and _num(payload.get("stamp")) is not None
        },
        "detections": _build_detections(
            state.get("detections", state.get("detections_summary")),
            current, cfg, image_sizes),
        "line": _build_line(state.get("line"), current, cfg),
        "aruco_ids": _build_aruco(state.get("aruco_ids")),
        "last_skill": _build_last_skill(state.get("last_skill")),
        "memory": _build_memory(state.get("memory")),
        "safety": _build_safety(state.get("safety")),
        "camera_ok": _build_camera_ok(state.get("camera_ok")),
        **({"gate_evidence": _build_gate_evidence(state['gate_evidence'], current)}
           if 'gate_evidence' in state else {}),
    }


def observation_digest(observation: Mapping[str, Any],
                       front_image: Optional[str] = None) -> dict:
    """Compact digest of an observation for ``decisions.jsonl`` (README §3.2)."""
    obs = _map(observation)
    pose = _map(obs.get("pose"))
    objects = obs.get("objects")
    objects = objects if isinstance(objects, (list, tuple)) else []
    object_ages = [_num(_map(item).get("age_s")) for item in objects]
    object_ages = [age for age in object_ages if age is not None]
    origin = _attr(pose, "origin")
    if isinstance(origin, (list, tuple)):
        origin = [_round(v) for v in list(origin)[:4]]
    else:
        origin = None
    return {
        "pose": [_round(_attr(pose, "x")), _round(_attr(pose, "y")),
                 _round(_attr(pose, "z")), _round(_attr(pose, "yaw"))],
        # The odom origin changes on START; the episode summary uses it to
        # avoid counting the map->odom coordinate jump as travelled distance.
        "origin": origin,
        "objects": len(objects),
        "front_image": front_image,
        "stale": {
            "pose_age_s": _round(_attr(pose, "stamp_age_s")),
            "objects_age_s": round(min(object_ages), 3) if object_ages else None,
            "mcu_age_s": _round(_map(obs.get("mcu")).get("stamp_age_s")),
        },
    }


# ---------------------------------------------------------------------------
# ROS-message adapters (duck-typed; no ROS imports)
# ---------------------------------------------------------------------------

def _stamp_seconds(stamp: Any) -> Optional[float]:
    if stamp is None:
        return None
    if isinstance(stamp, (int, float)) and not isinstance(stamp, bool):
        return float(stamp)
    sec = _num(getattr(stamp, "sec", None))
    nanosec = _num(getattr(stamp, "nanosec", None))
    if sec is None:
        return None
    return sec + (nanosec or 0.0) * 1e-9


def pose_state_from_pose_info(msg: Any) -> dict:
    """Convert a ``uv_msgs/PoseInfo`` into the ``state['pose']`` dict."""
    stamp = _stamp_seconds(getattr(msg, "stamp", None))
    return {
        "x": _round(getattr(msg, "robot_x", None)),
        "y": _round(getattr(msg, "robot_y", None)),
        "z": _round(getattr(msg, "robot_z", None)),
        "roll": _round(getattr(msg, "robot_roll", None), 2),
        "pitch": _round(getattr(msg, "robot_pitch", None), 2),
        "yaw": _round(getattr(msg, "robot_yaw", None), 2),
        "origin": [_round(getattr(msg, "origin_x", None)),
                   _round(getattr(msg, "origin_y", None)),
                   _round(getattr(msg, "origin_z", None)),
                   _round(getattr(msg, "origin_yaw", None), 2)],
        "stamp": None if stamp is None else round(stamp, 6),
    }


def task_state_from_task_status(msg: Any) -> dict:
    """Convert a ``uv_msgs/TaskStatus`` into the ``state['task']`` dict."""
    return {
        "status": _int(getattr(msg, "status", None)),
        "index": _int(getattr(msg, "current_task_index", None)),
        "total": _int(getattr(msg, "total_tasks", None)),
        "name": _str(getattr(msg, "current_task_name", None)),
    }


def objects_from_object_array(msg: Any, now: Optional[float] = None) -> list:
    """Convert a ``uv_msgs/ObjectPositionArray`` into ``state['objects']``."""
    current = float(now if now is not None else time.time())
    stamp = _stamp_seconds(getattr(getattr(msg, "header", None), "stamp", None))
    age = None if stamp is None else max(0.0, current - stamp)
    out = []
    for obj in getattr(msg, "objects", []) or []:
        out.append({
            "class_id": _int(getattr(obj, "class_id", None)),
            "class": _str(getattr(obj, "class_name", None)),
            "instance": _int(getattr(obj, "instance_id", None)),
            "world": [_round(getattr(obj, "world_x", None)),
                      _round(getattr(obj, "world_y", None)),
                      _round(getattr(obj, "world_z", None))],
            "confidence": _round(getattr(obj, "confidence", None), 3),
            "num_obs": _int(getattr(obj, "num_observations", None)),
            "localization": _localization_fields(obj),
            "age_s": None if age is None else round(age, 3),
        })
        observed = _stamp_seconds(getattr(obj, "last_observed", None))
        if observed is not None and observed > 0:
            out[-1]["last_seen_epoch"] = observed
            out[-1]["age_s"] = round(max(0., current-observed), 3)
    return out


def detections_from_detection_array(msg: Any,
                                    class_names: Optional[Mapping] = None) -> dict:
    """Convert a ``uv_msgs/DetectionArray`` into ``state['detections']``."""
    camera = _str(getattr(msg, "camera_name", "front")) or "front"
    stamp = _stamp_seconds(getattr(getattr(msg, "header", None), "stamp", None))
    items = []
    names = class_names or {}
    for detection in getattr(msg, "detections", []) or []:
        class_id = _int(getattr(detection, "class_id", None))
        items.append({
            "class_id": class_id,
            "class": _str(names.get(class_id, "")) if isinstance(names, Mapping) else "",
            "confidence": _round(getattr(detection, "confidence", None), 3),
            "bbox": [_round(getattr(detection, name, None))
                     for name in ("bbox_x1", "bbox_y1", "bbox_x2", "bbox_y2")],
        })
    payload: dict = {"detections": items}
    if stamp is not None:
        payload["stamp"] = round(stamp, 6)
    return {camera: payload}


def mcu_state_from_zit_status(msg: Any) -> dict:
    """Convert a ``zit6_interfaces/ZitStatus`` into ``state['mcu']``."""
    return {
        "armed": _bool(getattr(msg, "is_armed", None)),
        "control_level": _int(getattr(msg, "control_level", None)),
        "navigation_ready": _bool(getattr(msg, "navigation_ready", None)),
        "battery_v": _round(getattr(msg, "battery_voltage", None), 2),
        "error_flags": _int(getattr(msg, "error_flags", None)),
    }


def line_state_from_line_state(msg: Any) -> dict:
    """Convert a ``uv_msgs/LineState`` into ``state['line']``."""
    camera = _str(getattr(msg, "camera_name", None)) or "down"
    payload = {
        "detected": bool(_bool(getattr(msg, "detected", None))),
        "center_error": _round(getattr(msg, "center_error", None), 3),
        "heading_error_deg": _round(getattr(msg, "heading_error_deg", None), 3),
        "area_ratio": _round(getattr(msg, "area_ratio", None), 3),
    }
    stamp = _stamp_seconds(getattr(msg, "stamp", None))
    if stamp is not None:
        payload["stamp"] = round(stamp, 6)
    return {camera: payload}
