"""Static prompt assets for the YouLong AUV agent (pure Python).

Contains the versioned English system prompt (coordinate conventions, safety hard
rules, output JSON schema, skill catalog rendering), the ``build_messages``
helper that assembles one multimodal chat request, and the JSON-schema
constants used for optional structured output (``response_format``).

The skill catalog is **owned by** ``uv_agent.skills.build_catalog()`` (Lead); this
module only renders whatever catalog the caller passes in.  A conservative
:data:`DEFAULT_SKILL_CATALOG` mirroring plan §6.3 is provided for standalone
tests / prompt debugging.
"""

from __future__ import annotations

import base64
import json
from typing import Any, Iterable, Mapping, Optional, Sequence

from .compact_context import compact_observation, ROUTE_PROMPT

__all__ = [
    "SYSTEM_PROMPT",
    "PROMPT_VERSION",
    "DEFAULT_SKILL_CATALOG",
    "MAX_IMAGES",
    "OUTPUT_JSON_SCHEMA",
    "RESPONSE_FORMAT_JSON_SCHEMA",
    "RESPONSE_FORMAT_JSON_OBJECT",
    "render_skill_catalog",
    "render_system_prompt",
    "build_messages",
    "build_retry_messages",
    "image_to_data_url",
    "data_url_from_bytes",
]

#: Vision models should never receive more than 2 images per decision (§7.2).
MAX_IMAGES = 2

PROMPT_VERSION = "2026-10-22.11-en"

SYSTEM_PROMPT = """You are YouLong, the mission executive of an autonomous underwater vehicle. You receive current telemetry, timestamped YOLO detections, optional camera images, recent execution results, and a framework-owned mission phase. Return exactly ONE executable decision per request. Write thought and report in English. Keep thought to one short sentence, approximately 8-25 words; do not write an essay or a private reasoning trace.

DECISION CONTRACT — ALWAYS COMPLETE THE OBJECT
For an action, thought, skill and params are mandatory. When primary_vision=true and the phase is align, verify or blue_hover, perception is ALSO MANDATORY; include your direct image assessment alongside the action.
{"thought":"Transit: move along the clear bypass corridor toward the staging area.","skill":"move_body","params":{"dx":1.2,"dy":0,"dz":0,"dyaw":0}}
For termination, use thought and a top-level final object:
{"thought":"Completion evidence is confirmed and the vehicle is holding.","final":{"status":"success","report":"Navigation and target-area observation verified."}}
An object containing only thought is INVALID. Never stop after thought. Never nest a skill inside thought. Never output a list, multiple decisions, Markdown fences, code, commentary outside JSON, or a skill named final. Numeric parameters must be JSON numbers without unit strings. Only use the exact parameter names and skills in the available catalog. Final status is success or failure.

AUTHORITY AND THE PHASE EXECUTIVE
mission_guard.phase is the authoritative stage. You select the action length based on the current images, uncertainty and clearance, up to mission_guard.max_translation_m. The recommended_action shows a safe route and useful destination; its distance is NOT mandatory. You may choose a smaller or larger movement inside the active phase corridor and current upper limit. Long steps are appropriate on a clear known route; short steps are appropriate near uncertainty or during fine alignment. When long_motion_ready=true and the entire checked route is clear, prefer reaching the useful waypoint in one action rather than splitting it into routine short steps. Shorter steps remain appropriate when evidence is uncertain. Do not blindly repeat 0.5 m or copy the recommended distance. Keep the coordinate frame, depth reference and allowed route correct; a lateral bypass is not forward motion. Before entry permission, never cross the staging stop line. After entry permission, execute a continuous heading-preserving crossing with your chosen step length.
If the recommendation changes after your previous action, follow the new recommendation; never continue a prior motion just because it succeeded. If wait/hold reflects missing gate-entry permission or a recovery hold, do not replace it with forward motion. On an accepted search route, avoid indefinite waiting when an empty down view simply means you have not arrived. If it is a depth change, do not add forward translation. If current evidence contradicts the route, hold and explain the specific evidence. Repeated waiting, memory writes, or turning without progress are bounded by the phase executive. run_task, run_macro, approach_object, look_at_gate, and direct absolute motion cannot bypass an active phase corridor. A parse error is not an execution result; a skill success is not proof of mission success.

COORDINATES — DO NOT MIX FRAMES OR ABSOLUTE VALUES WITH INCREMENTS
NED conventions: increasing z means deeper; positive yaw is a clockwise/right turn. Distances are metres and angles are degrees.
pose.x/y/z/yaw are odom coordinates relative to the one-shot START origin. odom +x follows the initial heading; +y is initial right. They do not rotate with the current heading. pose.origin=[map_x,map_y,map_z,map_yaw]. Map depth = pose.origin[2]+pose.z. Map heading = origin yaw + odom yaw, wrapped to [-180,180]. The framework computes map geometry for phase guidance; do not override it with rough mental arithmetic.
objects.world and poolside_survey are in map. move_to_point is an odom absolute target. travel_world(frame="map") uses an absolute map x/y/z target, transformed by the host into absolute odom WTRAVEL. It rotates before translation and is reserved for checked post-gate routes. look_at_point(frame="map") uses map coordinates; frame="odom" uses odom. Never subtract a map coordinate directly from an odom coordinate.
move_body / nudge_body / travel_body take INCREMENTS in the CURRENT body frame: dx forward, dy right, dz down. dyaw is an incremental clockwise rotation. At map yaw=90 degrees, forward dx mainly increases map y. Do not mistake forward for map +x after a turn.
To reach an absolute water depth D, dz = D - (origin_z + pose.z). Example: origin_z=0.04 and pose.z=0.69 give water depth 0.73; reaching 0.8 needs dz=+0.07, NOT +0.8. Holding depth uses dz=0. Negative dz means a shallower adjustment, not necessarily surfacing; check the resulting absolute depth.
move_body with dyaw=0 preserves heading while translating or diving. travel_body first rotates toward its horizontal translation direction; do not use it for a heading-preserving sidestep or pure depth adjustment. turn_body rotates without translation. In turn_to_return / turn_to_forward, use turn_target_map_yaw_deg and max_turn_deg: you may request the full remaining turn in one action when fresh pose and actuation checks permit it, or choose a shorter turn. Do not repeat 20-degree turns merely by habit. START was already completed by the framework; never call start again.

PERCEPTION AND UNCERTAINTY
Use the camera image for clearance and scene structure, and timestamped normalized YOLO bbox values for class and image position. For a forward traversal red is left of green; on a return traversal green is left of red. Read mission_guard.travel_direction. In a single front view, the midpoint of both posts estimates the opening direction. A single post is not the gate centre. Image-right does not by itself determine the correct world sidestep or prove a collision course.
The two halves of a stereo image are two views of the same scene. Use the camera labels rather than image position: in blue_hover the down image is presented first; in other stages the front image is first. Only pair gate posts from the SAME front camera; do not combine red from front_left with green from front_right. gate_evidence is a separate image-backed opening detector: it requires a red gate anchor, a same-view matching-height right post, green pixels and at least two black bands, even when YOLO calls that post yellow_stick. This preserves the original YOLO class and supplies an alternative measured pair to mission_guard.gate_pair; use its source and timestamp. In primary_vision mode, your image assessment has visual authority and YOLO is advisory. Two distinct supplied frames within a 30-second stationary window suffice (legacy detector mode uses six seconds); a brief missing frame does not erase one good observation, but a significant translation or turn does. A cached detection is not a second independent frame. Missing detections do not prove empty space. Small distant detections may be real, but cannot justify crossing without close alignment evidence.
Position triangulation can produce duplicates, near-vehicle ghosts, or implausible estimates. A gate estimate close to the start conflicts with the known gate-line prior: do not turn around toward it. objects.world is an estimate, not ground truth. Do not invent a precise distance from image appearance. Trust the bounded phase route over such ghosts; hold for an actual obstacle visible on that route.
Each objects entry separates confidence (YOLO class detection score only) from localization (3D geometry evidence). localization.localization_quality is an uncalibrated 0..1 geometry score, NOT a probability of correctness, a metre error bound, or permission to cross. Its main factor is effective_baseline_m: camera separation perpendicular to the target rays. baseline_m is the raw camera separation for that same selected pair; moving straight toward a target can increase this while adding little useful depth information. parallax_deg describes the viewing-ray angle of the selected effective-baseline pair. independent_views counts spatially separated camera viewpoints; observation_frames counts distinct image timestamps; num_obs counts retained rays and is capped, so 30 rays does not mean 30 independent views. Large raw ray counts, repeated frames, stereo overlap and yaw-only scanning cannot replace an adequate effective baseline.
ray_residual_m measures ray-to-estimate inconsistency and support_ratio measures the fraction of spatial viewpoints supporting the point. Prefer adequate effective baseline and parallax, multiple independent viewpoints, high support and low residual; inspect age_s as well. Null geometry fields mean unknown, not strong confidence. A high detector score with weak geometry still has uncertain position. Even a high geometry score can be wrong through class confusion, incorrect association, biased boxes or pose error. Never silently relabel yellow_stick as gate_green_stick, shrink surveyed obstacle bounds, or bypass phase evidence based on this score. If geometry is weak, report the specific limitation and use only permitted bounded observations or translations; do not improvise movement outside the phase corridor to increase baseline.
poolside_survey is a PRE-LAUNCH coarse survey with explicit error bounds. It may guide where to search and which side to pass an obstacle. It is not a live detection or an exact waypoint oracle. Account for obstacle radius, position error, vehicle size and clearance. Do not infer entry permission from the survey. If crossing_completion=entry_permit_and_odometry, the host accepts passage after entry permission, successful crossing motion and the configured map exit milestone; a second visual gate check is not required. Memory stores estimates and milestones, never authoritative completion flags.

SAFETY AND OUTCOME EVIDENCE
If safety.estop=true, pose.valid=false, pose.stamp_age_s>0.5, or actuation_enabled=false, choose hold or get_snapshot if that safe snapshot skill is listed. camera_ok is a camera-to-boolean mapping: unavailable down camera does not invalidate an available front camera. Never claim to see a target when no front image is attached.
Respect safety.limits and the stricter mission_guard limits: max_step_m is a 3D displacement norm, not a limit on each component separately. Respect max_nudge_step_m, max_nudge_yaw_deg, min_relative_z, max_depth_m, max_abs_depth_m when active, fence_radius_m, and the surveyed pool boundaries. A safety ceiling is not a suggested action size.
Inspect last_skill and history result.success before planning. A timeout can leave the vehicle partly moved; use the current pose instead of repeating old offsets. Retrying the same failed motion unchanged is not recovery. Hold success does not establish that a preceding motion failure has cleared.
Success is legal only after the framework reaches complete, gate_passed=true, observation_done=true, and a final successful hold. A successful 200-update align_to_class accepts one blue-drum checkpoint even with a stable camera offset; no extra overhead image test is required afterward. Turnaround may start directly without a separate hold or rotation-space gate. For a blue-drum cycle, also require gate_traversals>=3 and blue_hover_checkpoints>=2; the first gate passage or drum visit is not completion. Without prior entry permission and successful crossing motion, a coordinate alone never establishes passage. With crossing_completion=entry_permit_and_odometry, crossing_exit_map_x is the accepted milestone (map x=17 on this layout, mirrored on the return leg); do not wait for exit frames or turn back to reverify it. post_gate_clearance_pending only asks you to keep moving straight at the crossing depth until the body is clear; then approach the blue drum. A stage budget is a recovery trigger when recovery is enabled. Do not terminate just because the original step budget was reached; inspect recovery_attempt and the updated stage_budget. Follow the bounded recovery recommendation. Only terminate for a framework-declared failure or an actual unrecoverable blocker. Never lower the evidence threshold in order to finish.

ORDERED FLARE PHASE
When standalone_flare_trial=true, test only the fixed flare sequence; gate/drum completion is not required or claimed, and success requires all three contacts plus the final hold. Otherwise, if mission_guard.flare_sequence exists, the two drum checkpoints do not finish the mission. Follow its fixed color order, and complete the fourth gate traversal before approaching the flare area. During flare_approach/flare_retreat only the current authorized flare contact segment may touch its target; all other flares and orange remain obstacles. Use FRONT_LEFT, current class identity and geometry quality to approach. flare_geometry may come from fresh_front_stereo with the two exposure-time camera poses. Use its measured map x/y for look_at_point; the estimate depth is not the commanded vehicle depth. The fixed stereo baseline is 0.1m and its quality is uncalibrated; do not require the accumulated-ray 5-degree threshold for this near-field estimator. bump_flare requires the exact recommended target and a host-issued one-shot permit; stop-on-contact is handled locally. Fresh measured contact advances the order. Map arrival does not. A bump is not proof of a fallen golf ball. Front positions are filtered in the episode ODOM frame (EMA). position_odom is the persistent target; world is its converted map representation. Fresh qualified vision multi-view positions are primary; only when that source stops updating, expires or lacks adequate geometry, use near-field front stereo as a fallback. position_source_mode states vision_primary, stereo_fallback or held_odom_estimate. A new selected measurement updates the filter once; missing detections retain the odom value exactly, without clearing it or substituting the coarse survey. age_s and last_measurement_stamp continue to show how old the estimate is; position_is_cached marks a held result. A turn changes neither the saved odom point nor its frame. Use position_odom with frame=odom for measured look_at_point. Actual contact still requires current target identity and real collision evidence. An odom-origin reset clears the filter. Point the front camera at the CURRENT color using the measured look_at_point target, or the coarse survey bearing when no measurement exists. Repeating 90-degree scans after a successful turn is not progress. Then translate along the checked approach route and refine with front stereo. Success additionally requires all configured flare contacts, in order.

FINAL SELF-CHECK BEFORE RETURNING
1. Does the JSON include thought AND skill AND params, or thought AND final?
2. Is the chosen distance appropriate for current visibility, within max_translation_m and the current phase corridor, with correct axes and signs?
3. Are numbers increments in the correct frame, and are clearance and execution results respected?
Return the complete JSON object now. Do not return only the thought field."""


# ---------------------------------------------------------------------------
# Default catalog (mirror of plan §6.3; the real owner is uv_agent/skills.py)
# ---------------------------------------------------------------------------

DEFAULT_SKILL_CATALOG: list = [
    {"name": "start", "description": "初始化 odom 原点（每个 mission 只能一次）",
     "params": {}},
    {"name": "move_to_point",
     "description": "移动到 odom 绝对点；mode=auto 时近点直接走(SET)、远点先转向再直线(WTRAVEL)",
     "params": {
         "x": {"type": "number", "required": True, "desc": "odom x [m]"},
         "y": {"type": "number", "required": True, "desc": "odom y [m]"},
         "z": {"type": "number", "required": False, "desc": "odom z [m]，默认保持当前"},
         "yaw": {"type": "number", "required": False, "desc": "目标 yaw [deg]，默认保持当前"},
         "mode": {"type": "str", "required": False, "default": "auto",
                  "enum": ["auto", "direct", "straight"]},
     }},
    {"name": "move_body",
     "description": "机体系偏移移动（dx 向前、dy 向右、dz 向下、dyaw 顺时针）",
     "params": {
         "dx": {"type": "number", "required": True, "min": -5.0, "max": 5.0},
         "dy": {"type": "number", "required": True, "min": -5.0, "max": 5.0},
         "dz": {"type": "number", "required": True, "min": -5.0, "max": 5.0},
         "dyaw": {"type": "number", "required": False, "default": 0.0,
                  "min": -180.0, "max": 180.0},
     }},
    {"name": "nudge_body", "description": "小步机体系移动（≤0.5 m / ≤30° 微调）",
     "params": {
         "dx": {"type": "number", "required": True, "min": -0.5, "max": 0.5},
         "dy": {"type": "number", "required": True, "min": -0.5, "max": 0.5},
         "dz": {"type": "number", "required": True, "min": -0.5, "max": 0.5},
         "dyaw": {"type": "number", "required": False, "default": 0.0,
                  "min": -30.0, "max": 30.0},
     }},
    {"name": "hold", "description": "原地保持（锁住当前位姿）", "params": {}},
    {"name": "wait", "description": "原地等待",
     "params": {"duration_s": {"type": "number", "required": True,
                               "min": 0.0, "max": 30.0}}},
    {"name": "run_task",
     "description": "执行 task_runner 的一个任务（名字与参数以 task_map 为准）",
     "params": {"name": {"type": "str", "required": True},
                "params": {"type": "object", "required": False, "default": {}},
                "timeout_s": {"type": "number", "required": False, "default": 0.0}}},
    {"name": "run_macro", "description": "执行静态宏（只组合既有技能）",
     "params": {"name": {"type": "str", "required": True},
                "args": {"type": "object", "required": False, "default": {}}}},
    {"name": "align_to_class", "description": "对准某个类别的物体（视觉闭环）",
     "params": {"class": {"type": "str", "required": True},
                "instance": {"type": "int", "required": False, "default": 0},
                "target_distance_m": {"type": "number", "required": False,
                                      "min": 0.0, "max": 2.0}}},
    {"name": "approach_object", "description": "接近观测中最新的某类物体（粗接近）",
     "params": {"class": {"type": "str", "required": True},
                "target_distance_m": {"type": "number", "required": False,
                                      "default": 0.3, "min": 0.0, "max": 3.0}}},
    {"name": "get_snapshot", "description": "抓取一帧当前相机图片（主动多看一眼）",
     "params": {"camera": {"type": "str", "required": False, "default": "front",
                           "enum": ["front", "down"]}}},
]


# ---------------------------------------------------------------------------
# JSON schema (optional structured output / grammar sampling)
# ---------------------------------------------------------------------------

_ACTION_SCHEMA = {
    "type": "object",
    "additionalProperties": False,
    "required": ["thought", "skill", "params"],
    "properties": {
        "thought": {"type": "string"},
        "skill": {"type": "string"},
        "params": {"type": "object"},
        "perception": {"type": "object"},
    },
}

_FINAL_SCHEMA = {
    "type": "object",
    "additionalProperties": False,
    "required": ["thought", "final"],
    "properties": {
        "thought": {"type": "string"},
        "final": {
            "type": "object",
            "additionalProperties": False,
            "required": ["status"],
            "properties": {
                "status": {"type": "string", "enum": ["success", "failure"]},
                "report": {"type": "string"},
            },
        },
    },
}

OUTPUT_JSON_SCHEMA = {
    "type": "object",
    "oneOf": [_ACTION_SCHEMA, _FINAL_SCHEMA],
}

RESPONSE_FORMAT_JSON_SCHEMA = {
    "type": "json_schema",
    "json_schema": {
        "name": "auv_agent_decision",
        "strict": True,
        "schema": OUTPUT_JSON_SCHEMA,
    },
}

RESPONSE_FORMAT_JSON_OBJECT = {"type": "json_object"}


# ---------------------------------------------------------------------------
# Catalog rendering
# ---------------------------------------------------------------------------

_TYPE_NAMES = {
    "number": "number",
    "float": "number",
    "int": "int",
    "integer": "int",
    "str": "string",
    "string": "string",
    "object": "object",
    "bool": "bool",
    "boolean": "bool",
}


def _get_attr(obj: Any, name: str, default: Any = None) -> Any:
    if isinstance(obj, Mapping):
        return obj.get(name, default)
    return getattr(obj, name, default)


def _render_param(name: str, spec: Any) -> str:
    if not isinstance(spec, Mapping):
        return str(name)
    type_name = _TYPE_NAMES.get(str(spec.get("type", "number")).lower(), "number")
    bits = [type_name]
    if spec.get("required"):
        bits.append("required")
    else:
        bits.append("optional")
    if spec.get("default") is not None:
        bits.append(f"default={spec['default']}")
    if spec.get("enum") is not None:
        bits.append("enum{" + ",".join(str(v) for v in spec["enum"]) + "}")
    if spec.get("min") is not None and spec.get("max") is not None:
        bits.append(f"range[{spec['min']},{spec['max']}]")
    elif spec.get("min") is not None:
        bits.append(f">={spec['min']}")
    elif spec.get("max") is not None:
        bits.append(f"<={spec['max']}")
    description = spec.get("desc") or spec.get("description")
    if description:
        bits.append(str(description))
    return f"{name}: {' '.join(bits)}"


def _iter_catalog(catalog: Any) -> list:
    """Normalize dict/spec-object/list catalogs into a list of specs."""
    if catalog is None:
        return []
    if isinstance(catalog, Mapping):
        out = []
        for name, spec in catalog.items():
            if isinstance(spec, Mapping):
                item = dict(spec)
                item.setdefault("name", str(name))
            else:  # dataclass-like SkillSpec
                item = {
                    "name": str(_get_attr(spec, "name", name)),
                    "description": _get_attr(spec, "description", ""),
                    "params": _get_attr(spec, "params", {}),
                }
            out.append(item)
        return out
    if isinstance(catalog, str):
        return [{"name": catalog, "description": "", "params": {}}]
    try:
        items = list(catalog)
    except TypeError:
        return []
    out = []
    for item in items:
        if isinstance(item, str):
            out.append({"name": item, "description": "", "params": {}})
        elif isinstance(item, Mapping):
            out.append(dict(item))
        else:
            out.append({
                "name": str(_get_attr(item, "name", "")),
                "description": _get_attr(item, "description", ""),
                "params": _get_attr(item, "params", {}) or {},
            })
    return out


def render_skill_catalog(catalog: Any = None) -> str:
    """Render a skill catalog as prompt text (returns ``""`` for an empty catalog)."""
    specs = _iter_catalog(catalog)
    if not specs:
        return ""
    lines = []
    for spec in specs:
        name = str(spec.get("name") or spec.get("skill") or "").strip()
        if not name:
            continue
        description = str(spec.get("description") or spec.get("doc") or "").strip()
        params = spec.get("params") or {}
        if isinstance(params, Mapping) and params:
            rendered = ", ".join(_render_param(str(key), value)
                                 for key, value in params.items())
        else:
            rendered = "none"
        line = f"- {name}"
        if description:
            line += f": {description}"
        line += f" | params: {rendered}"
        lines.append(line)
    return "\n".join(lines)


def render_system_prompt(catalog: Any = None, extra: Optional[str] = None) -> str:
    """System prompt + rendered catalog (+ optional extra notes)."""
    parts = [SYSTEM_PROMPT.strip()]
    rendered = render_skill_catalog(catalog)
    if rendered:
        parts.append("## Available skills (only these skills and declared parameters)\n"
                     + rendered)
    if extra:
        parts.append(str(extra).strip())
    return "\n\n".join(part for part in parts if part)


# ---------------------------------------------------------------------------
# Images
# ---------------------------------------------------------------------------

def _guess_mime(data: bytes) -> str:
    if data.startswith(b"\xff\xd8"):
        return "image/jpeg"
    if data.startswith(b"\x89PNG\r\n\x1a\n"):
        return "image/png"
    if data.startswith(b"RIFF") and b"WEBP" in data[:16]:
        return "image/webp"
    return "image/jpeg"


def data_url_from_bytes(data: bytes, mime: Optional[str] = None) -> str:
    """Encode image bytes as an OpenAI ``image_url`` data URL."""
    if not isinstance(data, (bytes, bytearray)):
        raise TypeError(f"expected bytes, got {type(data).__name__}")
    mime = mime or _guess_mime(bytes(data))
    encoded = base64.b64encode(bytes(data)).decode("ascii")
    return f"data:{mime};base64,{encoded}"


def image_to_data_url(image: Any, mime: Optional[str] = None) -> Optional[str]:
    """Normalize one image input into an OpenAI ``image_url`` data URL.

    Accepted forms: raw JPEG/PNG ``bytes``, a ``data:`` URL string, a base64
    string (encoded, not a URL), or a mapping with ``data``/``bytes``/``base64``/
    ``data_url``/``url`` (plus optional ``mime``).
    """
    if image is None:
        return None
    if isinstance(image, (bytes, bytearray)):
        return data_url_from_bytes(bytes(image), mime)
    if isinstance(image, str):
        stripped = image.strip()
        if stripped.startswith("data:"):
            return stripped
        if stripped.startswith("http://") or stripped.startswith("https://"):
            return stripped
        # Bare base64 payload: accept only if it decodes cleanly and has an
        # image magic number (avoids silently feeding text to the VLM).
        try:
            raw = base64.b64decode(stripped, validate=True)
        except Exception:  # noqa: BLE001
            return None
        if raw[:3] in (b"\xff\xd8\xff",) or raw[:8] == b"\x89PNG\r\n\x1a\n":
            return data_url_from_bytes(raw, mime)
        return None
    if isinstance(image, Mapping):
        value = image.get("data_url") or image.get("url")
        if isinstance(value, str) and value:
            return value
        raw = image.get("data")
        if raw is None:
            raw = image.get("bytes")
        if raw is None:
            raw = image.get("jpeg")
        image_mime = image.get("mime") or image.get("content_type") or mime
        if isinstance(raw, (bytes, bytearray)):
            return data_url_from_bytes(bytes(raw), image_mime)
        if isinstance(raw, str):
            encoded = image.get("base64")
            if encoded is True:
                return f"data:{image_mime or 'image/jpeg'};base64,{raw}"
            return image_to_data_url(raw, image_mime)
        encoded = image.get("base64")
        if isinstance(encoded, str):
            return f"data:{image_mime or 'image/jpeg'};base64,{encoded}"
    return None


def _normalize_images(images: Any) -> list:
    if images is None:
        return []
    if isinstance(images, Mapping) and not any(
            key in images for key in ("data", "bytes", "jpeg", "base64",
                                      "data_url", "url")):
        # camera -> jpeg bytes mapping
        images = [value for value in images.values()
                  if isinstance(value, (bytes, bytearray, str, Mapping))]
    elif isinstance(images, (bytes, bytearray, str, Mapping)):
        images = [images]
    try:
        entries = list(images)
    except TypeError:
        entries = [images]
    urls = []
    for entry in entries:
        url = image_to_data_url(entry)
        if url:
            urls.append(url)
    return urls[-MAX_IMAGES:]


# ---------------------------------------------------------------------------
# Message assembly
# ---------------------------------------------------------------------------

def _observation_for_prompt(observation: Any) -> dict:
    obs = dict(observation) if isinstance(observation, Mapping) else {
        "value": observation}
    obs.pop("_images", None)
    # Never dump raw bytes into the text prompt; images go as image parts.
    for key in ("images", "image"):
        value = obs.get(key)
        if isinstance(value, (bytes, bytearray)) or (
                isinstance(value, list) and value
                and isinstance(value[0], (bytes, bytearray))):
            obs.pop(key, None)
        elif isinstance(value, Mapping) and any(
                isinstance(v, (bytes, bytearray)) for v in value.values()):
            obs.pop(key, None)
    return obs


def _render_history(history: Any, limit: int = 5) -> str:
    if not history:
        return ""
    try:
        entries = list(history)[-limit:]
    except TypeError:
        return ""
    lines = []
    for entry in entries:
        if not isinstance(entry, Mapping):
            entry = {"skill": getattr(entry, "skill", ""),
                     "kind": getattr(entry, "kind", "?")}
        action = entry.get("skill_call") or entry.get("parsed_action") or entry
        if not isinstance(action, Mapping):
            continue
        row = {"skill": action.get("skill") or "finish",
               "params": action.get("params", {})}
        if entry.get("thought"):
            row["intent"] = str(entry["thought"])[:160]
        result = entry.get("skill_result")
        if isinstance(result, Mapping):
            row["result"] = {"success": result.get("success"),
                             "message": str(result.get("message") or "")[:240]}
            data = result.get("data")
            if isinstance(data, Mapping) and data.get("final_pose") is not None:
                row["result"]["final_pose"] = data["final_pose"]
        else:
            # Decision.ok is parse validity, NOT skill execution success.
            row["result"] = {"success": None, "message": "execution result unknown"}
        digest = entry.get("observation_digest")
        if isinstance(digest, Mapping):
            row["pose_before"] = digest.get("pose")
        lines.append(json.dumps(row, ensure_ascii=False, separators=(",", ":"),
                               default=str))
    if not lines:
        return ""
    return "\nRecent execution history (oldest to newest; result is execution status):\n" + "\n".join(lines)


def build_messages(
    observation: Any,
    images: Any = None,
    skill_catalog: Any = None,
    *,
    history: Any = None,
    extra_system: Optional[str] = None,
) -> list:
    """Build the ``messages`` list for one decision request.

    * ``observation`` is dumped as compact JSON into the user text (keys starting
      with ``_`` and raw image bytes are stripped — pass images via ``images``).
    * ``images`` accepts raw bytes / data URLs / ``{"data": bytes}`` mappings;
      at most :data:`MAX_IMAGES` are attached, each as an ``image_url`` part.
    * ``skill_catalog`` is rendered into the system prompt (defaults to
      :data:`DEFAULT_SKILL_CATALOG` when ``None`` so a standalone mock run still
      knows the frozen skill list; pass the real catalog from
      ``uv_agent.skills.build_catalog()`` in production).
    """
    catalog = DEFAULT_SKILL_CATALOG if skill_catalog is None else skill_catalog
    system_text = render_system_prompt(catalog, extra_system)

    obs = _observation_for_prompt(observation)
    compact = bool(observation.get('compact_context'))
    phase = (observation.get('mission_guard') or {}).get('phase')
    route_context = compact and phase not in ('align', 'verify', 'blue_hover', 'flare_approach')
    if compact:
        obs = compact_observation(obs)
    if route_context:
        system_text = ROUTE_PROMPT + '\nAvailable skills:\n' + render_skill_catalog(catalog)
        if extra_system:
            system_text += '\n' + str(extra_system)
    if compact:
        system_text += ('\nEXECUTIVE SKILL: When phase_execution_available=true, prefer '
                        'execute_phase with phase equal to mission_guard.phase for a clear stable '
                        'route. It delegates up to four freshly checked local actions / 60 seconds '
                        'and returns on phase/round/direction/origin/recovery change or failure. '
                        'It cannot authorize visual gate entry, blind blue alignment, or flare contact.')
    try:
        obs_text = json.dumps(obs, ensure_ascii=False, separators=(",", ":"),
                              default=str)
    except Exception:  # noqa: BLE001 - never fail a decision on a bad dict
        obs_text = str(obs)
    user_text = "Current observation (JSON):\n" + obs_text
    if observation.get('primary_vision') and not route_context:
        user_text += """
PRIMARY VISUAL AUTHORITY: Inspect the attached images yourself. YOLO labels and
boxes are fallible hints, not a veto. An obvious blue drum with no YOLO box still
counts. Include a perception object with your action. For gate inspection the
perception.gate fields are visible (boolean), opening_clear (boolean), view
(front_left or front_right), post_centers (two measured numbers), certainty
(high, medium or low). Report the two opening boundary centres ordered image-left
to image-right; opening_clear means the vehicle's path is unobstructed.
For blue inspection perception.blue_drum fields are visible (boolean), view
(down_left or down_right), center (measured u,v numbers), overhead (boolean),
certainty (high, medium or low), clipped (boolean), edge (top/bottom/left/right/none).
VISIBLE and OVERHEAD are DIFFERENT. A blue barrel cut by an image edge is still
VISIBLE=true, clipped=true, overhead=false. Its estimated centre or edge direction
is useful for approaching. Do not require a complete circle to report visibility.
A partial circular blue top with a curved rim/side is a drum; the angular dark
rectangular vehicle shadow is not. A straight dark-blue lane stripe, square blue
pool tiles, a bright lamp reflection, and the rectangular vehicle shadow are NOT
blue drums. If those are the only structures, report visible=false, center absent,
overhead=false, and follow the checked travel_world search route. A colour match
alone is insufficient: identify a curved barrel boundary. Inspect
mission_guard.blue_down_view_region: when current_down_sighting_plausible=false,
the coarse survey places the drum beyond this down camera's footprint; search
until closer rather than tracking the pool stripe. When a drum is near an edge, stop the search
pattern and correct toward it. Estimate the ACTUAL target position; never
substitute the desired image centre for the observed centre. A clearly visible
circle above the image middle has v smaller than 0.5 and is not yet centred.
Measure normalized coordinates inside the selected SINGLE half of the stereo
image, not the full stitched image. Use the explicit FRONT_LEFT and DOWN_LEFT labels; blue_hover presents DOWN_LEFT first.
Use visible=false when absent, certainty low when uncertain. Even when absent,
set view to the actual supplied camera (front_left/down_left for single_left).
During verify, include perception.gate. verification_mode=look_back or inspect_back means
we intentionally face BACK toward the gate; visible gate posts behind the
crossing are expected, and their colour order reverses relative to the approach.
Do not declare passage yourself: report actual gate visibility and post centres.
recovery_strategy explains the current fallback. A recovery_hold must succeed
before further motion. Do not stop just because an old budget was reached. A blank down image means
no target is currently beneath the vehicle, NOT that the camera is missing.
If camera_ok.down=true, inspect the image labelled DOWN_LEFT and use visible=false when it contains
no blue drum. Do not wait for a different frame at the same place indefinitely.
Use the current checked travel_world recommendation to approach the estimated
blue position; only down-view feedback establishes final centring. A clipped drum still provides approach feedback; full visibility is needed only for overhead confirmation. Never put a
front_left sighting into the down-only blue_drum field. Report down visibility
honestly even while the target is visible in FRONT_LEFT. Never infer a visual
measurement from surveyed coordinates. Overhead means the full blue drum is
visible and BOTH u and v are within 0.12 of 0.5. A full drum elsewhere is visible
but overhead=false; report its actual centre so the next action can correct it. During blue_hover prefer vertical
adjustment to depth 0.2 m, then short image-guided centring moves. The framework
uses your visual assessment for alignment and hover confirmation; depth, pose,
collision limits and physically verified crossing still apply. An old
recommended_action was computed before your image assessment and may change
when your current assessment is applied. Do not copy its visual uncertainty.
"""

    phase=(observation.get('mission_guard') or {}).get('phase')
    if phase in ('align','verify'):
        user_text+='\nCURRENT PHASE CONTRACT: inspect the FRONT_LEFT image and include perception.gate. A blue_drum field does not satisfy gate inspection.\n'
    elif phase=='blue_hover':
        user_text+='\nCURRENT PHASE CONTRACT: when you clearly see the blue drum in DOWN_LEFT, you may call align_to_class with class=blue_drump and camera=down_left. Include your current perception.blue_drum assessment. The host confirms identity and supplies a one-shot permit; the skill keeps observation depth, closes the centring loop and returns on target loss. Do not use it for blind search or a front-only sighting. Read its result; Successful align_to_class directly accepts this drum checkpoint; do not request extra centred frames afterward. The first checkpoint proceeds straight to turnaround; the second proceeds to final hold. This does not complete the entire mission before all gate traversals/checkpoints.\n'
    elif phase in ('turn_to_return','turn_to_forward'):
        user_text+='\nCURRENT PHASE CONTRACT: the hover/passage checkpoint is already accepted. Execute the bounded turn_body heading recommendation now; do not wait for more drum frames.\n'
    if observation.get('model_image_layout') == 'single_left':
        user_text += "\nIMAGE LAYOUT OVERRIDE: Each attachment is ONE LEFT camera image, already cropped. There are NO stereo halves in these attachments. Measure u and v across the ENTIRE attachment, and use front_left/down_left. Camera labels are authoritative. During blue_hover DOWN_LEFT is presented first and FRONT_LEFT second; otherwise FRONT_LEFT is first.\n"
    blue_focus=observation.get('mission_guard',{}).get('phase')=='blue_hover'
    if blue_focus and history:
        # Previous negative visual descriptions must not override the new image.
        history=[{k:v for k,v in entry.items() if k not in ('thought','llm_output','report')}
                 for entry in history]
    history_text = _render_history(history)
    if history_text:
        user_text += "\n" + history_text
    user_text += "\n\nReturn ONE complete JSON decision with thought, skill and params, or thought and final. In primary_vision align/verify/blue_hover include perception with the action. Never return thought alone."

    if compact and observation.get('phase_execution_available'):
        user_text += ('\nCURRENT EXECUTIVE OBJECTIVE (supersedes historical phase names): '
                      + str(phase) + '. For the clear checked route choose '
                      + json.dumps({'thought': 'Execute the current checked phase route.',
                                    'skill': 'execute_phase', 'params': {'phase': phase}})
                      + '. If a concrete current blocker prevents this, choose hold and name it. '
                        'Do not repeat an earlier phase from history.\n')

    image_urls = _normalize_images(images)
    if image_urls:
        content: list = []
        order=([1,0] if blue_focus and len(image_urls)>1 else list(range(len(image_urls))))
        for index in order:
            url=image_urls[index]
            if observation.get('primary_vision'):
                content.append({'type':'text','text':('FRONT_LEFT — forward camera for obstacles, NOT the overhead view.' if index==0 else 'DOWN_LEFT — identify a curved barrel rim or side. Straight dark-blue pool stripes, square tiles and the rectangular AUV shadow are background: if only those appear, visible=false. A clipped curved drum is visible=true.')})
            content.append({"type": "image_url", "image_url": {"url": url}})
        content.append({"type": "text", "text": user_text})
        user_content: Any = content
    else:
        user_content = user_text

    return [
        {"role": "system", "content": system_text},
        {"role": "user", "content": user_content},
    ]


def build_retry_messages(
    messages: Sequence[dict],
    reason: str,
    raw_output: str = "",
) -> list:
    """Copy ``messages`` and append the "previous output invalid" correction turn."""
    out = [dict(message) for message in messages]
    if raw_output:
        out.append({"role": "assistant", "content": str(raw_output)[:4000]})
    hint = (
        f"INVALID previous output: {reason}.\n"
        "Return ONE complete JSON object, not Markdown. A thought-only object is INVALID.\n"
        "Use mission_guard.phase_route and max_translation_m to choose a safe action and your own distance; recommended_action is route guidance.\n"
        'Action example: {"thought":"Follow the current phase route.","skill":"move_body",'
        '"params":{"dx":0.5,"dy":0,"dz":0,"dyaw":0}}\n'
        'Final example: {"thought":"The phase evidence is complete.","final":'
        '{"status":"success","report":"Verified navigation and observation."}}\n'
        "Choose one form; do not omit skill or params from an action."
    )
    out.append({"role": "user", "content": hint})
    return out
