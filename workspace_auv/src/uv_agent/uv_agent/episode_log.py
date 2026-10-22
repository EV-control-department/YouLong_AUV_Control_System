"""Episode black-box logger for the YouLong agent (``youlong/episodes/<id>/``).

Writes the three machine-readable episode files frozen in ``youlong/README.md``
§3, plus optional sampled images / raw LLM debug:

* ``meta.json``      — run metadata + result + stats (atomic write, updatable)
* ``decisions.jsonl``— one JSON per decision, **append-only** (fact source)
* ``summary.json``   — metrics aggregated from the decisions (comparable runs)

Exception policy (README §2/§4): logging must never affect motion or safety.
Every method catches OS/serialization errors, logs a warning and returns
``False``/``None`` instead of raising; ``EpisodeLogger.degraded`` records that the
episode directory is not writable.

Frozen API (Lead)::

    logger = EpisodeLogger(root, episode_id=None)
    logger.log_decision(record: dict) -> bool
    logger.write_meta(meta: dict)     -> bool
    logger.write_summary(summary: dict) -> bool
    logger.path  # episode directory
"""

from __future__ import annotations

import hashlib
import json
import logging
import re
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional, Union

from . import runtime_data as rt

__all__ = [
    "SCHEMA_VERSION",
    "EpisodeLogger",
    "build_meta",
    "build_summary",
    "build_stats",
    "image_digest",
    "redact_secrets",
]

log = logging.getLogger(__name__)

SCHEMA_VERSION = 1

_META_DEFAULTS = {
    "schema_version": SCHEMA_VERSION,
    "started_at": None,
    "ended_at": None,
    "mission": {},
    "backend": {},
    "flags": {},
    "environment": {},
    "result": {"status": "running", "summary": ""},
    "stats": {},
}

_SUMMARY_DEFAULTS = {
    "schema_version": SCHEMA_VERSION,
    "task_success": False,
    "skill_sequence": [],
    "metrics": {},
    "safety": {"estop_count": 0, "rejected_actions": 0, "interventions": 0},
    "notes": [],
}

_SECRET_KEY_RE = re.compile(
    r"(api[_-]?key|authorization|bearer|secret|password|credential|token)", re.I)
_SECRET_VALUE_RE = re.compile(r"\b(sk-[A-Za-z0-9_\-]{8,})\b")


def _is_episode_dir(path: Path) -> bool:
    """True when ``path`` itself is an episode directory (not the youlong root)."""
    if rt._EPISODE_ID_RE.match(path.name):
        return True
    if path.parent.name == rt.EPISODES_DIRNAME and path.name != rt.EPISODES_DIRNAME:
        return True
    try:
        return path.is_dir() and any(
            (path / name).exists()
            for name in ("meta.json", "decisions.jsonl", "summary.json"))
    except OSError:
        return False


# ---------------------------------------------------------------------------
# Secrets / images
# ---------------------------------------------------------------------------

def redact_secrets(value: Any) -> Any:
    """Deep-copy ``value`` with API keys / Authorization headers redacted."""
    if isinstance(value, Mapping):
        out = {}
        for key, item in value.items():
            key_str = str(key)
            if _SECRET_KEY_RE.search(key_str):
                out[key_str] = "***"
            else:
                out[key_str] = redact_secrets(item)
        return out
    if isinstance(value, (list, tuple)):
        return [redact_secrets(item) for item in value]
    if isinstance(value, str):
        return _SECRET_VALUE_RE.sub("sk-***", value)
    return value


def image_digest(data: Optional[bytes], mime: str = "image/jpeg") -> dict:
    """Image digest for the default ``store_images=false`` mode (no pixels on disk)."""
    if not data:
        return {"present": False, "bytes": 0, "sha256": None, "mime": mime}
    payload = bytes(data)
    return {
        "present": True,
        "bytes": len(payload),
        "sha256": hashlib.sha256(payload).hexdigest()[:16],
        "mime": mime,
    }


# ---------------------------------------------------------------------------
# Pure builders (importable/testable without a logger)
# ---------------------------------------------------------------------------

def build_meta(
    episode_id: str,
    *,
    mission: Optional[Mapping] = None,
    backend: Optional[Mapping] = None,
    flags: Optional[Mapping] = None,
    environment: Optional[Mapping] = None,
    started_at: Optional[str] = None,
) -> dict:
    """Build a ``meta.json`` dict matching ``youlong/README.md`` §3.1."""
    return {
        "schema_version": SCHEMA_VERSION,
        "episode_id": str(episode_id),
        "started_at": started_at or rt.iso_now(),
        "ended_at": None,
        "mission": dict(mission or {}),
        "backend": dict(backend or {}),
        "flags": dict(flags or {}),
        "environment": dict(environment or {}),
        "result": {"status": "running", "summary": ""},
        "stats": {},
    }


def _percentile(values: list, fraction: float) -> Optional[float]:
    """Nearest-rank percentile (deterministic; no numpy dependency)."""
    if not values:
        return None
    ordered = sorted(float(v) for v in values)
    index = max(0, min(len(ordered) - 1,
                       int(round(fraction * len(ordered) + 0.5)) - 1))
    return round(ordered[index], 1)


def _number(value: Any) -> Optional[float]:
    if value is None or isinstance(value, bool):
        return None
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if number == number and abs(number) != float("inf") else None


def _decision_skill(record: Mapping) -> Optional[str]:
    parsed = record.get("parsed_action")
    if isinstance(parsed, Mapping):
        if parsed.get("skill"):
            return str(parsed["skill"])
        if parsed.get("final") is not None:
            return "finish"
    if record.get("final") is not None:
        return "finish"
    kind = record.get("kind")
    if kind == "final":
        return "finish"
    if kind == "safe_hold":
        return "safe_hold"
    if kind == "action" and record.get("skill"):
        return str(record["skill"])
    return None


def _final_status(record: Mapping) -> Optional[str]:
    parsed = record.get("parsed_action")
    if isinstance(parsed, Mapping) and isinstance(parsed.get("final"), Mapping):
        return str(parsed["final"].get("status") or "")
    if isinstance(record.get("final"), Mapping):
        return str(record["final"].get("status") or "")
    return None


def _pose_of(record: Mapping) -> Optional[tuple]:
    digest = record.get("observation_digest")
    if not isinstance(digest, Mapping):
        return None
    pose = digest.get("pose")
    if isinstance(pose, (list, tuple)) and len(pose) >= 2:
        try:
            return float(pose[0]), float(pose[1])
        except (TypeError, ValueError):
            return None
    return None


def _origin_of(record: Mapping) -> Optional[tuple]:
    """Odom-origin marker of a record (None when the digest predates it)."""
    digest = record.get("observation_digest")
    if not isinstance(digest, Mapping):
        return None
    origin = digest.get("origin")
    if isinstance(origin, (list, tuple)) and len(origin) >= 3:
        try:
            return tuple(float(v) for v in origin[:4])
        except (TypeError, ValueError):
            return None
    return None


def build_summary(records: Iterable[Mapping], episode_id: str = "",
                  *, notes: Optional[list] = None) -> dict:
    """Aggregate ``decisions.jsonl`` records into ``summary.json`` (README §3.3).

    Tolerant of both black-box record shapes: :class:`uv_agent.policy.Decision`
    dumps (``kind``/``skill``) and fully written decision records
    (``parsed_action``/``validation``/``backend``/``skill_result``).
    """
    records = [record for record in records if isinstance(record, Mapping)]
    total = len(records)
    invalid = 0
    latencies = []
    prompt_tokens = completion_tokens = image_tokens = 0
    skill_sequence = []
    task_success = False
    estop_count = rejected = interventions = 0
    distance = 0.0
    previous_pose = None
    previous_origin = None

    for record in records:
        validation = record.get("validation")
        ok: Optional[bool] = None
        if isinstance(validation, Mapping) and "ok" in validation:
            ok = bool(validation.get("ok"))
        elif isinstance(record.get("parsed_action"), Mapping):
            ok = True
        elif record.get("kind") in ("invalid", "safe_hold"):
            ok = False
        if ok is False:
            invalid += 1
            rejected += 1

        # Skill-level safety rejections are not protocol-invalid (the decision
        # itself parsed), but they are still rejected actions for the episode
        # safety counters.
        skill_result = record.get("skill_result")
        if isinstance(skill_result, Mapping) and skill_result.get("success") is False:
            message = str(skill_result.get("message") or "")
            if message.startswith(("rejected:", "safety:")):
                rejected += 1

        skill = _decision_skill(record)
        if skill:
            skill_sequence.append(skill)
        elif ok is False:
            skill_sequence.append("invalid")

        status = _final_status(record)
        if status is not None:
            task_success = status == "success"

        backend = record.get("backend")
        if isinstance(backend, Mapping):
            latency = _number(backend.get("latency_ms"))
            if latency is not None:
                latencies.append(latency)
            usage = backend.get("usage") if isinstance(backend.get("usage"), Mapping) else backend
            for key in ("prompt_tokens",):
                value = _number(usage.get(key)) if isinstance(usage, Mapping) else None
                if value is not None:
                    prompt_tokens += int(value)
            for key in ("completion_tokens",):
                value = _number(usage.get(key)) if isinstance(usage, Mapping) else None
                if value is not None:
                    completion_tokens += int(value)
            value = _number(usage.get("image_tokens")) if isinstance(usage, Mapping) else None
            if value is not None:
                image_tokens += int(value)

        safety = record.get("safety")
        if isinstance(safety, Mapping) and safety.get("estop"):
            estop_count += 1
        if record.get("intervention") or record.get("intervened"):
            interventions += 1

        pose = _pose_of(record)
        if pose is not None:
            origin = _origin_of(record)
            # START rewrites the odom origin: the first pose after it can jump
            # by the map coordinates of the origin.  Do not count a changed
            # origin as "travelled".
            same_frame = (previous_pose is not None
                          and (origin is None or previous_origin is None
                               or origin == previous_origin))
            if same_frame:
                distance += ((pose[0] - previous_pose[0]) ** 2
                             + (pose[1] - previous_pose[1]) ** 2) ** 0.5
            previous_pose = pose
            previous_origin = origin

    metrics = {
        "decisions": total,
        "invalid_json_rate": round(invalid / total, 4) if total else 0.0,
        "tool_call_valid_rate": round(1.0 - invalid / total, 4) if total else 0.0,
        "latency_p50_ms": _percentile(latencies, 0.50),
        "latency_p95_ms": _percentile(latencies, 0.95),
        "prompt_tokens": prompt_tokens,
        "completion_tokens": completion_tokens,
        "distance_travelled_m": round(distance, 3),
    }
    if image_tokens:
        metrics["image_tokens"] = image_tokens
    return {
        "schema_version": SCHEMA_VERSION,
        "episode_id": str(episode_id or ""),
        "task_success": bool(task_success),
        "skill_sequence": skill_sequence,
        "metrics": metrics,
        "safety": {
            "estop_count": estop_count,
            "rejected_actions": rejected,
            "interventions": interventions,
        },
        "notes": list(notes or []),
    }


def build_stats(records: Iterable[Mapping]) -> dict:
    """``meta.json.stats`` block derived from the decisions (README §3.1)."""
    records = [record for record in records if isinstance(record, Mapping)]
    summary = build_summary(records)
    metrics = summary["metrics"]
    skills = summary["skill_sequence"]
    return {
        "decisions": metrics["decisions"],
        "skill_calls": sum(1 for skill in skills if skill not in
                           ("finish", "invalid", "safe_hold")),
        "invalid_actions": int(round(metrics["invalid_json_rate"]
                                     * metrics["decisions"])),
        "estop_count": summary["safety"]["estop_count"],
        "interventions": summary["safety"]["interventions"],
        "duration_s": None,
    }


# ---------------------------------------------------------------------------
# Logger
# ---------------------------------------------------------------------------

class EpisodeLogger:
    """Append-only writer for one ``youlong/episodes/<id>/`` directory.

    ``root`` is the ``youlong`` data root (``<root>/episodes/<episode_id>`` is
    created); for convenience, passing an existing episode directory directly
    (its name matches the episode-id pattern) uses it as-is.
    """

    def __init__(
        self,
        root: Union[str, Path],
        episode_id: Optional[str] = None,
        *,
        store_images: bool = False,
        debug_llm_raw: bool = False,
        mission_slug: str = "",
    ):
        self.store_images = bool(store_images)
        self.debug_llm_raw = bool(debug_llm_raw)
        self._meta: dict = {}
        self.last_error = ""
        root_path = Path(root).expanduser() if root else rt.resolve_data_root()

        try:
            if episode_id is None and _is_episode_dir(root_path):
                self._episode_dir = root_path
                self._episode_dir.mkdir(parents=True, exist_ok=True)
            else:
                rt.ensure_layout(root_path)
                self._episode_dir = rt.new_episode_dir(
                    root_path, episode_id=episode_id, mission_slug=mission_slug)
        except (OSError, ValueError) as exc:
            # Degraded logging-only mode: keep a path for diagnostics, never raise.
            self._episode_dir = root_path / rt.EPISODES_DIRNAME / (
                str(episode_id or "degraded"))
            self.last_error = f"{type(exc).__name__}: {exc}"
            log.error("episode directory unavailable (%s); degraded logging",
                      self.last_error)

        self.writable = rt.probe_writable(self._episode_dir)
        self.degraded = not self.writable
        if self.degraded:
            self.last_error = self.last_error or "episode directory not writable"
            log.error("episode %s is not writable; logging disabled",
                      self._episode_dir)
        self._seq = self._next_sequence()

    # -- paths ---------------------------------------------------------------
    @property
    def root(self) -> Path:
        return self._episode_dir

    @property
    def path(self) -> Path:
        """Episode directory (frozen API)."""
        return self._episode_dir

    @property
    def episode_id(self) -> str:
        return self._episode_dir.name

    @property
    def meta_path(self) -> Path:
        return self._episode_dir / "meta.json"

    @property
    def decisions_path(self) -> Path:
        return self._episode_dir / "decisions.jsonl"

    @property
    def summary_path(self) -> Path:
        return self._episode_dir / "summary.json"

    @property
    def images_dir(self) -> Path:
        return self._episode_dir / "images"

    @property
    def seq(self) -> int:
        return self._seq

    def _next_sequence(self) -> int:
        records = rt.read_jsonl(self.decisions_path)
        next_seq = len(records)
        for record in records:
            value = record.get("seq") if isinstance(record, Mapping) else None
            if isinstance(value, int) and value >= next_seq:
                next_seq = value + 1
        return next_seq

    # -- meta ----------------------------------------------------------------
    def write_meta(self, meta: Mapping) -> bool:
        """Write/replace ``meta.json``: fill schema defaults, atomic write."""
        data = dict(meta) if isinstance(meta, Mapping) else {}
        for key, default in _META_DEFAULTS.items():
            data.setdefault(key, json.loads(json.dumps(default)))
        data.setdefault("episode_id", self.episode_id)
        if not data.get("started_at"):
            data["started_at"] = rt.iso_now()
        self._meta = data
        return self._write_json(self.meta_path, data)

    def update_meta(self, **changes) -> Optional[dict]:
        """Merge ``changes`` into the existing ``meta.json`` and write it back."""
        data = self._meta or rt.read_json(self.meta_path) or {}
        data.update(changes)
        for key, default in _META_DEFAULTS.items():
            data.setdefault(key, json.loads(json.dumps(default)))
        self._meta = data
        return data if self._write_json(self.meta_path, data) else None

    def read_meta(self) -> Optional[dict]:
        return rt.read_json(self.meta_path)

    # -- decisions -----------------------------------------------------------
    def log_decision(self, record: Mapping) -> bool:
        """Append one decision line; auto-fills ``seq``/``ts`` when missing."""
        data = dict(record) if isinstance(record, Mapping) else {}
        if "seq" not in data or not isinstance(data.get("seq"), int):
            data["seq"] = self._seq
        if not data.get("ts"):
            data["ts"] = rt.iso_now()
        ok = rt.append_jsonl(self.decisions_path, data)
        if ok:
            self._seq = max(self._seq + 1, int(data["seq"]) + 1)
        return ok

    def read_decisions(self) -> list:
        return rt.read_jsonl(self.decisions_path)

    # -- summary -------------------------------------------------------------
    def write_summary(self, summary: Mapping) -> bool:
        """Write ``summary.json`` with schema defaults filled in."""
        data = dict(summary) if isinstance(summary, Mapping) else {}
        for key, default in _SUMMARY_DEFAULTS.items():
            data.setdefault(key, json.loads(json.dumps(default)))
        data.setdefault("episode_id", self.episode_id)
        return self._write_json(self.summary_path, data)

    def build_summary(self, *, notes: Optional[list] = None) -> dict:
        return build_summary(self.read_decisions(), self.episode_id, notes=notes)

    def write_summary_from_decisions(self, extra: Optional[Mapping] = None,
                                     *, notes: Optional[list] = None) -> Optional[dict]:
        summary = self.build_summary(notes=notes)
        if extra:
            summary.update(extra)
        return summary if self.write_summary(summary) else None

    def finalize(self, *, result: Optional[Mapping] = None,
                 stats: Optional[Mapping] = None,
                 notes: Optional[list] = None) -> Optional[dict]:
        """Close an episode: update ``meta.json`` (ended_at/result/stats) + ``summary.json``."""
        records = self.read_decisions()
        summary = build_summary(records, self.episode_id, notes=notes)
        computed_stats = build_stats(records)
        meta = self.read_meta() or dict(self._meta) or {}
        meta.setdefault("schema_version", SCHEMA_VERSION)
        meta.setdefault("episode_id", self.episode_id)
        meta["ended_at"] = rt.iso_now()
        meta["result"] = dict(result) if isinstance(result, Mapping) else {
            "status": "success" if summary["task_success"] else "failure",
            "summary": "",
        }
        final_stats = dict(computed_stats)
        if isinstance(stats, Mapping):
            final_stats.update(stats)
        meta["stats"] = final_stats
        self._meta = meta
        ok_meta = self._write_json(self.meta_path, meta)
        ok_summary = self.write_summary(summary)
        return summary if (ok_meta or ok_summary) else None

    # -- images / raw LLM ----------------------------------------------------
    def save_image(self, seq: int, camera: str, data: Optional[bytes],
                   mime: str = "image/jpeg") -> Optional[str]:
        """Persist one sampled frame iff ``store_images``; return relative path.

        ``store_images=false`` (default) writes nothing and returns ``None``; use
        :func:`image_digest` to record existence/size/hash instead (README §4).
        """
        if not self.store_images or not data:
            return None
        extension = "png" if mime.endswith("png") else "jpg"
        relative = f"images/{int(seq):05d}_{_safe_filename(camera)}.{extension}"
        if not rt.atomic_write_bytes(self._episode_dir / relative, bytes(data)):
            return None
        return relative

    def append_llm_raw(self, request: Any, response: Any) -> bool:
        """Append a redacted raw request/response line when ``debug_llm_raw``."""
        if not self.debug_llm_raw:
            return False
        record = {
            "ts": rt.iso_now(),
            "request": redact_secrets(request),
            "response": redact_secrets(response),
        }
        return rt.append_jsonl(self._episode_dir / "llm_raw.jsonl", record)

    def close(self) -> None:  # pragma: no cover - symmetry / future buffers
        pass

    # -- internals -----------------------------------------------------------
    def _write_json(self, path: Path, data: Any) -> bool:
        if self.degraded:
            self.last_error = self.last_error or "episode directory not writable"
            return False
        ok = rt.atomic_write_json(path, data)
        if not ok:
            self.last_error = f"write failed: {path}"
        return ok


def _safe_filename(value: Any) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9_.\-]+", "-", str(value or "camera")).strip("-.")
    return cleaned[:60] or "camera"
