"""Single-step decision policy for the YouLong AUV agent (pure logic, mockable).

One decision round is:

    observation -> prompt -> backend.chat -> strict parse/validate -> Decision

Failure policy (plan §5.3, frozen MVP interface):

* invalid JSON / schema / whitelist → retry **once** with an error hint;
* backend error/timeout → retry **once**;
* still failing → ``Decision(kind="safe_hold")`` (``hold`` — never send motion);
* a valid ``final`` is propagated as ``Decision(kind="final")``.

No ROS, no real backend: the backend is injected, so tests use a scripted stub
and the key-less E2E uses :class:`uv_agent.backend.MockBackend`.
"""

from __future__ import annotations

import logging
import time
from dataclasses import dataclass, field
from typing import Any, Mapping, Optional, Sequence

from . import prompts
from .backend import ChatResult, LLMBackend
from .protocol import Action, Final, Invalid, parse_llm_output

__all__ = [
    "Decision",
    "PolicyConfig",
    "SAFE_HOLD_SKILL",
    "decide",
    "decision_to_record",
    "safe_hold",
]

log = logging.getLogger(__name__)

SAFE_HOLD_SKILL = "hold"

ACTION = "action"
FINAL = "final"
SAFE_HOLD = "safe_hold"

_STRUCTURED_FORMATS = {
    "off": None,
    "none": None,
    "json_object": prompts.RESPONSE_FORMAT_JSON_OBJECT,
    "json_schema": prompts.RESPONSE_FORMAT_JSON_SCHEMA,
}


@dataclass
class PolicyConfig:
    """Decision-loop knobs (all optional; defaults match the frozen plan)."""

    #: Number of *extra* attempts after the first one (plan: retry once).
    max_parse_retries: int = 1
    #: ``"off"`` (default, universal) | ``"json_object"`` | ``"json_schema"``.
    structured_output: str = "off"
    retry_backoff_s: float = 0.0
    max_history: int = 5
    #: Fail fast if the observation is unusable? MVP always asks the LLM; the
    #: prompt/policy layer only guards execution, not decision-making.
    require_skill_catalog: bool = False

    @classmethod
    def from_mapping(cls, mapping: Optional[Mapping[str, Any]]) -> "PolicyConfig":
        cfg = cls()
        if not mapping:
            return cfg
        if mapping.get("max_parse_retries") is not None:
            cfg.max_parse_retries = max(0, int(mapping["max_parse_retries"]))
        if mapping.get("structured_output") is not None:
            cfg.structured_output = str(mapping["structured_output"])
        if mapping.get("retry_backoff_s") is not None:
            cfg.retry_backoff_s = max(0.0, float(mapping["retry_backoff_s"]))
        if mapping.get("max_history") is not None:
            cfg.max_history = max(0, int(mapping["max_history"]))
        if mapping.get("require_skill_catalog") is not None:
            cfg.require_skill_catalog = bool(mapping["require_skill_catalog"])
        return cfg


@dataclass
class Decision:
    """One decision outcome; ``kind`` is ``"action"``/``"final"``/``"safe_hold"``."""

    kind: str
    skill: str = ""
    params: dict = field(default_factory=dict)
    reason: str = ""
    thought: str = ""
    status: str = ""
    report: str = ""
    raw_text: str = ""
    attempts: int = 0
    latency_ms: float = 0.0
    usage: dict = field(default_factory=dict)
    backend: str = ""
    model: str = ""
    perception: dict = field(default_factory=dict)

    @property
    def ok(self) -> bool:
        """True when the decision may be executed / concludes the mission."""
        return self.kind in (ACTION, FINAL)

    def to_dict(self) -> dict:
        out = {"kind": self.kind}
        if self.kind == ACTION:
            out.update({"skill": self.skill, "params": dict(self.params)})
        elif self.kind == FINAL:
            out.update({"final": {"status": self.status, "report": self.report}})
        else:
            out.update({"skill": self.skill or SAFE_HOLD_SKILL,
                        "params": dict(self.params), "reason": self.reason})
        if self.perception:
            out["perception"] = dict(self.perception)
        out["thought"] = self.thought
        return out


def safe_hold(reason: str) -> Decision:
    """Build the canonical SAFE_HOLD decision (``hold``, never motion)."""
    return Decision(kind=SAFE_HOLD, skill=SAFE_HOLD_SKILL, params={},
                    reason=str(reason or "safe hold"))


def _catalog_for(catalog: Any) -> Any:
    return prompts.DEFAULT_SKILL_CATALOG if catalog is None else catalog


def _images_from(observation: Any, images: Any) -> Any:
    if images is not None:
        return images
    if isinstance(observation, Mapping):
        for key in ("_images", "images"):
            value = observation.get(key)
            if isinstance(value, (bytes, bytearray)):
                return [value]
            if isinstance(value, (list, tuple)) and value and all(
                    isinstance(item, (bytes, bytearray, Mapping, str))
                    for item in value):
                return list(value)
            if isinstance(value, Mapping) and any(
                    isinstance(item, (bytes, bytearray)) for item in value.values()):
                return [value[k] for k in value]
    return None


def _response_format(config: PolicyConfig) -> Optional[dict]:
    key = str(config.structured_output or "off").strip().lower()
    if key not in _STRUCTURED_FORMATS:
        key = "off"
    return _STRUCTURED_FORMATS[key]


def _chat(backend: LLMBackend, messages: Sequence[dict],
          response_format: Optional[dict]) -> ChatResult:
    """Call the backend; turn any exception into a failed ChatResult."""
    try:
        result = backend.chat(messages, tools=None, response_format=response_format)
    except Exception as exc:  # noqa: BLE001 - a broken backend must not kill the loop
        return ChatResult(ok=False, backend=getattr(backend, "kind", "unknown"),
                          error=f"{type(exc).__name__}: {exc}")
    if not isinstance(result, ChatResult):  # defensive against duck-typed mocks
        text = getattr(result, "text", None)
        if isinstance(text, str):
            return ChatResult(
                ok=bool(getattr(result, "ok", True)), text=text,
                backend=str(getattr(result, "backend", "")),
                model=str(getattr(result, "model", "")),
                latency_ms=float(getattr(result, "latency_ms", 0.0) or 0.0),
                usage=dict(getattr(result, "usage", {}) or {}))
        return ChatResult(ok=False, backend="unknown",
                          error="backend returned an unsupported result type")
    return result


def decide(
    backend: LLMBackend,
    observation: Mapping[str, Any],
    skill_catalog: Any,
    history: Optional[Sequence[Any]] = None,
    *,
    images: Any = None,
    config: Optional[PolicyConfig] = None,
    extra_system: Optional[str] = None,
) -> Decision:
    """Perform exactly one decision round.

    Parameters
    ----------
    backend:
        Any :class:`uv_agent.backend.LLMBackend` (OpenAI-compatible, MockBackend,
        or a test stub implementing ``chat(messages, tools, response_format)``).
    observation:
        The structured observation dict from
        :func:`uv_agent.observation.build_observation`.
    skill_catalog:
        Whitelist + prompt catalog; ``None`` falls back to
        :data:`uv_agent.prompts.DEFAULT_SKILL_CATALOG`.  The real catalog is
        ``uv_agent.skills.build_catalog()``.
    history:
        Optional recent decisions (dicts/``Decision`` objects) rendered into the
        prompt as short context (not executed).
    images:
        Optional image(s) for the VLM; when omitted, ``observation["_images"]`` /
        ``observation["images"]`` is used if present.

    Returns
    -------
    Decision
        ``kind`` is ``"action"`` (validated skill call), ``"final"`` (mission
        finished), or ``"safe_hold"`` (retry/backend exhausted — hold only).
    """
    cfg = config or PolicyConfig()
    catalog = _catalog_for(skill_catalog)
    if cfg.require_skill_catalog and not catalog:
        return safe_hold("no skill catalog available")

    history_entries = None
    if history and int(cfg.max_history) > 0:
        history_entries = list(history)[-int(cfg.max_history):]
    base_messages = prompts.build_messages(
        observation,
        _images_from(observation, images),
        catalog,
        history=history_entries,
        extra_system=extra_system,
    )
    response_format = _response_format(cfg)
    attempts_allowed = 1 + max(0, int(cfg.max_parse_retries))
    messages = base_messages
    total_latency = 0.0
    last_result = ChatResult(ok=False, error="no attempt made")

    for attempt in range(1, attempts_allowed + 1):
        result = _chat(backend, messages, response_format)
        last_result = result
        total_latency += float(result.latency_ms or 0.0)

        if not result.ok:
            if attempt < attempts_allowed:
                log.warning("LLM backend failure (attempt %d/%d): %s",
                            attempt, attempts_allowed, result.error)
                messages = prompts.build_retry_messages(
                    base_messages, f"Backend request failed ({result.error}); retry the complete decision")
                if cfg.retry_backoff_s > 0:
                    time.sleep(cfg.retry_backoff_s * attempt)
                continue
            return Decision(
                kind=SAFE_HOLD, skill=SAFE_HOLD_SKILL, params={},
                reason=f"backend_error: {result.error}",
                raw_text=result.text or "", attempts=attempt,
                latency_ms=total_latency, backend=result.backend,
                model=result.model, usage=dict(result.usage or {}))

        parsed = parse_llm_output(result.text, catalog)
        if isinstance(parsed, Action) and observation.get('primary_vision'):
            phase = observation.get('mission_guard', {}).get('phase')
            required = 'blue_drum' if phase == 'blue_hover' else 'gate' if phase in ('align','verify') else None
            v = parsed.perception.get(required) if required else None
            if required and (not isinstance(v, dict) or type(v.get('visible')) is not bool
                             or v.get('certainty') not in ('high', 'medium', 'low')
                             or (required=='blue_drum' and v.get('view') not in ('down_left','down_right'))
                             or (required=='blue_drum' and v.get('visible') is True and type(v.get('overhead')) is not bool)):
                parsed = Invalid('Required perception.'+required+
                    ': inspect the attached image; include visible boolean, certainty, view, '
                    'and measured center plus overhead BOOLEAN (blue_drum), or post_centers/opening_clear (gate) '
                    'WITH thought, skill and params in one JSON object. blue_drum is DOWN view only; use visible=false when down is empty even if front sees a drum.')
        if isinstance(parsed, Action):
            return Decision(
                kind=ACTION, skill=parsed.skill, params=dict(parsed.params),
                thought=parsed.thought, perception=parsed.perception, raw_text=result.text,
                attempts=attempt, latency_ms=total_latency,
                backend=result.backend, model=result.model,
                usage=dict(result.usage or {}))
        if isinstance(parsed, Final):
            return Decision(
                kind=FINAL, thought=parsed.thought, status=parsed.status,
                report=parsed.report, raw_text=result.text, attempts=attempt,
                latency_ms=total_latency, backend=result.backend,
                model=result.model, usage=dict(result.usage or {}))
        assert isinstance(parsed, Invalid)  # for type checkers
        if attempt < attempts_allowed:
            log.warning("invalid LLM output (attempt %d/%d): %s",
                        attempt, attempts_allowed, parsed.reason)
            messages = prompts.build_retry_messages(
                base_messages, parsed.reason, result.text)
            if cfg.retry_backoff_s > 0:
                time.sleep(cfg.retry_backoff_s * attempt)
            continue
        return Decision(
            kind=SAFE_HOLD, skill=SAFE_HOLD_SKILL, params={},
            reason=f"invalid_output: {parsed.reason}",
            raw_text=result.text, attempts=attempt, latency_ms=total_latency,
            backend=result.backend, model=result.model,
            usage=dict(result.usage or {}))

    # Defensive: the loop above always returns.
    return Decision(kind=SAFE_HOLD, skill=SAFE_HOLD_SKILL, params={},
                    reason=f"backend_error: {last_result.error}",
                    raw_text=last_result.text or "",
                    latency_ms=total_latency, backend=last_result.backend,
                    model=last_result.model)


def decision_to_record(
    decision: Decision,
    *,
    seq: Optional[int] = None,
    mission_step: Optional[int] = None,
    observation_digest: Optional[Mapping[str, Any]] = None,
    skill_call: Optional[Mapping[str, Any]] = None,
    skill_result: Optional[Mapping[str, Any]] = None,
    extra: Optional[Mapping[str, Any]] = None,
) -> dict:
    """Build a ``decisions.jsonl`` record (README §3.2) from a :class:`Decision`."""
    parsed_action: Optional[dict]
    if decision.kind == ACTION:
        parsed_action = {"skill": decision.skill, "params": dict(decision.params)}
    elif decision.kind == FINAL:
        parsed_action = {"final": {"status": decision.status,
                                   "report": decision.report}}
    else:
        parsed_action = {"skill": decision.skill or SAFE_HOLD_SKILL, "params": {}}
    backend_info = {
        "kind": decision.backend,
        "model": decision.model,
        "latency_ms": round(decision.latency_ms, 1),
        "attempts": decision.attempts,
    }
    usage = decision.usage or {}
    for key in ("prompt_tokens", "completion_tokens", "image_tokens"):
        if isinstance(usage.get(key), (int, float)):
            backend_info[key] = int(usage[key])
    record: dict = {
        "parsed_action": parsed_action,
        "validation": {"ok": decision.ok, "reason": decision.reason},
        "llm_output": decision.raw_text,
        "thought": decision.thought,
        "kind": decision.kind,
        "backend": backend_info,
    }
    if seq is not None:
        record["seq"] = int(seq)
    if mission_step is not None:
        record["mission_step"] = int(mission_step)
    if observation_digest is not None:
        record["observation_digest"] = dict(observation_digest)
    if skill_call is not None:
        record["skill_call"] = dict(skill_call)
    if skill_result is not None:
        record["skill_result"] = dict(skill_result)
    if extra:
        record.update(extra)
    return record
