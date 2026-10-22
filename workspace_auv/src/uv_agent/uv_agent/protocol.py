"""Strict parser/validator for the Agent LLM decision protocol (pure Python).

The model is only allowed to emit exactly one of two JSON shapes
(``docs/agent/auv_agent_plan.md`` §5.3)::

    {"thought": "≤40 字理由", "skill": "move_to_point", "params": {...}}
    {"thought": "已完成", "final": {"status": "success", "report": "..."}}

:func:`parse_llm_output` extracts the first balanced JSON object from the raw
text (tolerating code fences and surrounding prose) and validates it as a
tagged union.  Anything malformed is returned as :class:`Invalid` with a
machine-readable ``reason`` — callers must **never** execute an invalid action.

Parameter *range* validation is deliberately left to the skill registry
(``uv_agent.skills``): this module only enforces JSON/structure/whitelist, which
is exactly the split frozen in ``docs/agent/mvp_interfaces.md`` §5.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from typing import Any, Iterable, Mapping, Optional, Union

__all__ = [
    "Action",
    "Final",
    "Invalid",
    "ParseResult",
    "FINAL_STATUSES",
    "ALLOWED_TOP_LEVEL_FIELDS",
    "extract_json",
    "parse_llm_output",
    "catalog_skill_names",
    "is_action",
    "is_final",
    "is_invalid",
]

FINAL_STATUSES = ("success", "failure")
ALLOWED_TOP_LEVEL_FIELDS = frozenset({"thought", "skill", "params", "final", "perception"})
ALLOWED_FINAL_FIELDS = frozenset({"status", "report"})

#: Error categories carried by :class:`Invalid` (stable strings for logging).
CATEGORY_JSON = "json"
CATEGORY_SCHEMA = "schema"
CATEGORY_WHITELIST = "whitelist"

_RAW_LIMIT = 4000


@dataclass(frozen=True)
class Action:
    """A validated skill call."""

    thought: str
    skill: str
    params: dict
    perception: dict = field(default_factory=dict)

    def to_dict(self) -> dict:
        return {"skill": self.skill, "params": dict(self.params)}


@dataclass(frozen=True)
class Final:
    """A validated mission-finished message."""

    thought: str
    status: str
    report: str = ""

    def to_dict(self) -> dict:
        return {"final": {"status": self.status, "report": self.report}}


@dataclass(frozen=True)
class Invalid:
    """A rejected model output.  ``reason`` is safe to feed into a retry prompt."""

    reason: str
    category: str = CATEGORY_SCHEMA
    raw: str = field(default="")
    json_text: str = field(default="")

    def to_dict(self) -> dict:
        return {"invalid": self.reason, "category": self.category}


ParseResult = Union[Action, Final, Invalid]


# ---------------------------------------------------------------------------
# JSON extraction
# ---------------------------------------------------------------------------

def extract_json(text: Any) -> Optional[str]:
    """Return the first *balanced* JSON object substring of ``text``.

    Tolerates markdown code fences and arbitrary leading/trailing prose because
    we simply scan for the first ``{`` and balance braces while respecting
    strings/escapes.  Returns ``None`` if no balanced object exists.

    Only the first balanced object is returned: a model that emits
    ``{bad json} then {...}`` will fail parsing (strict protocol), which is
    intentional — the caller retries with an error hint.
    """
    if not isinstance(text, str) or not text:
        return None
    start = text.find("{")
    if start < 0:
        return None
    depth = 0
    in_string = False
    escaped = False
    for index in range(start, len(text)):
        char = text[index]
        if in_string:
            if escaped:
                escaped = False
            elif char == "\\":
                escaped = True
            elif char == '"':
                in_string = False
            continue
        if char == '"':
            in_string = True
        elif char == "{":
            depth += 1
        elif char == "}":
            depth -= 1
            if depth == 0:
                return text[start:index + 1]
    return None


# ---------------------------------------------------------------------------
# Catalog helpers
# ---------------------------------------------------------------------------

def catalog_skill_names(skill_catalog: Any) -> set:
    """Extract the set of allowed skill names from a catalog.

    Accepted catalog shapes:

    * ``{"skill_name": spec, ...}`` (dict, keys are names)
    * ``[{"name": "skill_name", ...}, ...]`` (the ``skills.build_catalog()`` shape)
    * ``["skill_name", ...]``
    * any iterable of the above item shapes
    """
    names: set = set()
    if skill_catalog is None:
        return names
    if isinstance(skill_catalog, Mapping):
        for key, value in skill_catalog.items():
            if isinstance(value, str) and not isinstance(key, str):
                names.add(value)
            else:
                names.add(str(key))
        return names
    if isinstance(skill_catalog, str):
        return {skill_catalog}
    try:
        items = list(skill_catalog)
    except TypeError:
        return names
    for item in items:
        if isinstance(item, str):
            names.add(item)
        elif isinstance(item, Mapping):
            name = item.get("name") or item.get("skill")
            if isinstance(name, str) and name:
                names.add(name)
        else:
            name = getattr(item, "name", None)
            if isinstance(name, str) and name:
                names.add(name)
    return names


def is_action(result: Any) -> bool:
    return isinstance(result, Action)


def is_final(result: Any) -> bool:
    return isinstance(result, Final)


def is_invalid(result: Any) -> bool:
    return isinstance(result, Invalid)


# ---------------------------------------------------------------------------
# Parsing / validation
# ---------------------------------------------------------------------------

def _invalid(reason: str, category: str, raw: str, json_text: str = "") -> Invalid:
    return Invalid(reason=reason, category=category,
                   raw=(raw or "")[:_RAW_LIMIT], json_text=(json_text or "")[:_RAW_LIMIT])


def _check_thought(obj: dict, raw: str, json_text: str) -> Union[str, Invalid]:
    if "thought" not in obj:
        return _invalid("missing required field: thought", CATEGORY_SCHEMA,
                        raw, json_text)
    thought = obj["thought"]
    if not isinstance(thought, str):
        return _invalid("thought must be a string", CATEGORY_SCHEMA,
                        raw, json_text)
    if not thought.strip():
        return _invalid("thought must not be empty", CATEGORY_SCHEMA,
                        raw, json_text)
    return thought


def parse_llm_output(
    text: Any,
    skill_catalog: Optional[Iterable] = None,
) -> ParseResult:
    """Parse one raw LLM output into :class:`Action` / :class:`Final` / :class:`Invalid`.

    Parameters
    ----------
    text:
        Raw assistant response (may contain prose/code fences around the JSON).
    skill_catalog:
        Whitelist of skill names.  ``None`` disables the whitelist check (used
        only by unit tests / prompt debugging — the policy always passes the
        real catalog).  An empty catalog rejects every skill.
    """
    if not isinstance(text, str):
        return Invalid("output is not text", CATEGORY_JSON, raw=repr(text)[:_RAW_LIMIT])
    raw = text.strip()
    if not raw:
        return _invalid("empty output", CATEGORY_JSON, raw)

    json_text = extract_json(raw)
    if json_text is None:
        return _invalid("no balanced JSON object found", CATEGORY_JSON, raw)

    try:
        obj = json.loads(json_text)
    except (json.JSONDecodeError, ValueError) as exc:
        return _invalid(f"invalid JSON: {exc}", CATEGORY_JSON, raw, json_text)

    if not isinstance(obj, dict):
        return _invalid("top-level JSON must be an object", CATEGORY_SCHEMA, raw, json_text)

    unknown = set(obj) - ALLOWED_TOP_LEVEL_FIELDS
    if unknown:
        return _invalid(f"unknown field(s): {sorted(unknown)}", CATEGORY_SCHEMA,
                        raw, json_text)

    thought = _check_thought(obj, raw, json_text)
    if isinstance(thought, Invalid):
        return thought

    has_skill = "skill" in obj
    has_final = "final" in obj
    if has_skill and has_final:
        return _invalid("must not contain both 'skill' and 'final'",
                        CATEGORY_SCHEMA, raw, json_text)
    if not has_skill and not has_final:
        return _invalid("missing 'skill' or 'final'", CATEGORY_SCHEMA, raw, json_text)

    if has_final:
        return _parse_final(obj, thought, raw, json_text)
    return _parse_action(obj, thought, skill_catalog, raw, json_text)


def _parse_action(
    obj: dict,
    thought: str,
    skill_catalog: Optional[Iterable],
    raw: str,
    json_text: str,
) -> ParseResult:
    skill = obj["skill"]
    if not isinstance(skill, str) or not skill.strip():
        return _invalid("skill must be a non-empty string", CATEGORY_SCHEMA, raw, json_text)
    skill = skill.strip()

    if skill_catalog is not None:
        allowed = catalog_skill_names(skill_catalog)
        if skill not in allowed:
            return _invalid(f"unknown skill: {skill!r}", CATEGORY_WHITELIST,
                            raw, json_text)

    if "params" not in obj:
        return _invalid("missing required field: params", CATEGORY_SCHEMA, raw, json_text)
    params = obj["params"]
    if not isinstance(params, dict):
        return _invalid("params must be a JSON object", CATEGORY_SCHEMA, raw, json_text)
    # Reject non-string keys (JSON can't produce them, but a caller may pass a
    # hand-built dict; keys must stay serializable for decisions.jsonl).
    if any(not isinstance(key, str) for key in params):
        return _invalid("params keys must be strings", CATEGORY_SCHEMA, raw, json_text)

    if not isinstance(obj.get("perception", {}), dict):
        return _invalid("perception must be a JSON object", CATEGORY_SCHEMA, raw, json_text)
    return Action(thought=thought, skill=skill, params=dict(params),
                  perception=dict(obj.get("perception", {})))


def _parse_final(obj: dict, thought: str, raw: str, json_text: str) -> ParseResult:
    final = obj["final"]
    if not isinstance(final, dict):
        return _invalid("final must be a JSON object", CATEGORY_SCHEMA, raw, json_text)
    unknown = set(final) - ALLOWED_FINAL_FIELDS
    if unknown:
        return _invalid(f"unknown final field(s): {sorted(unknown)}",
                        CATEGORY_SCHEMA, raw, json_text)
    status = final.get("status")
    if not isinstance(status, str) or status not in FINAL_STATUSES:
        return _invalid(
            f"final.status must be one of {list(FINAL_STATUSES)}, got {status!r}",
            CATEGORY_SCHEMA, raw, json_text)
    report = final.get("report", "")
    if report is None:
        report = ""
    if not isinstance(report, str):
        return _invalid("final.report must be a string", CATEGORY_SCHEMA, raw, json_text)
    return Final(thought=thought, status=status, report=report)
