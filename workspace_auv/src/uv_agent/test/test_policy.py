"""Unit tests for :mod:`uv_agent.policy` (single-step decision + retry policy)."""

from __future__ import annotations

import json

import pytest

from uv_agent.backend import ChatResult, MockBackend
from uv_agent.policy import (
    Decision,
    PolicyConfig,
    decide,
    decision_to_record,
    safe_hold,
)
from uv_agent.prompts import (
    DEFAULT_SKILL_CATALOG,
    RESPONSE_FORMAT_JSON_SCHEMA,
)

OBS = {
    "t": 1712345678.0,
    "mission": {"id": "run1", "step": 1, "goal": "过门", "plan": []},
    "pose": {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0, "valid": True,
             "stamp_age_s": 0.1},
    "safety": {"estop": False, "actuation_enabled": True, "limits": {}},
}

HOLD = '{"thought": "保持", "skill": "hold", "params": {}}'
MOVE = ('{"thought": "前往 (1,0)", "skill": "move_to_point", '
        '"params": {"x": 1.0, "y": 0.0}}')
FINAL_OK = ('{"thought": "完成", "final": {"status": "success", '
            '"report": "done"}}')
BAD_JSON = "I think we should move forward"


def ok(text, latency_ms=10.0, usage=None):
    return ChatResult(ok=True, text=text, backend="stub", model="stub-model",
                      latency_ms=latency_ms,
                      usage=usage or {"prompt_tokens": 5,
                                      "completion_tokens": 2})


def fail(error="boom", latency_ms=3.0):
    return ChatResult(ok=False, backend="stub", error=error,
                      latency_ms=latency_ms)


class StubBackend:
    kind = "stub"

    def __init__(self, results):
        self.results = list(results)
        self.calls = []

    def chat(self, messages, tools=None, response_format=None):
        self.calls.append({"messages": messages, "tools": tools,
                           "response_format": response_format})
        item = self.results.pop(0)
        if isinstance(item, Exception):
            raise item
        return item


# ---------------------------------------------------------------------------
# Valid decisions
# ---------------------------------------------------------------------------

def test_decide_action():
    backend = StubBackend([ok(HOLD, usage={"prompt_tokens": 7,
                                           "completion_tokens": 3})])
    decision = decide(backend, OBS, DEFAULT_SKILL_CATALOG)
    assert decision.kind == "action"
    assert decision.skill == "hold"
    assert decision.params == {}
    assert decision.thought == "保持"
    assert decision.attempts == 1
    assert decision.latency_ms == 10.0
    assert decision.usage["prompt_tokens"] == 7
    assert decision.ok is True
    assert len(backend.calls) == 1
    assert backend.calls[0]["tools"] is None
    assert backend.calls[0]["response_format"] is None


def test_decide_final():
    backend = StubBackend([ok(FINAL_OK)])
    decision = decide(backend, OBS, DEFAULT_SKILL_CATALOG)
    assert decision.kind == "final"
    assert decision.status == "success"
    assert decision.report == "done"
    assert decision.ok is True
    assert decision.to_dict() == {
        "kind": "final", "final": {"status": "success", "report": "done"},
        "thought": "完成"}


def test_decide_action_with_params():
    backend = StubBackend([ok(MOVE)])
    decision = decide(backend, OBS, DEFAULT_SKILL_CATALOG)
    assert decision.skill == "move_to_point"
    assert decision.params == {"x": 1.0, "y": 0.0}
    assert decision.to_dict() == {
        "kind": "action", "skill": "move_to_point",
        "params": {"x": 1.0, "y": 0.0}, "thought": "前往 (1,0)"}


def test_decide_uses_default_catalog_when_none():
    backend = StubBackend([ok(HOLD)])
    decision = decide(backend, OBS, None)
    assert decision.kind == "action"
    system_text = backend.calls[0]["messages"][0]["content"]
    assert "- hold" in system_text


# ---------------------------------------------------------------------------
# Parse retry (1 extra attempt) -> SAFE_HOLD
# ---------------------------------------------------------------------------

def test_invalid_output_retried_once_then_action():
    backend = StubBackend([ok(BAD_JSON), ok(HOLD)])
    decision = decide(backend, OBS, DEFAULT_SKILL_CATALOG)
    assert decision.kind == "action"
    assert decision.attempts == 2
    assert len(backend.calls) == 2
    retry_messages = backend.calls[1]["messages"]
    assert len(retry_messages) > len(backend.calls[0]["messages"])
    assert "INVALID previous output" in retry_messages[-1]["content"]
    assert "no balanced JSON object" in retry_messages[-1]["content"]
    # the invalid raw output is shown back to the model
    assert retry_messages[-2]["role"] == "assistant"


def test_invalid_output_twice_returns_safe_hold():
    backend = StubBackend([ok(BAD_JSON), ok("still not json")])
    decision = decide(backend, OBS, DEFAULT_SKILL_CATALOG)
    assert decision.kind == "safe_hold"
    assert decision.skill == "hold"
    assert decision.params == {}
    assert decision.reason.startswith("invalid_output:")
    assert decision.attempts == 2
    assert len(backend.calls) == 2


def test_unknown_skill_twice_returns_safe_hold():
    unknown = '{"thought": "t", "skill": "launch_torpedo", "params": {}}'
    backend = StubBackend([ok(unknown), ok(unknown)])
    decision = decide(backend, OBS, DEFAULT_SKILL_CATALOG)
    assert decision.kind == "safe_hold"
    assert "unknown skill" in decision.reason


def test_no_retries_config():
    backend = StubBackend([ok(BAD_JSON), ok(HOLD)])
    decision = decide(backend, OBS, DEFAULT_SKILL_CATALOG,
                      config=PolicyConfig(max_parse_retries=0))
    assert decision.kind == "safe_hold"
    assert len(backend.calls) == 1
    assert backend.results  # the second response was never consumed


# ---------------------------------------------------------------------------
# Backend failures -> SAFE_HOLD
# ---------------------------------------------------------------------------

def test_backend_error_retried_once_then_action():
    backend = StubBackend([fail("timeout"), ok(HOLD)])
    decision = decide(backend, OBS, DEFAULT_SKILL_CATALOG)
    assert decision.kind == "action"
    assert decision.attempts == 2
    assert "Backend request failed" in backend.calls[1]["messages"][-1]["content"]


def test_backend_error_twice_returns_safe_hold():
    backend = StubBackend([fail("timeout"), fail("server down")])
    decision = decide(backend, OBS, DEFAULT_SKILL_CATALOG)
    assert decision.kind == "safe_hold"
    assert decision.reason.startswith("backend_error:")
    assert "server down" in decision.reason
    assert decision.ok is False


def test_backend_exception_is_handled():
    backend = StubBackend([RuntimeError("kaboom"), RuntimeError("kaboom again")])
    decision = decide(backend, OBS, DEFAULT_SKILL_CATALOG)
    assert decision.kind == "safe_hold"
    assert "RuntimeError" in decision.reason


def test_duck_typed_backend_result():
    class Duck:
        kind = "duck"

        def __init__(self):
            self.responses = ["nope", HOLD]

        def chat(self, messages, tools=None, response_format=None):
            text = self.responses.pop(0)
            return type("R", (), {"ok": True, "text": text,
                                  "backend": "duck", "model": "m",
                                  "latency_ms": 1.0, "usage": {}})()

    decision = decide(Duck(), OBS, DEFAULT_SKILL_CATALOG)
    assert decision.kind == "action"
    assert decision.skill == "hold"


# ---------------------------------------------------------------------------
# Prompt wiring: history / images / structured output
# ---------------------------------------------------------------------------

def test_history_rendered_in_prompt():
    backend = StubBackend([ok(HOLD)])
    history = [
        {"parsed_action": {"skill": "start"}, "skill_result": {"success": True}},
        {"parsed_action": {"skill": "move_to_point"},
         "skill_result": {"success": False, "message": "timeout"}},
    ]
    decide(backend, OBS, DEFAULT_SKILL_CATALOG, history=history)
    user_text = backend.calls[0]["messages"][1]["content"]
    assert "Recent execution history" in user_text
    assert "move_to_point" in user_text
    assert "timeout" in user_text


def test_images_from_observation_extension_key(tiny_jpeg):
    backend = StubBackend([ok(HOLD)])
    obs = dict(OBS, _images=[tiny_jpeg])
    decide(backend, obs, DEFAULT_SKILL_CATALOG)
    content = backend.calls[0]["messages"][1]["content"]
    assert isinstance(content, list)
    image_parts = [part for part in content if part["type"] == "image_url"]
    assert len(image_parts) == 1
    assert image_parts[0]["image_url"]["url"].startswith("data:image/jpeg;base64,")


def test_images_keyword_overrides_observation(tiny_jpeg):
    backend = StubBackend([ok(HOLD)])
    decide(backend, OBS, DEFAULT_SKILL_CATALOG, images=[tiny_jpeg])
    content = backend.calls[0]["messages"][1]["content"]
    assert any(part["type"] == "image_url" for part in content)


def test_structured_output_json_schema_is_forwarded():
    backend = StubBackend([ok(HOLD)])
    config = PolicyConfig(structured_output="json_schema")
    decide(backend, OBS, DEFAULT_SKILL_CATALOG, config=config)
    assert backend.calls[0]["response_format"] == RESPONSE_FORMAT_JSON_SCHEMA


# ---------------------------------------------------------------------------
# End-to-end with the deterministic MockBackend
# ---------------------------------------------------------------------------

def test_decide_with_mock_backend_script():
    backend = MockBackend(script=[{"thought": "t", "skill": "hold",
                                   "params": {}}])
    first = decide(backend, OBS, DEFAULT_SKILL_CATALOG)
    second = decide(backend, OBS, DEFAULT_SKILL_CATALOG)
    assert first.kind == "action" and first.skill == "hold"
    assert second.kind == "final" and second.status == "success"
    assert len(backend.calls) == 2


# ---------------------------------------------------------------------------
# Decision helpers / record serialization
# ---------------------------------------------------------------------------

def test_safe_hold_helper():
    decision = safe_hold("because")
    assert isinstance(decision, Decision)
    assert decision.kind == "safe_hold"
    assert decision.skill == "hold"
    assert decision.params == {}
    assert decision.reason == "because"
    assert decision.ok is False


def test_decision_to_record_action():
    decision = Decision(kind="action", skill="move_to_point",
                        params={"x": 1.0}, thought="前往",
                        raw_text=MOVE, attempts=1, latency_ms=12.34,
                        backend="online", model="deepseek",
                        usage={"prompt_tokens": 100, "completion_tokens": 8,
                               "image_tokens": 256})
    record = decision_to_record(
        decision, seq=7, mission_step=2,
        observation_digest={"pose": [0, 0, 0, 0], "objects": 0},
        skill_call={"goal_id": "abc", "timeout_s": 18.0})
    assert record["seq"] == 7
    assert record["mission_step"] == 2
    assert record["parsed_action"] == {"skill": "move_to_point",
                                       "params": {"x": 1.0}}
    assert record["validation"] == {"ok": True, "reason": ""}
    assert record["llm_output"] == MOVE
    assert record["backend"]["latency_ms"] == 12.3
    assert record["backend"]["prompt_tokens"] == 100
    assert record["backend"]["image_tokens"] == 256
    assert record["observation_digest"]["objects"] == 0
    json.dumps(record)


def test_decision_to_record_final_and_safe_hold():
    final = Decision(kind="final", status="failure", report="no",
                     thought="结束", backend="mock", attempts=1)
    record = decision_to_record(final)
    assert record["parsed_action"] == {"final": {"status": "failure",
                                                 "report": "no"}}
    assert record["validation"]["ok"] is True

    held = safe_hold("invalid_output: x")
    record = decision_to_record(held)
    assert record["validation"]["ok"] is False
    assert record["parsed_action"] == {"skill": "hold", "params": {}}
    assert record["validation"]["reason"] == "invalid_output: x"


def test_policy_config_from_mapping():
    cfg = PolicyConfig.from_mapping({"max_parse_retries": 0,
                                     "structured_output": "json_object",
                                     "retry_backoff_s": 0.0})
    assert cfg.max_parse_retries == 0
    assert cfg.structured_output == "json_object"
    assert PolicyConfig.from_mapping(None).max_parse_retries == 1
