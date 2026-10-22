"""Unit tests for :mod:`uv_agent.protocol` (strict JSON + tagged-union parsing)."""

from __future__ import annotations

from types import SimpleNamespace

import pytest

from uv_agent.protocol import (
    Action,
    Final,
    Invalid,
    catalog_skill_names,
    extract_json,
    is_action,
    is_final,
    is_invalid,
    parse_llm_output,
)

CATALOG = ["start", "move_to_point", "hold", "get_snapshot"]
GOOD_ACTION = '{"thought": "保持位置", "skill": "hold", "params": {}}'


def parse(text, catalog=CATALOG):
    return parse_llm_output(text, catalog)


# ---------------------------------------------------------------------------
# JSON extraction
# ---------------------------------------------------------------------------

def test_extract_plain_object():
    assert extract_json('{"a": 1}') == '{"a": 1}'


def test_extract_from_code_fence_and_prose():
    text = '好的，决策如下：\n```json\n{"thought": "x", "skill": "hold", "params": {}}\n```\n完毕'
    assert extract_json(text).startswith('{"thought"')
    assert extract_json("prefix {\"x\": {\"y\": 1}} suffix") == '{"x": {"y": 1}}'


def test_extract_respects_strings_and_escapes():
    text = '{"a": "has } and { braces", "b": "escaped \\" quote }"}'
    assert extract_json(text) == text
    assert extract_json('{"path": "C:\\\\tmp"}') == '{"path": "C:\\\\tmp"}'


def test_extract_first_balanced_only():
    text = 'noise {"first": 1} noise {"second": 2}'
    assert extract_json(text) == '{"first": 1}'


def test_extract_returns_none_cases():
    assert extract_json(None) is None
    assert extract_json(123) is None
    assert extract_json("") is None
    assert extract_json("no braces here") is None
    assert extract_json('{"unbalanced": ') is None
    assert extract_json('{"a": "unterminated}') is None


# ---------------------------------------------------------------------------
# Valid actions
# ---------------------------------------------------------------------------

def test_valid_action():
    result = parse(GOOD_ACTION)
    assert result == Action(thought="保持位置", skill="hold", params={})
    assert is_action(result)


def test_valid_action_with_params_and_fence():
    text = '```json\n{"thought": "走 1 米", "skill": "move_to_point", "params": {"x": 1.0, "y": 0.0}}\n```'
    result = parse(text)
    assert isinstance(result, Action)
    assert result.params == {"x": 1.0, "y": 0.0}
    assert result.to_dict() == {"skill": "move_to_point",
                                "params": {"x": 1.0, "y": 0.0}}


def test_catalog_none_disables_whitelist():
    text = '{"thought": "t", "skill": "teleport", "params": {}}'
    result = parse_llm_output(text, None)
    assert isinstance(result, Action)
    assert result.skill == "teleport"


def test_empty_catalog_rejects_everything():
    result = parse(GOOD_ACTION, catalog=[])
    assert isinstance(result, Invalid)
    assert result.category == "whitelist"


# ---------------------------------------------------------------------------
# Invalid outputs
# ---------------------------------------------------------------------------

def test_empty_or_whitespace():
    for text in ("", "   ", None, 42):
        assert isinstance(parse_llm_output(text, CATALOG), Invalid)


def test_no_json():
    result = parse("我觉得应该保持")
    assert isinstance(result, Invalid)
    assert result.category == "json"


def test_malformed_json():
    result = parse('{"thought": "x",} extra {"thought": "t", "skill": "hold", "params": {}}')
    assert isinstance(result, Invalid)
    assert result.category == "json"
    # strict: only the first balanced object is considered
    assert "invalid JSON" in result.reason


def test_unknown_top_level_field():
    text = '{"thought": "t", "skill": "hold", "params": {}, "timeout": 5}'
    result = parse(text)
    assert isinstance(result, Invalid)
    assert result.category == "schema"
    assert "unknown field" in result.reason


def test_missing_thought_and_bad_thought():
    for text in (
        '{"skill": "hold", "params": {}}',
        '{"thought": 5, "skill": "hold", "params": {}}',
        '{"thought": "   ", "skill": "hold", "params": {}}',
    ):
        result = parse(text)
        assert isinstance(result, Invalid)
        assert result.category == "schema"


def test_both_skill_and_final_rejected():
    text = ('{"thought": "t", "skill": "hold", "params": {}, '
            '"final": {"status": "success"}}')
    result = parse(text)
    assert isinstance(result, Invalid)
    assert "both" in result.reason


def test_neither_skill_nor_final():
    result = parse('{"thought": "t"}')
    assert isinstance(result, Invalid)
    assert "missing" in result.reason


def test_unknown_skill():
    result = parse('{"thought": "t", "skill": "launch_torpedo", "params": {}}')
    assert isinstance(result, Invalid)
    assert result.category == "whitelist"
    assert "unknown skill" in result.reason


def test_params_required_and_must_be_dict():
    result = parse('{"thought": "t", "skill": "hold"}')
    assert isinstance(result, Invalid)
    assert "params" in result.reason

    for bad in ([1, 2], "x", 5, None, True):
        text = '{"thought": "t", "skill": "hold", "params": %s}' % __import__("json").dumps(bad)
        result = parse(text)
        assert isinstance(result, Invalid), bad
        assert result.category == "schema"


def test_skill_must_be_non_empty_string():
    for bad in (5, "", "   ", None, ["hold"]):
        import json

        text = json.dumps({"thought": "t", "skill": bad, "params": {}})
        result = parse(text)
        assert isinstance(result, Invalid), bad


# ---------------------------------------------------------------------------
# Final messages
# ---------------------------------------------------------------------------

def test_valid_final():
    text = ('{"thought": "已完成", "final": {"status": "success", '
            '"report": "完成 4/5"}}')
    result = parse(text)
    assert isinstance(result, Final)
    assert result.status == "success"
    assert result.report == "完成 4/5"
    assert is_final(result)
    assert result.to_dict() == {"final": {"status": "success",
                                         "report": "完成 4/5"}}


def test_final_report_optional_and_failure_allowed():
    result = parse('{"thought": "t", "final": {"status": "failure"}}')
    assert isinstance(result, Final)
    assert result.status == "failure"
    assert result.report == ""


def test_final_status_whitelist():
    result = parse('{"thought": "t", "final": {"status": "maybe"}}')
    assert isinstance(result, Invalid)
    assert "final.status" in result.reason


def test_final_unknown_field_and_type():
    result = parse('{"thought": "t", "final": {"status": "success", "extra": 1}}')
    assert isinstance(result, Invalid)
    assert "unknown final field" in result.reason

    result = parse('{"thought": "t", "final": "success"}')
    assert isinstance(result, Invalid)


def test_top_level_array_with_object_is_tolerated_as_first_object():
    # extract_json takes the first balanced *object*; an array wrapper is unusual
    # but the object inside is still a well-formed decision.
    text = '[{"thought": "t", "skill": "hold", "params": {}}]'
    assert isinstance(parse(text), Action)


# ---------------------------------------------------------------------------
# Catalog normalization
# ---------------------------------------------------------------------------

def test_catalog_skill_names_shapes():
    assert catalog_skill_names(["a", "b"]) == {"a", "b"}
    assert catalog_skill_names([{"name": "a"}, {"skill": "b"}, "c"]) == {"a", "b", "c"}
    assert catalog_skill_names({"a": {"description": "x"}, "b": {}}) == {"a", "b"}
    assert catalog_skill_names(
        [SimpleNamespace(name="a"), SimpleNamespace(name="b")]) == {"a", "b"}
    assert catalog_skill_names("solo") == {"solo"}
    assert catalog_skill_names(None) == set()
    assert catalog_skill_names([{"no_name": 1}]) == set()


def test_invalid_helpers():
    invalid = parse("nope")
    assert is_invalid(invalid)
    assert not is_action(invalid)
    assert not is_final(invalid)
    assert invalid.raw
    assert invalid.to_dict()["invalid"] == invalid.reason
