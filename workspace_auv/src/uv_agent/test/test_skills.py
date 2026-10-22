"""Unit tests for the skill registry / parameter validation (no ROS node needed).

``uv_agent.skills`` imports rclpy and the generated uv_msgs action classes, so
these tests need the workspace sourced (see the repo test commands).  They do
not create a node, start an action server, or move anything.
"""

import json

import pytest

from uv_agent.skills import (SKILL_SPECS, SkillError, SkillExecutor,
                             build_catalog, validate_skill_params)


def test_catalog_is_json_serializable_and_hides_unavailable_skills():
    """The model may only be advertised skills that can actually execute."""
    catalog = build_catalog()
    assert isinstance(catalog, list) and catalog
    names = {entry["name"] for entry in catalog}
    assert {"start", "move_to_point", "move_body", "nudge_body", "hold",
            "wait", "run_task", "run_macro", "approach_object"} <= names
    # align_to_class (no task_runner handler) / get_snapshot (no server-side
    # camera provider) are declared but hidden until their backends exist.
    assert "align_to_class" not in names
    assert "get_snapshot" not in names
    full = {entry["name"]: entry for entry in build_catalog(available_only=False)}
    assert full["align_to_class"]["available"] is False
    assert full["get_snapshot"]["available"] is False
    json.dumps(catalog)
    json.dumps(build_catalog(available_only=False))


def test_unknown_skill_is_rejected():
    with pytest.raises(SkillError):
        validate_skill_params("fly", {})


def test_missing_required_param_is_rejected():
    with pytest.raises(SkillError):
        validate_skill_params("move_to_point", {"x": 1.0})


def test_unknown_param_is_rejected():
    with pytest.raises(SkillError):
        validate_skill_params("move_to_point",
                              {"x": 1.0, "y": 0.0, "warp": 9})


def test_numeric_range_is_enforced():
    with pytest.raises(SkillError):
        validate_skill_params("nudge_body",
                              {"dx": 1.0, "dy": 0.0, "dz": 0.0})
    with pytest.raises(SkillError):
        validate_skill_params("wait", {"duration_s": 31.0})


def test_defaults_and_normalization():
    out = validate_skill_params("move_to_point", {"x": 1, "y": 2})
    assert out == {"x": 1.0, "y": 2.0, "mode": "auto"}
    out = validate_skill_params("nudge_body",
                                {"dx": 0.1, "dy": -0.2, "dz": 0.0})
    assert out["dyaw"] == 0.0
    assert all(isinstance(v, float) for k, v in out.items() if k != "dyaw")


def test_enum_is_enforced():
    with pytest.raises(SkillError):
        validate_skill_params("move_to_point",
                              {"x": 1.0, "y": 0.0, "mode": "warp"})
    out = validate_skill_params("move_to_point",
                                {"x": 1.0, "y": 0.0, "mode": "direct"})
    assert out["mode"] == "direct"


def test_start_and_hold_take_no_params():
    assert validate_skill_params("start", {}) == {}
    assert validate_skill_params("hold", {}) == {}
    with pytest.raises(SkillError):
        validate_skill_params("hold", {"x": 1.0})


def test_run_macro_args_must_be_object():
    assert validate_skill_params(
        "run_macro", {"name": "demo"}) == {"name": "demo", "args": {}}
    with pytest.raises(SkillError):
        validate_skill_params("run_macro", {"name": "demo", "args": []})


def test_macro_param_substitution():
    assert SkillExecutor._subst({"x": "$a"}, {"a": 2.0}) == {"x": 2.0}
    assert SkillExecutor._subst(["$a", 1], {"a": "v"}) == ["v", 1]
    assert SkillExecutor._subst("$missing", {}) == "$missing"


def test_specs_have_descriptions():
    for spec in SKILL_SPECS.values():
        assert spec.name
        assert spec.description
        assert spec.timeout_s > 0
