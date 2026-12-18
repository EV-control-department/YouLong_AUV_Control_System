"""Unit tests for :mod:`uv_agent.prompts` (system prompt / messages / schema)."""

from __future__ import annotations

import base64
import json
from types import SimpleNamespace

from uv_agent.prompts import (
    DEFAULT_SKILL_CATALOG,
    MAX_IMAGES,
    OUTPUT_JSON_SCHEMA,
    RESPONSE_FORMAT_JSON_OBJECT,
    RESPONSE_FORMAT_JSON_SCHEMA,
    SYSTEM_PROMPT,
    build_messages,
    build_retry_messages,
    data_url_from_bytes,
    image_to_data_url,
    render_skill_catalog,
    render_system_prompt,
)


# ---------------------------------------------------------------------------
# Static system prompt content (frozen facts the model must be told)
# ---------------------------------------------------------------------------

def test_system_prompt_contains_frozen_facts():
    for needle in ("odom", "NED", "increasing z means deeper", "clockwise", "start", "final",
                   "thought", "params", "JSON", "hold", "get_snapshot",
                   "stamp_age_s", "camera_ok", "max_step_m", "max_depth_m",
                   "YOLO", "success", "failure"):
        assert needle in SYSTEM_PROMPT, needle
    assert "Markdown fences" in SYSTEM_PROMPT
    assert len(SYSTEM_PROMPT) > 500


def test_default_catalog_matches_frozen_skills():
    names = [entry["name"] for entry in DEFAULT_SKILL_CATALOG]
    for skill in ("start", "move_to_point", "move_body", "nudge_body", "hold",
                  "wait", "run_task", "run_macro", "align_to_class",
                  "approach_object", "get_snapshot"):
        assert skill in names
    assert len(names) == len(set(names))


# ---------------------------------------------------------------------------
# Catalog rendering
# ---------------------------------------------------------------------------

def test_render_catalog_from_list_of_dicts():
    catalog = [
        {"name": "hold", "description": "原地保持", "params": {}},
        {"name": "move_to_point", "description": "移动到 odom 点",
         "params": {"x": {"type": "number", "required": True, "desc": "odom x"},
                    "mode": {"type": "str", "required": False, "default": "auto",
                             "enum": ["auto", "direct"]}}},
    ]
    text = render_skill_catalog(catalog)
    assert "- hold: 原地保持 | params: none" in text
    assert "x: number required" in text
    assert "mode: string optional default=auto enum{auto,direct}" in text


def test_render_catalog_from_dict_of_spec_objects():
    specs = {
        "hold": SimpleNamespace(name="hold", description="保持", params={}),
        "nudge_body": SimpleNamespace(
            name="nudge_body", description="小步",
            params={"dx": {"type": "number", "required": True,
                           "min": -0.5, "max": 0.5}}),
    }
    text = render_skill_catalog(specs)
    assert "- hold: 保持" in text
    assert "dx: number required range[-0.5,0.5]" in text


def test_render_catalog_strings_and_empty():
    assert "- hold" in render_skill_catalog(["hold", "start"])
    assert render_skill_catalog(None) == ""
    assert render_skill_catalog([]) == ""
    assert render_skill_catalog({}) == ""


def test_render_system_prompt_with_extra():
    text = render_system_prompt(DEFAULT_SKILL_CATALOG, extra="现场注意：有流")
    assert SYSTEM_PROMPT.strip() in text
    assert "## Available skills" in text
    assert "- move_to_point" in text
    assert "现场注意：有流" in text
    assert render_system_prompt(None) == SYSTEM_PROMPT.strip()


# ---------------------------------------------------------------------------
# Image encoding
# ---------------------------------------------------------------------------

def test_data_url_from_bytes(tiny_jpeg):
    url = data_url_from_bytes(tiny_jpeg)
    assert url.startswith("data:image/jpeg;base64,")
    assert base64.b64decode(url.split(",", 1)[1]) == tiny_jpeg


def test_image_to_data_url_forms(tiny_jpeg):
    encoded = base64.b64encode(tiny_jpeg).decode()
    expect = data_url_from_bytes(tiny_jpeg)
    assert image_to_data_url(tiny_jpeg) == expect
    assert image_to_data_url(bytearray(tiny_jpeg)) == expect
    assert image_to_data_url(expect) == expect
    assert image_to_data_url(encoded) == expect
    assert image_to_data_url({"data": tiny_jpeg}) == expect
    assert image_to_data_url({"bytes": tiny_jpeg,
                              "mime": "image/jpeg"}) == expect
    assert image_to_data_url(
        {"data_url": "data:image/jpeg;base64,AAAA"}) == "data:image/jpeg;base64,AAAA"
    assert image_to_data_url(
        {"base64": "AAAA"}) == "data:image/jpeg;base64,AAAA"
    assert image_to_data_url(None) is None
    assert image_to_data_url("just some text") is None
    assert image_to_data_url(1234) is None


# ---------------------------------------------------------------------------
# build_messages
# ---------------------------------------------------------------------------

OBS = {
    "t": 1712345678.123,
    "mission": {"id": "sauvc_run1", "step": 3, "goal": "过门", "plan": []},
    "pose": {"x": 1.2, "y": -0.4, "z": 1.0, "yaw": -12.0, "valid": True,
             "stamp_age_s": 0.12},
    "safety": {"estop": False, "actuation_enabled": True, "limits": {}},
    "camera_ok": True,
}


def test_build_messages_text_only():
    messages = build_messages(OBS, None, DEFAULT_SKILL_CATALOG)
    assert len(messages) == 2
    assert messages[0]["role"] == "system"
    assert "- move_to_point" in messages[0]["content"]
    assert messages[1]["role"] == "user"
    user_text = messages[1]["content"]
    assert "Current observation (JSON)" in user_text
    assert "Return ONE complete JSON decision" in user_text
    # the observation JSON must be embedded and re-parseable
    start = user_text.index("{")
    end = user_text.rindex("}") + 1
    assert json.loads(user_text[start:end])["mission"]["step"] == 3
    from uv_agent.protocol import extract_json

    assert json.loads(extract_json(user_text))["pose"]["x"] == 1.2


def test_build_messages_defaults_catalog_and_strips_images():
    obs = dict(OBS, _images=[b"junk"], images=[b"junk"])
    messages = build_messages(obs, None)
    assert "- start" in messages[0]["content"]  # DEFAULT_SKILL_CATALOG
    assert "junk" not in messages[1]["content"]


def test_build_messages_with_images(tiny_jpeg):
    messages = build_messages(OBS, [tiny_jpeg], DEFAULT_SKILL_CATALOG)
    content = messages[1]["content"]
    assert isinstance(content, list)
    assert content[0]["type"] == "image_url"
    assert content[0]["image_url"]["url"].startswith("data:image/jpeg;base64,")
    assert content[-1]["type"] == "text"
    assert "Current observation" in content[-1]["text"]
    # single image accepted directly (not only lists)
    single = build_messages(OBS, tiny_jpeg, DEFAULT_SKILL_CATALOG)
    assert isinstance(single[1]["content"], list)


def test_build_messages_limits_images_to_two(tiny_jpeg):
    other = b"\xff\xd8" + b"x" * 10 + b"\xff\xd9"
    messages = build_messages(OBS, [tiny_jpeg, other, tiny_jpeg],
                              DEFAULT_SKILL_CATALOG)
    image_parts = [part for part in messages[1]["content"]
                   if part["type"] == "image_url"]
    assert len(image_parts) == MAX_IMAGES == 2


def test_build_messages_history_rendering():
    history = [
        {"parsed_action": {"skill": "start"}, "skill_result": {"success": True}},
        {"kind": "final", "final": {"status": "failure"}},
    ]
    messages = build_messages(OBS, None, DEFAULT_SKILL_CATALOG, history=history)
    text = messages[1]["content"]
    assert "Recent execution history" in text
    assert "start" in text and "finish" in text


def test_build_messages_extra_system():
    messages = build_messages(OBS, None, ["hold"], extra_system="复用提示")
    assert "复用提示" in messages[0]["content"]
    assert "- hold" in messages[0]["content"]


# ---------------------------------------------------------------------------
# Retry message
# ---------------------------------------------------------------------------

def test_build_retry_messages():
    base = build_messages(OBS, None, DEFAULT_SKILL_CATALOG)
    retried = build_retry_messages(base, "params must be a JSON object",
                                   '{"thought": "x", "skill": "hold"}')
    assert len(retried) == len(base) + 2
    assert retried[-2] == {"role": "assistant",
                           "content": '{"thought": "x", "skill": "hold"}'}
    assert retried[-1]["role"] == "user"
    assert "params must be a JSON object" in retried[-1]["content"]
    assert "Return ONE complete JSON object" in retried[-1]["content"]
    # the original message list is not mutated
    assert len(base) == 2


# ---------------------------------------------------------------------------
# Structured-output schema constants
# ---------------------------------------------------------------------------

def test_json_schema_constants():
    assert OUTPUT_JSON_SCHEMA["type"] == "object"
    assert len(OUTPUT_JSON_SCHEMA["oneOf"]) == 2
    action, final = OUTPUT_JSON_SCHEMA["oneOf"]
    assert action["required"] == ["thought", "skill", "params"]
    assert action["additionalProperties"] is False
    assert final["required"] == ["thought", "final"]
    assert final["properties"]["final"]["properties"]["status"]["enum"] == [
        "success", "failure"]
    assert RESPONSE_FORMAT_JSON_SCHEMA["type"] == "json_schema"
    assert RESPONSE_FORMAT_JSON_SCHEMA["json_schema"]["schema"] is OUTPUT_JSON_SCHEMA
    assert RESPONSE_FORMAT_JSON_OBJECT == {"type": "json_object"}
    # must be JSON-serializable (sent to the API)
    json.dumps(RESPONSE_FORMAT_JSON_SCHEMA)


def test_history_preserves_failed_action_arguments_and_actual_result():
    # A parsed action can fail after partially moving. The next request needs
    # both the attempted increment and the measured final pose to replan.
    history = [{
        "parsed_action": {"skill": "travel_body", "params": {"dx": 3.0, "dz": 0}},
        "validation": {"ok": True},
        "observation_digest": {"pose": [0, 0, 0.8, -90]},
        "skill_result": {"success": False, "message": "motion timeout",
                         "data": {"final_pose": [0, -1.8, 0.8, -90]}},
    }]
    text = build_messages(OBS, history=history)[1]["content"]
    line = text.split("result is execution status):\n", 1)[1].splitlines()[0]
    row = json.loads(line)
    assert row["params"]["dx"] == 3
    assert row["result"]["success"] is False
    assert row["result"]["message"] == "motion timeout"
    assert row["result"]["final_pose"] == [0, -1.8, 0.8, -90]
    assert row["pose_before"][3] == -90


def test_parse_ok_is_not_rendered_as_execution_success():
    text = build_messages(OBS, history=[{
        "skill": "travel_body", "params": {"dx": 3}, "ok": True,
    }])[1]["content"]
    assert '"success":null' in text
    assert "execution result unknown" in text


def test_catalog_renders_parameter_semantics():
    text = render_skill_catalog([{
        "name": "look_at_point", "params": {
            "frame": {"type": "str", "desc": "odom 或 map，物体坐标用 map"},
        },
    }])
    assert "物体坐标用 map" in text
