"""Unit tests for :mod:`uv_agent.episode_log` (youlong episode black box)."""

from __future__ import annotations

import json
import os
from pathlib import Path

from uv_agent.episode_log import (
    SCHEMA_VERSION,
    EpisodeLogger,
    build_meta,
    build_stats,
    build_summary,
    image_digest,
    redact_secrets,
)
from uv_agent import runtime_data as rt


def make_decision_record(**overrides):
    record = {
        "validation": {"ok": True, "reason": ""},
        "parsed_action": {"skill": "hold", "params": {}},
        "llm_output": '{"thought":"t","skill":"hold","params":{}}',
        "backend": {"kind": "mock", "model": "m", "latency_ms": 100.0,
                    "prompt_tokens": 50, "completion_tokens": 5},
        "observation_digest": {"pose": [0.0, 0.0, 0.0, 0.0], "objects": 0,
                               "stale": {"pose_age_s": 0.1}},
    }
    record.update(overrides)
    return record


# ---------------------------------------------------------------------------
# Constructor / paths
# ---------------------------------------------------------------------------

def test_logger_creates_episode_dir(tmp_path):
    logger = EpisodeLogger(tmp_path)
    assert isinstance(logger.path, Path)
    assert logger.path.parent == tmp_path / "episodes"
    assert logger.path.is_dir()
    assert logger.degraded is False
    assert logger.writable is True
    assert rt._EPISODE_ID_RE.match(logger.episode_id)
    assert logger.meta_path == logger.path / "meta.json"
    assert logger.decisions_path == logger.path / "decisions.jsonl"
    assert logger.summary_path == logger.path / "summary.json"


def test_logger_accepts_episode_dir_directly(tmp_path):
    first = EpisodeLogger(tmp_path)
    first.write_meta({"mission": {"goal": "x"}})
    second = EpisodeLogger(first.path)
    assert second.path == first.path
    assert second.read_meta()["mission"] == {"goal": "x"}


def test_logger_explicit_episode_id(tmp_path):
    logger = EpisodeLogger(tmp_path, episode_id="sauvc-run1")
    assert logger.episode_id == "sauvc-run1"
    assert logger.path.is_dir()


def test_logger_degraded_never_raises(tmp_path):
    blocked = tmp_path / "readonly"
    blocked.mkdir()
    os.chmod(blocked, 0o500)
    try:
        logger = EpisodeLogger(blocked)
        assert logger.degraded is True
        assert logger.write_meta({}) is False
        assert logger.log_decision({"x": 1}) is False
        assert logger.write_summary({}) is False
        assert logger.save_image(0, "front", b"\xff\xd8x\xff\xd9") is None
        assert isinstance(logger.path, Path)
    finally:
        os.chmod(blocked, 0o700)


# ---------------------------------------------------------------------------
# meta.json
# ---------------------------------------------------------------------------

def test_write_meta_fills_schema_defaults(tmp_path):
    logger = EpisodeLogger(tmp_path)
    assert logger.write_meta({"mission": {"goal": "过门"},
                              "backend": {"kind": "mock"}}) is True
    meta = json.loads(logger.meta_path.read_text(encoding="utf-8"))
    assert meta["schema_version"] == SCHEMA_VERSION == 1
    assert meta["episode_id"] == logger.episode_id
    assert meta["started_at"]
    assert meta["ended_at"] is None
    assert meta["mission"] == {"goal": "过门"}
    assert meta["backend"] == {"kind": "mock"}
    assert set(meta) >= {"schema_version", "episode_id", "started_at", "ended_at",
                         "mission", "backend", "flags", "environment",
                         "result", "stats"}
    assert logger.read_meta() == meta


def test_update_meta_merges(tmp_path):
    logger = EpisodeLogger(tmp_path)
    logger.write_meta({"mission": {"goal": "x"}})
    merged = logger.update_meta(ended_at="2026-10-20T18:36:12.000+08:00",
                                result={"status": "success"})
    assert merged["mission"] == {"goal": "x"}
    assert merged["result"] == {"status": "success"}
    assert logger.read_meta()["ended_at"].startswith("2026-10-20")


# ---------------------------------------------------------------------------
# decisions.jsonl (append-only, auto seq/ts)
# ---------------------------------------------------------------------------

def test_log_decision_auto_seq_and_ts(tmp_path):
    logger = EpisodeLogger(tmp_path)
    assert logger.log_decision(make_decision_record()) is True
    assert logger.log_decision(make_decision_record()) is True
    records = logger.read_decisions()
    assert [record["seq"] for record in records] == [0, 1]
    assert all(record["ts"] for record in records)
    lines = logger.decisions_path.read_text(encoding="utf-8").splitlines()
    assert len(lines) == 2
    assert json.loads(lines[0])["seq"] == 0


def test_log_decision_keeps_explicit_seq(tmp_path):
    logger = EpisodeLogger(tmp_path)
    logger.log_decision(make_decision_record(seq=41))
    assert logger.read_decisions()[0]["seq"] == 41
    logger.log_decision(make_decision_record())
    assert logger.read_decisions()[1]["seq"] == 42
    assert logger.seq == 43


def test_seq_continues_when_reopening_episode(tmp_path):
    first = EpisodeLogger(tmp_path, episode_id="run1")
    first.log_decision(make_decision_record())
    first.log_decision(make_decision_record())
    second = EpisodeLogger(first.path)
    assert second.seq == 2
    second.log_decision(make_decision_record())
    assert second.read_decisions()[-1]["seq"] == 2


def test_append_only_does_not_rewrite(tmp_path):
    logger = EpisodeLogger(tmp_path)
    logger.log_decision(make_decision_record())
    before = logger.decisions_path.read_text(encoding="utf-8")
    logger.log_decision(make_decision_record())
    after = logger.decisions_path.read_text(encoding="utf-8")
    assert after.startswith(before)
    assert len(after) > len(before)


# ---------------------------------------------------------------------------
# summary.json + aggregation
# ---------------------------------------------------------------------------

def test_write_summary_defaults(tmp_path):
    logger = EpisodeLogger(tmp_path)
    assert logger.write_summary({"task_success": True}) is True
    summary = json.loads(logger.summary_path.read_text(encoding="utf-8"))
    assert summary["schema_version"] == 1
    assert summary["episode_id"] == logger.episode_id
    assert summary["task_success"] is True
    assert summary["skill_sequence"] == []
    assert summary["metrics"] == {}
    assert summary["safety"] == {"estop_count": 0, "rejected_actions": 0,
                                 "interventions": 0}
    assert summary["notes"] == []


def test_build_summary_aggregates_decisions():
    records = [
        make_decision_record(
            backend={"latency_ms": 100.0, "prompt_tokens": 50,
                     "completion_tokens": 5},
            observation_digest={"pose": [0.0, 0.0, 0.0, 0.0]}),
        make_decision_record(
            parsed_action={"skill": "move_to_point", "params": {"x": 3.0}},
            backend={"latency_ms": 300.0,
                     "usage": {"prompt_tokens": 60, "completion_tokens": 10,
                               "image_tokens": 7}},
            observation_digest={"pose": [3.0, 4.0, 0.0, 0.0]}),
        {"kind": "safe_hold", "validation": {"ok": False, "reason": "invalid"},
         "safety": {"estop": True}, "intervention": True,
         "observation_digest": {"pose": [3.0, 4.0, 0.0, 0.0]}},
        make_decision_record(
            parsed_action={"final": {"status": "success", "report": "done"}},
            backend={"latency_ms": 200.0},
            observation_digest={"pose": [3.0, 4.0, 0.0, 0.0]}),
    ]
    summary = build_summary(records, "ep1", notes=["note"])
    assert summary["schema_version"] == 1
    assert summary["episode_id"] == "ep1"
    assert summary["task_success"] is True
    assert summary["skill_sequence"] == ["hold", "move_to_point", "safe_hold",
                                         "finish"]
    metrics = summary["metrics"]
    assert metrics["decisions"] == 4
    assert metrics["invalid_json_rate"] == 0.25
    assert metrics["tool_call_valid_rate"] == 0.75
    assert metrics["latency_p50_ms"] == 200.0
    assert metrics["latency_p95_ms"] == 300.0
    assert metrics["prompt_tokens"] == 110
    assert metrics["completion_tokens"] == 15
    assert metrics["image_tokens"] == 7
    assert metrics["distance_travelled_m"] == 5.0
    assert summary["safety"] == {"estop_count": 1, "rejected_actions": 1,
                                 "interventions": 1}
    assert summary["notes"] == ["note"]


def test_build_summary_empty():
    summary = build_summary([], "ep0")
    assert summary["metrics"]["decisions"] == 0
    assert summary["metrics"]["invalid_json_rate"] == 0.0
    assert summary["task_success"] is False
    assert summary["skill_sequence"] == []


def test_build_stats():
    records = [make_decision_record(), make_decision_record(),
               {"kind": "safe_hold", "validation": {"ok": False},
                "safety": {"estop": True}, "intervention": True}]
    stats = build_stats(records)
    assert stats["decisions"] == 3
    assert stats["skill_calls"] == 2
    assert stats["invalid_actions"] == 1
    assert stats["estop_count"] == 1
    assert stats["interventions"] == 1


def test_build_meta():
    meta = build_meta("ep1", mission={"goal": "x"}, backend={"kind": "mock"},
                      flags={"actuation_enabled": True},
                      environment={"ros_distro": "jazzy"})
    assert meta["schema_version"] == 1
    assert meta["episode_id"] == "ep1"
    assert meta["started_at"]
    assert meta["ended_at"] is None
    assert meta["flags"]["actuation_enabled"] is True
    assert meta["environment"]["ros_distro"] == "jazzy"
    assert meta["result"]["status"] == "running"


def test_finalize_updates_meta_and_summary(tmp_path):
    logger = EpisodeLogger(tmp_path)
    logger.write_meta({"mission": {"goal": "过门"}})
    logger.log_decision(make_decision_record())
    logger.log_decision(make_decision_record(
        parsed_action={"final": {"status": "success", "report": "ok"}}))
    summary = logger.finalize(result={"status": "success", "summary": "完成"})
    assert summary is not None
    meta = logger.read_meta()
    assert meta["ended_at"]
    assert meta["result"] == {"status": "success", "summary": "完成"}
    assert meta["stats"]["decisions"] == 2
    assert meta["stats"]["skill_calls"] == 1
    written = json.loads(logger.summary_path.read_text(encoding="utf-8"))
    assert written["task_success"] is True
    assert written["skill_sequence"] == ["hold", "finish"]


def test_write_summary_from_decisions_with_extra(tmp_path):
    logger = EpisodeLogger(tmp_path)
    logger.log_decision(make_decision_record())
    summary = logger.write_summary_from_decisions({"notes": ["hello"]})
    assert summary is not None
    assert summary["metrics"]["decisions"] == 1
    assert summary["notes"] == ["hello"]


# ---------------------------------------------------------------------------
# Images / raw LLM debug
# ---------------------------------------------------------------------------

def test_save_image_disabled_by_default(tmp_path):
    logger = EpisodeLogger(tmp_path)
    assert logger.save_image(0, "front", b"\xff\xd8x\xff\xd9") is None
    assert not (logger.path / "images").exists()


def test_save_image_enabled(tmp_path):
    logger = EpisodeLogger(tmp_path, store_images=True)
    relative = logger.save_image(17, "front", b"\xff\xd8abc\xff\xd9")
    assert relative == "images/00017_front.jpg"
    written = logger.path / relative
    assert written.is_file()
    assert written.read_bytes() == b"\xff\xd8abc\xff\xd9"
    png = logger.save_image(1, "down", b"\x89PNGdata", mime="image/png")
    assert png == "images/00001_down.png"


def test_append_llm_raw_gated_and_redacted(tmp_path):
    logger = EpisodeLogger(tmp_path)
    assert logger.append_llm_raw({"messages": []}, {"choices": []}) is False
    assert not (logger.path / "llm_raw.jsonl").exists()

    debug = EpisodeLogger(tmp_path, episode_id="debug-run", debug_llm_raw=True)
    assert debug.append_llm_raw(
        {"headers": {"Authorization": "Bearer sk-1234567890abcdef"},
         "messages": [{"content": "key sk-abcdefghijklmnop"}]},
        {"choices": []}) is True
    raw = (debug.path / "llm_raw.jsonl").read_text(encoding="utf-8")
    assert "sk-1234567890abcdef" not in raw
    assert "***" in raw
    assert "sk-abcdefghijklmnop" not in raw


# ---------------------------------------------------------------------------
# Pure helpers
# ---------------------------------------------------------------------------

def test_redact_secrets():
    payload = {
        "api_key": "secret",
        "Authorization": "Bearer sk-12345678",
        "nested": {"token": "abc", "ok": "keep sk-abcdefghij"},
        "list": [{"password": "p"}, "Bearer sk-zzzzzzzzz"],
    }
    redacted = redact_secrets(payload)
    assert redacted["api_key"] == "***"
    assert redacted["Authorization"] == "***"
    assert redacted["nested"]["token"] == "***"
    assert redacted["nested"]["ok"] == "keep sk-***"
    assert redacted["list"][0]["password"] == "***"
    assert redacted["list"][1] == "Bearer sk-***"
    # original untouched
    assert payload["api_key"] == "secret"


def test_image_digest():
    assert image_digest(None)["present"] is False
    digest = image_digest(b"\xff\xd8abcd\xff\xd9")
    assert digest["present"] is True
    assert digest["bytes"] == 8
    assert len(digest["sha256"]) == 16
    assert image_digest(b"x", mime="image/png")["mime"] == "image/png"


def test_distance_does_not_count_a_start_origin_change():
    """START rewrites odom: map->odom jump is not travelled distance."""
    before = make_decision_record(
        observation_digest={"pose": [5.5, -9.5, 0.0, 0.0],
                            "origin": [0.0, 0.0, 0.0, 0.0]})
    after_start = make_decision_record(
        observation_digest={"pose": [0.0, 0.0, 0.0, 0.0],
                            "origin": [5.5, -9.5, 6.2, 0.0]})
    moved = make_decision_record(
        observation_digest={"pose": [1.0, 0.0, 0.0, 0.0],
                            "origin": [5.5, -9.5, 6.2, 0.0]})

    metrics = build_summary([before, after_start, moved])["metrics"]
    assert metrics["distance_travelled_m"] == 1.0


def test_summary_counts_skill_level_safety_rejections():
    record = make_decision_record(
        parsed_action={"skill": "move_to_point", "params": {"x": 1000.0}},
        observation_digest={"pose": [0.0, 0.0, 0.0, 0.0]})
    record["validation"] = {"ok": True}
    record["skill_result"] = {
        "success": False,
        "message": "rejected: target displacement 1000.00 m > max_step_m 5.00 m"}
    summary = build_summary([record])
    assert summary["metrics"]["invalid_json_rate"] == 0.0
    assert summary["safety"]["rejected_actions"] == 1
