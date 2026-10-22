"""Cross-module integration smoke test for the agent core (no ROS, no network).

Mimics the Lead's ``agent_node`` mission loop using only the core modules:
observation -> policy.decide (MockBackend) -> timeout estimate -> episode log ->
finalize/summary.  This proves the frozen call signatures fit together before the
ROS shell is involved.
"""

from __future__ import annotations

import json

from uv_agent import runtime_data as rt
from uv_agent.backend import MockBackend
from uv_agent.episode_log import EpisodeLogger, build_meta
from uv_agent.observation import build_observation, observation_digest
from uv_agent.policy import PolicyConfig, decide, decision_to_record
from uv_agent.prompts import DEFAULT_SKILL_CATALOG
from uv_agent.timeout import estimate_timeout


def test_core_mission_loop_writes_episode(tmp_path):
    root, writable = rt.resolve_writable_data_root(str(tmp_path), env={})
    assert writable is True

    logger = EpisodeLogger(root, mission_slug="integration")
    assert logger.write_meta(build_meta(
        logger.episode_id,
        mission={"goal": "过门并巡线", "source": "human"},
        backend={"kind": "mock", "model": "mock"},
        flags={"actuation_enabled": True},
    ))

    backend = MockBackend()          # observation-driven deterministic script
    history = []
    decisions = 0
    for step in range(6):
        now = 1_000_000.0 + step * 2.0
        state = {
            "now": now,
            "mission": {"id": "mvp", "goal": "过门并巡线", "step": step},
            "pose": {"x": step * 0.5, "y": 0.0, "z": 0.2, "yaw": 0.0,
                     "stamp_age_s": 0.1, "origin": [0.0, 0.0, 0.0, 0.0]},
            "mcu": {"armed": True, "control_level": 1, "navigation_ready": True},
            "safety": {"estop": False, "actuation_enabled": True,
                       "max_depth_m": 3.5},
            "camera_ok": {"front": True, "down": False},
            "mission_plan": [],
        }
        obs = build_observation(state, now=now)
        decision = decide(backend, obs, DEFAULT_SKILL_CATALOG, history,
                          config=PolicyConfig())
        record = decision_to_record(
            decision, mission_step=step,
            observation_digest=observation_digest(obs))
        assert logger.log_decision(record) is True
        decisions += 1
        if decision.kind == "final":
            break
        assert decision.kind == "action"
        # The skill layer would use the estimate; keep the pure function in the loop.
        timeout = estimate_timeout(
            "WTRAVEL" if decision.skill == "move_to_point" else "SET",
            (obs["pose"]["x"], obs["pose"]["y"], obs["pose"]["z"], obs["pose"]["yaw"]),
            (obs["pose"]["x"] + 1.0, obs["pose"]["y"], obs["pose"]["z"],
             obs["pose"]["yaw"]))
        assert 10.0 <= timeout <= 120.0
        history.append(decision.to_dict())
        # mock success so the loop advances
        logger.log_decision({"seq": logger.seq, "kind": "action",
                             "validation": {"ok": True},
                             "parsed_action": {"skill": decision.skill},
                             "skill_result": {"success": True}})
        decisions += 1

    summary = logger.finalize(result={"status": "success", "summary": "done"})
    assert summary is not None
    assert summary["task_success"] is True
    assert summary["metrics"]["decisions"] == decisions
    assert summary["skill_sequence"][0] == "start"
    assert summary["skill_sequence"][-1] == "finish"

    # episode files exist and are machine-readable
    for name in ("meta.json", "decisions.jsonl", "summary.json"):
        assert (logger.path / name).is_file(), name
    meta = json.loads((logger.path / "meta.json").read_text(encoding="utf-8"))
    assert meta["ended_at"] and meta["result"]["status"] == "success"
    records = logger.read_decisions()
    assert [record["seq"] for record in records] == list(range(len(records)))
    assert (logger.path / "summary.json").is_file()


def test_core_backend_switch_keeps_protocol(tmp_path):
    # Same policy/protocol code with a scripted backend (online mock) vs the
    # deterministic state-machine backend — both must produce parseable decisions.
    script = [{"thought": "完成", "final": {"status": "success", "report": "ok"}}]
    from uv_agent.backend import make_backend

    backend = make_backend("mock", {"script": script})
    obs = build_observation({"now": 0.0})
    decision = decide(backend, obs, ["hold", "start"], config=PolicyConfig())
    assert decision.kind == "final"
    assert decision.status == "success"
