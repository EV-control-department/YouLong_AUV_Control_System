"""Offline tests for the dashboard scene parser / frame conversion."""
from __future__ import annotations

import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
sys.path.insert(0, str(HERE))

from scene_parser import odom_to_map, parse_scene, summarize_scene  # noqa: E402

SCENE = (REPO / "workspace_sim" / "src" / "stonefish_ros2" / "Data"
         / "sauvc_2026_finals.scn")


def test_sauvc_scene_has_arena_and_key_props():
    scene = parse_scene(SCENE)
    assert scene["arena"] == {"x_min": 0.0, "x_max": 25.0,
                              "y_min": -8.0, "y_max": 8.0,
                              "z_min": 0.0, "z_max": 1.6}
    counts = summarize_scene(scene)
    assert counts["gate"] >= 2
    assert counts["flare"] >= 3
    assert counts["drum"] == 4
    assert counts["target"] == 1
    names = {o["name"] for o in scene["objects"]}
    assert {"NavGateLeftRed", "NavGateRightGreen", "OrangeFlareBody",
            "TargetMat", "DrumBlue"} <= names


def test_robot_include_is_not_dumped_onto_the_pool_map():
    scene = parse_scene(SCENE)
    names = {o["name"] for o in scene["objects"]}
    assert not any("propeller" in n.lower() or "battery" in n.lower()
                   for n in names)


def test_odom_to_map_rotates_around_origin():
    # origin at map (0.7, 0.1) with yaw 90°; a 1 m odom +x step points map +y
    x, y, z, yaw = odom_to_map((1.0, 0.0, 0.8, 0.0),
                               (0.7, 0.1, 0.04, 90.0))
    assert x == pytest.approx(0.7, abs=1e-6)
    assert y == pytest.approx(1.1, abs=1e-6)
    assert z == pytest.approx(0.84, abs=1e-6)
    assert yaw == pytest.approx(90.0)


def test_indicator_staleness_is_explicit_in_dashboard_snapshot(tmp_path,monkeypatch):
    import agent_dashboard as dashboard
    hub=dashboard.Hub({'objects':[]},tmp_path)
    assert hub.snapshot()['indicator']['connected'] is False
    hub.indicator_status={'state':'aligning','color':2};hub.indicator_at=100
    monkeypatch.setattr(dashboard.time,'monotonic',lambda:100.5)
    assert hub.snapshot()['indicator']['connected'] is True
    monkeypatch.setattr(dashboard.time,'monotonic',lambda:102)
    assert hub.snapshot()['indicator']['connected'] is False
