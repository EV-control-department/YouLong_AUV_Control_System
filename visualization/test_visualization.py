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


SCENE_2027 = (REPO / "workspace_sim" / "src" / "stonefish_ros2" / "Data"
              / "sauvc_2027_finals.scn")


def test_sauvc_2027_scene_parses_includes_and_hinged_flares():
    scene = parse_scene(SCENE_2027)
    assert scene["arena"] == {
        "x_min": 0.0, "x_max": 50.0,
        "y_min": -12.5, "y_max": 12.5,
        "z_min": 0.0, "z_max": 2.0,
    }
    counts = summarize_scene(scene)
    assert counts["gate"] == 1
    assert counts["drum"] == 4
    assert counts["target"] == 1
    assert counts["pinger"] == 1
    assert counts["surfacing"] == 1
    assert counts["qual_gate"] == 3
    names = {o["name"] for o in scene["objects"]}
    assert {
        "navigation_gate", "orange_obstacle", "target_mat", "drum_01_blue",
        "flare_red", "flare_yellow", "flare_blue", "pinger_housing",
        "start_frame", "square_frame",
    } <= names


def test_launch_log_line_routing_and_rosout_dedup():
    import session_io
    import workbench as wb

    p1 = session_io.parse_launch_log_line(
        "\x1b[32m[stonefish_simulator-1] [INFO] Physics ready\x1b[0m"
    )
    assert p1["node"] == "stonefish_simulator"
    assert p1["level"] == session_io.LEVEL_INFO
    assert p1["msg"] == "Physics ready"

    p2 = session_io.parse_launch_log_line(
        "[task_runner-7] [WARN] [1766041234.50] [task_runner]: Flare detected ahead"
    )
    assert p2["node"] == "task_runner"
    assert p2["level"] == session_io.LEVEL_WARN
    assert p2["is_rcl"] is True
    assert p2["msg"] == "Flare detected ahead"

    p3 = session_io.parse_launch_log_line(
        "Traceback (most recent call last):", last_node="vision"
    )
    assert p3["node"] == "vision"
    assert p3["level"] == session_io.LEVEL_ERROR

    store = wb.NodeLogStore()
    store.append("task_runner", session_io.LEVEL_WARN, "Flare detected ahead", source="rosout")
    # Duplicate stdout echo of same rcl log is suppressed
    dup = store.append(
        "task_runner", session_io.LEVEL_WARN, "Flare detected ahead",
        source="stdout", dedup_stdout=True,
    )
    assert dup is None
    store.append("vision", session_io.LEVEL_ERROR, "CUDA OOM", source="rosout")

    tr = store.query(node="task_runner")
    assert tr["count"] == 1
    errs = store.query(node="__all__", min_level=session_io.LEVEL_ERROR)
    assert errs["count"] == 1 and errs["entries"][0]["node"] == "vision"


def test_session_record_replay_exports_and_http_api(tmp_path):
    import json
    import threading
    from urllib.request import urlopen

    import session_io
    import workbench as wb
    import workbench_cli as cli

    scene = parse_scene(SCENE_2027)
    run_dir = tmp_path / "workbench_test_run"
    rec = session_io.SessionRecorder(run_dir, scene_path=SCENE_2027, pose_hz=100.0)
    rec.record_task({"status": 1, "status_name": "RUNNING", "current_task_name": "avoid_orange_flare"})
    rec.record_pose({"map": [1.0, 0.0, 0.8, 0.0], "odom": [0.3, 0.0, 0.76, 0.0], "target_map": [8.0, 0.0, 0.8, 0.0]})
    rec.record_log({"seq": 1, "ts": 1700000000.1, "node": "task_runner", "level": 20, "level_name": "INFO", "msg": "start avoid", "source": "rosout"})
    rec.record_log({"seq": 2, "ts": 1700000000.5, "node": "vision", "level": 30, "level_name": "WARN", "msg": "orange flare seen", "source": "rosout"})
    rec._last_pose_t = -1e9
    rec.record_pose({"map": [5.0, -1.0, 0.8, 0.0], "odom": [4.3, -1.0, 0.76, 0.0], "target_map": [8.0, 0.0, 0.8, 0.0]})
    rec.stop()

    sess = session_io.load_session(run_dir)
    assert sess["kind"] == "workbench"
    assert len(sess["frames"]) == 2
    assert len(sess["logs"]) == 2
    summ = session_io.summarize_session(sess)
    assert summ["distance_xy_m"] > 4.0
    assert summ["warn_count"] == 1
    assert summ["tasks_seen"] == ["avoid_orange_flare"]

    # Headless CLI exports (CSV + PNG)
    out_csv = tmp_path / "traj.csv"
    out_png = tmp_path / "traj.png"
    assert cli.main(["--runs-dir", str(tmp_path), "list"]) == 0
    assert cli.main(["--runs-dir", str(tmp_path), "inspect", "workbench_test_run"]) == 0
    assert cli.main(["--runs-dir", str(tmp_path), "logs", "workbench_test_run", "--node", "vision"]) == 0
    assert cli.main(["--runs-dir", str(tmp_path), "export-csv", "workbench_test_run", "-o", str(out_csv)]) == 0
    assert cli.main(["--runs-dir", str(tmp_path), "export-plot", "workbench_test_run", "-o", str(out_png)]) == 0
    assert "avoid_orange_flare" in out_csv.read_text(encoding="utf-8")
    assert out_png.read_bytes()[:8] == b"\x89PNG\r\n\x1a\n"

    # Legacy sim.log directory loader
    legacy_dir = tmp_path / "legacy_run"
    legacy_dir.mkdir()
    (legacy_dir / "sim.log").write_text(
        "[basic_motion-2] [INFO] [1700000010.0] [basic_motion]: ready\n"
        "[vision-3] [ERROR] [1700000011.0] [vision]: camera lost\n",
        encoding="utf-8",
    )
    leg = session_io.load_session(legacy_dir)
    assert leg["kind"] == "legacy_log"
    assert {n["name"] for n in leg["nodes"]} == {"basic_motion", "vision"}

    # HTTP server smoke test (Live + Replay endpoints)
    from urllib.request import ProxyHandler, build_opener
    opener = build_opener(ProxyHandler({}))
    hub = wb.WorkbenchHub(scene, scene_path=SCENE_2027, runs_root=tmp_path)
    server = wb.create_server(hub, host="127.0.0.1", port=0)
    port = server.server_address[1]
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    try:
        base = f"http://127.0.0.1:{port}"
        assert "YOULONG WORKBENCH" in opener.open(f"{base}/").read().decode("utf-8")
        runs_resp = json.loads(opener.open(f"{base}/api/runs").read().decode("utf-8"))
        assert any(r["id"] == "workbench_test_run" for r in runs_resp["runs"])
        tl = json.loads(opener.open(f"{base}/api/runs/workbench_test_run/timeline").read().decode("utf-8"))
        assert len(tl["frames"]) == 2
        png_bytes = opener.open(f"{base}/api/runs/workbench_test_run/export/png").read()
        assert png_bytes[:8] == b"\x89PNG\r\n\x1a\n"

        # Guest/Admin auth checks (default password = Helium)
        from urllib.error import HTTPError
        from urllib.request import Request
        st = json.loads(opener.open(f"{base}/api/auth/status").read().decode("utf-8"))
        assert st == {"authenticated": False, "role": "guest"}
        # Mutating endpoint blocked in guest mode with 401
        try:
            opener.open(Request(f"{base}/api/cmd/task_stop", data=b"{}", method="POST"))
            raise AssertionError("expected 401 in guest mode")
        except HTTPError as err:
            assert err.code == 401
        # Wrong password rejected with 403
        try:
            opener.open(Request(
                f"{base}/api/auth/login",
                data=json.dumps({"password": "wrong"}).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            ))
            raise AssertionError("expected 403 on wrong password")
        except HTTPError as err:
            assert err.code == 403
        # Correct password (Helium) issues session cookie & unlocks auth status
        resp = opener.open(Request(
            f"{base}/api/auth/login",
            data=json.dumps({"password": "Helium"}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        ))
        cookie = resp.headers.get("Set-Cookie", "").split(";", 1)[0]
        assert cookie.startswith("wb_session=")
        st_admin = json.loads(opener.open(Request(
            f"{base}/api/auth/status", headers={"Cookie": cookie}
        )).read().decode("utf-8"))
        assert st_admin == {"authenticated": True, "role": "admin"}
    finally:
        server.shutdown()
        server.server_close()
        hub.stop()
