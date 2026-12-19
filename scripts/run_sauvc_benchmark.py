#!/usr/bin/env python3
"""Serial randomized-seed benchmark for SAUVC 2027 (Mac Blender scene).

Runs N randomized layouts ONE AT A TIME (zero GPU/CPU contention on single GPU),
verifying:
  1. Orange obstacle avoidance clearance
  2. Navigation gate pass (both left & right of Starting Zone)
  3. Multi-stage visual blue-drum approach accuracy

Outputs per-seed trajectory PNGs + report.md + report.json under
``youlong/benchmarks/sauvc_2027_<timestamp>/``.
"""

from __future__ import annotations

import argparse
import copy
import importlib.util
import json
import math
import os
import random
import signal
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from datetime import datetime
from pathlib import Path
from urllib.request import ProxyHandler, Request, build_opener

REPO = Path(__file__).resolve().parents[1]
ARENA = REPO / "sauvc_2027_mac_import" / "sauvc_2027"
DATA_DIR = REPO / "workspace_sim" / "src" / "stonefish_ros2" / "Data"
TMP_SCN_NAME = "sauvc_2027_bench_tmp.scn"
TMP_SCN_PATH = DATA_DIR / TMP_SCN_NAME

sys.path.insert(0, str(REPO / "visualization"))
import session_io  # noqa: E402


def _load_generator():
    spec = importlib.util.spec_from_file_location(
        "arena_generator", ARENA / "tools" / "generate_scene.py"
    )
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def build_randomized_scene(seed: int) -> dict:
    """Create a randomized Mac Blender scene in Data/sauvc_2027_bench_tmp.scn."""
    rng = random.Random(20271000 + seed)
    src = (DATA_DIR / "sauvc_2027_finals_dropper.scn").read_text(encoding="utf-8")
    root = ET.fromstring(src)

    # Randomize prop positions (in NED coordinates of finals.scn:
    #   start_frame=(32, 11.7), gate default=(27, 0.5), orange default=(28, 6.5))
    # Alternate left/right of start (32.0) across seeds so both yaw-scan directions are tested!
    if seed == 0:
        gate_x, gate_y = 27.0, 0.5
        orange_x, orange_y = 31.8, 6.5  # Directly ahead of start!
    elif seed % 2 == 1:
        gate_x = round(rng.uniform(33.5, 37.0), 2)  # RIGHT of start
        gate_y = round(rng.uniform(-0.3, 0.8), 2)
        orange_x = round(rng.uniform(30.5, 33.2), 2)
        orange_y = round(rng.uniform(5.2, 7.8), 2)
    else:
        gate_x = round(rng.uniform(26.5, 30.5), 2)  # LEFT of start
        gate_y = round(rng.uniform(-0.3, 0.8), 2)
        orange_x = round(rng.uniform(29.5, 33.0), 2)
        orange_y = round(rng.uniform(5.2, 7.8), 2)

    # Slightly perturb blue drum within 22..25 (so preset 22,-10 is realistic ±3m prior)
    drum_xs = [22.0, 24.0, 26.0, 28.0]
    blue_x = round(rng.choice([22.0, 24.0]), 2)
    other_xs = [x for x in drum_xs if x != blue_x]
    rng.shuffle(other_xs)
    drum_map = {
        "drum_01_blue": blue_x,
        "drum_02_red": other_xs[0],
        "pinger_housing": other_xs[0],
        "drum_03_red": other_xs[1],
        "drum_04_red": other_xs[2],
    }

    for elem in root.findall(".//static"):
        name = elem.get("name", "")
        wt = elem.find("world_transform")
        if wt is None:
            continue
        xyz = wt.get("xyz", "0 0 0").split()
        if name == "navigation_gate":
            wt.set("xyz", f"{gate_x} {gate_y} {xyz[2]}")
        elif name == "orange_obstacle":
            wt.set("xyz", f"{orange_x} {orange_y} {xyz[2]}")
        elif name in drum_map:
            wt.set("xyz", f"{drum_map[name]} {xyz[1]} {xyz[2]}")

    ET.ElementTree(root).write(TMP_SCN_PATH, encoding="utf-8", xml_declaration=True)
    return {
        "seed": seed,
        "gate": [gate_x, gate_y],
        "orange": [orange_x, orange_y],
        "blue_drum": [blue_x, -10.0],
    }


def evaluate_run(run_dir: Path, truth: dict) -> dict:
    sess = session_io.load_session(run_dir, scene_override=TMP_SCN_PATH)
    summ = session_io.summarize_session(sess)
    frames = sess.get("frames") or []
    trail = [fr["pose"]["map"][:3] for fr in frames if (fr.get("pose") or {}).get("map")]

    ox, oy = truth["orange"]
    gx, gy = truth["gate"]
    bx, by = truth["blue_drum"]

    min_orange_dist = min((math.hypot(p[0] - ox, p[1] - oy) for p in trail), default=99.0)

    # Check gate crossing: trajectory segment crossing Y = gy with |X - gx| <= 0.72
    gate_passed = False
    gate_cross_err = None
    for i in range(1, len(trail)):
        x0, y0 = trail[i - 1][0], trail[i - 1][1]
        x1, y1 = trail[i][0], trail[i][1]
        if (y0 >= gy >= y1) and (y0 != y1):
            alpha = (y0 - gy) / (y0 - y1)
            xc = x0 + alpha * (x1 - x0)
            err = abs(xc - gx)
            gate_cross_err = round(err, 3)
            if err <= 0.72:
                gate_passed = True
                break

    end_pt = trail[-1] if trail else [0.0, 0.0, 0.0]
    drum_end_err = round(math.hypot(end_pt[0] - bx, end_pt[1] - by), 3) if trail else 99.0

    return {
        "seed": truth["seed"],
        "run_id": run_dir.name,
        "truth": truth,
        "duration_s": summ["duration_s"],
        "distance_m": summ["distance_xy_m"],
        "orange_min_dist_m": round(min_orange_dist, 3),
        "orange_clear": min_orange_dist > 0.35,
        "gate_passed": gate_passed,
        "gate_cross_err_m": gate_cross_err,
        "drum_end_err_m": drum_end_err,
        "drum_arrived": drum_end_err <= 1.2,
        "errors": summ["error_count"],
        "tasks_seen": summ["tasks_seen"],
        "session": sess,
    }


def run_one_seed(seed: int, out_dir: Path, port: int, domain: int, max_s: int, speed: float = 1.0) -> dict:
    truth = build_randomized_scene(seed)
    print(
        f"\n[bench] === Seed {seed} (speed={speed:.1f}x): gate={truth['gate']} orange={truth['orange']} "
        f"blue_drum={truth['blue_drum']} ===",
        flush=True,
    )
    env = dict(os.environ)
    env.setdefault("DISPLAY", ":1")
    env["STONEFISH_REALTIME_FACTOR"] = str(speed)
    proc = subprocess.Popen(
        [
            str(REPO / "start_workbench.sh"),
            "--no-browser",
            "--domain", str(domain),
            "--port", str(port),
            "--speed", str(speed),
            "--scenario", TMP_SCN_NAME,
        ],
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        env=env,
    )

    op = build_opener(ProxyHandler({}))
    base = f"http://127.0.0.1:{port}"
    run_dir: Path | None = None
    seen_running = False
    t0 = time.monotonic()

    try:
        # Wait for workbench HTTP up
        for _ in range(40):
            try:
                st = json.loads(op.open(base + "/api/state", timeout=2).read())
                rec = st.get("recording") or {}
                if rec.get("run_dir"):
                    run_dir = Path(rec["run_dir"])
                break
            except Exception:
                time.sleep(0.5)

        while (time.monotonic() - t0) < max_s:
            try:
                st = json.loads(op.open(base + "/api/state", timeout=2).read())
                tk = st.get("task") or {}
                rec = st.get("recording") or {}
                if rec.get("run_dir"):
                    run_dir = Path(rec["run_dir"])
                status = tk.get("status_name", "")
                if status == "RUNNING":
                    seen_running = True
                elif seen_running and status in ("DONE", "ERROR", "IDLE"):
                    break
            except Exception:
                pass
            time.sleep(2.5)
    finally:
        try:
            req = Request(base + "/api/record/stop", data=b"{}", method="POST")
            op.open(req, timeout=2).read()
        except Exception:
            pass
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=6.0)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
        subprocess.run([str(REPO / "start_workbench.sh"), "--stop"],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(1.5)

    if run_dir is None or not run_dir.is_dir():
        return {"seed": seed, "truth": truth, "gate_passed": False, "error": "no run_dir"}

    res = evaluate_run(run_dir, truth)
    sess = res.pop("session")
    trail = [fr["pose"]["map"][:3] for fr in sess["frames"] if (fr.get("pose") or {}).get("map")]
    png = session_io.render_trajectory_png_bytes(
        sess["scene"],
        trail,
        title=f"Seed {seed} | Gate={'PASS' if res['gate_passed'] else 'FAIL'} (err={res['gate_cross_err_m']}m) | Drum err={res['drum_end_err_m']}m",
        subtitle=f"Run {res['run_id']} | Dur={res['duration_s']}s | Orange min={res['orange_min_dist_m']}m",
        focus="mission",
    )
    (out_dir / f"seed_{seed:02d}.png").write_bytes(png)
    print(
        f"[bench] Seed {seed} DONE: gate={'PASS' if res['gate_passed'] else 'FAIL'} "
        f"(err={res['gate_cross_err_m']}m) | orange_min={res['orange_min_dist_m']}m | "
        f"drum_err={res['drum_end_err_m']}m | dur={res['duration_s']}s",
        flush=True,
    )
    return res


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--seeds", type=int, default=5)
    parser.add_argument("--port", type=int, default=8095)
    parser.add_argument("--domain", type=int, default=55)
    parser.add_argument("--max-s", type=int, default=300)
    parser.add_argument("--speed", type=float, default=1.0)
    args = parser.parse_args()

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = REPO / "youlong" / "benchmarks" / f"sauvc_2027_{stamp}"
    out_dir.mkdir(parents=True, exist_ok=True)

    results = []
    try:
        for s in range(args.seeds):
            results.append(run_one_seed(s, out_dir, args.port, args.domain, args.max_s, args.speed))
    finally:
        if TMP_SCN_PATH.exists():
            TMP_SCN_PATH.unlink()

    gate_ok = sum(1 for r in results if r.get("gate_passed"))
    orange_ok = sum(1 for r in results if r.get("orange_clear"))
    drum_ok = sum(1 for r in results if r.get("drum_arrived"))

    summary = {
        "total_seeds": len(results),
        "gate_pass_rate": f"{gate_ok}/{len(results)}",
        "orange_clear_rate": f"{orange_ok}/{len(results)}",
        "drum_arrive_rate": f"{drum_ok}/{len(results)}",
        "results": results,
    }
    (out_dir / "report.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")

    md = [
        f"# SAUVC 2027 Randomized Benchmark ({stamp})",
        "",
        f"- **Gate Pass Rate**: **{gate_ok}/{len(results)}**",
        f"- **Orange Clearance**: **{orange_ok}/{len(results)}**",
        f"- **Blue Drum Arrival (≤1.2m)**: **{drum_ok}/{len(results)}**",
        "",
        "| Seed | Gate Pos | Gate Pass | Gate Err (m) | Orange Min (m) | Blue Drum Pos | Drum Err (m) | Dur (s) |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for r in results:
        t = r.get("truth", {})
        md.append(
            f"| {r['seed']} | {t.get('gate')} | {'PASS' if r.get('gate_passed') else 'FAIL'} | "
            f"{r.get('gate_cross_err_m')} | {r.get('orange_min_dist_m')} | "
            f"{t.get('blue_drum')} | {r.get('drum_end_err_m')} | {r.get('duration_s')} |"
        )
    (out_dir / "report.md").write_text("\n".join(md) + "\n", encoding="utf-8")
    print("\n" + "\n".join(md), flush=True)
    print(f"\nSaved benchmark report to {out_dir}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
