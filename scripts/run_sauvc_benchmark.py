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


ENV_PRESETS = {
    "clear_default": {
        "jerlov": 0.0, "particles": False,
        "illuminance": 1200, "light_rgb": "1 .97 .91",
        "sun_az": 30, "sun_el": 65,
    },
    "light_turbid": {
        "jerlov": 0.20, "particles": False,
        "illuminance": 1200, "light_rgb": "1 .97 .91",
        "sun_az": 30, "sun_el": 65,
    },
    "mid_turbid": {
        "jerlov": 0.45, "particles": False,
        "illuminance": 1200, "light_rgb": "1 .97 .91",
        "sun_az": 30, "sun_el": 65,
    },
    "heavy_turbid": {
        "jerlov": 0.70, "particles": True,
        "illuminance": 1200, "light_rgb": "1 .97 .91",
        "sun_az": 30, "sun_el": 65,
    },
    "dim_cool_turbid": {
        "jerlov": 0.35, "particles": False,
        "illuminance": 250, "light_rgb": "0.72 0.90 1.0",
        "sun_az": 140, "sun_el": 25,
    },
    "bright_warm_turbid": {
        "jerlov": 0.35, "particles": False,
        "illuminance": 2600, "light_rgb": "1.0 0.84 0.62",
        "sun_az": 210, "sun_el": 82,
    },
}


def build_randomized_scene(seed: int, env_name: str = "") -> dict:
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

    # Perturb the 3 flares within ±1.0m of their nominal finals positions
    flares = {
        "flare_red": [round(36.0 + rng.uniform(-0.9, 0.9), 2), round(-5.0 + rng.uniform(-0.9, 0.9), 2)],
        "flare_yellow": [round(23.0 + rng.uniform(-0.9, 0.9), 2), round(-4.0 + rng.uniform(-0.9, 0.9), 2)],
        "flare_blue": [round(44.0 + rng.uniform(-0.9, 0.9), 2), round(-2.0 + rng.uniform(-0.9, 0.9), 2)],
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
        elif name in flares:
            fx, fy = flares[name]
            wt.set("xyz", f"{fx} {fy} {xyz[2]}")

    env_cfg = ENV_PRESETS.get(env_name) if env_name else None
    if env_cfg:
        water = root.find(".//ocean/water")
        if water is not None:
            water.set("jerlov", f"{env_cfg['jerlov']:.2f}")
        particles = root.find(".//ocean/particles")
        if particles is not None:
            particles.set("enabled", "true" if env_cfg["particles"] else "false")
        sun = root.find(".//atmosphere/sun")
        if sun is not None:
            sun.set("azimuth", str(env_cfg["sun_az"]))
            sun.set("elevation", str(env_cfg["sun_el"]))
        for light in root.findall(".//light"):
            if not light.get("name", "").startswith("ceiling_"):
                continue
            specs = light.find("specs")
            if specs is not None:
                specs.set("illuminance", str(env_cfg["illuminance"]))
            color = light.find("color")
            if color is not None:
                color.set("rgb", env_cfg["light_rgb"])

    ET.ElementTree(root).write(TMP_SCN_PATH, encoding="utf-8", xml_declaration=True)
    return {
        "seed": seed,
        "env": env_name or "clear_default",
        "gate": [gate_x, gate_y],
        "orange": [orange_x, orange_y],
        "blue_drum": [blue_x, -10.0],
        "flares": flares,
        "surfacing_square": [11.0, 5.5],
    }


def evaluate_run(run_dir: Path, truth: dict) -> dict:
    sess = session_io.load_session(run_dir, scene_override=TMP_SCN_PATH)
    summ = session_io.summarize_session(sess)
    frames = sess.get("frames") or []
    trail = [fr["pose"]["map"][:3] for fr in frames if (fr.get("pose") or {}).get("map")]

    ox, oy = truth["orange"]
    gx, gy = truth["gate"]
    bx, by = truth["blue_drum"]
    sqx, sqy = truth.get("surfacing_square", [11.0, 5.5])
    flares = truth.get("flares", {})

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

    # Blue drum: minimum 2D distance during the mission (AUV visits drum, drops ball, then leaves!)
    drum_min_err = round(min((math.hypot(p[0] - bx, p[1] - by) for p in trail), default=99.0), 3)
    log_path = run_dir / "sim_launch.log"
    log_txt = log_path.read_text(errors="ignore") if log_path.is_file() else ""
    drop_fired = "Beacon servo command sent" in log_txt
    disarms = log_txt.count("MCU unexpectedly DISARMED")

    # 3-Flare bumps: min 2D distance to each flare pole (<= 0.55m = hit)
    flare_dists = {}
    flare_hits = {}
    for fname, (fx, fy) in flares.items():
        d = round(min((math.hypot(p[0] - fx, p[1] - fy) for p in trail), default=99.0), 3)
        flare_dists[fname] = d
        flare_hits[fname] = d <= 0.55

    # Surfacing square: end pose inside 2x2m frame (|dx|<=1.0, |dy|<=1.0) & surfaced (z<=0.35m)
    end_pt = trail[-1] if trail else [0.0, 0.0, 9.9]
    sq_err = round(math.hypot(end_pt[0] - sqx, end_pt[1] - sqy), 3) if trail else 99.0
    surfaced_ok = bool(
        trail
        and abs(end_pt[0] - sqx) <= 1.0
        and abs(end_pt[1] - sqy) <= 1.0
        and end_pt[2] <= 0.35
    )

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
        "drum_end_err_m": drum_min_err,
        "drum_arrived": drum_min_err <= 0.60 and drop_fired,
        "drop_fired": drop_fired,
        "flare_dists": flare_dists,
        "flare_hits": flare_hits,
        "flares_hit_count": sum(1 for v in flare_hits.values() if v),
        "surfacing_err_m": sq_err,
        "end_z_m": round(end_pt[2], 3) if trail else None,
        "surfaced_ok": surfaced_ok,
        "disarms": disarms,
        "errors": summ["error_count"],
        "tasks_seen": summ["tasks_seen"],
        "session": sess,
    }


def run_one_seed(
    seed: int,
    out_dir: Path,
    port: int,
    domain: int,
    max_s: int,
    speed: float = 1.0,
    env_name: str = "",
) -> dict:
    truth = build_randomized_scene(seed, env_name=env_name)
    env_label = env_name or "clear_default"
    print(
        f"\n[bench] === Seed {seed} [{env_label}] (speed={speed:.1f}x): gate={truth['gate']} orange={truth['orange']} "
        f"blue_drum={truth['blue_drum']} ===",
        flush=True,
    )
    env = dict(os.environ)
    env.setdefault("DISPLAY", ":1")
    env["STONEFISH_REALTIME_FACTOR"] = str(speed)
    proc = subprocess.Popen(
        [
            str(REPO / "start_workbench.sh"),
            "--auto-run",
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
    png_name = f"seed_{seed:02d}_{env_label}.png" if env_name else f"seed_{seed:02d}.png"
    png = session_io.render_trajectory_png_bytes(
        sess["scene"],
        trail,
        title=(
            f"Seed {seed} [{env_label}] | Gate={'PASS' if res['gate_passed'] else 'FAIL'}({res['gate_cross_err_m']}m) "
            f"| Drum={res['drum_end_err_m']}m | Flares={res['flares_hit_count']}/3 "
            f"| Surf={'PASS' if res['surfaced_ok'] else 'FAIL'}"
        ),
        subtitle=f"Run {res['run_id']} | Dur={res['duration_s']}s | Orange={res['orange_min_dist_m']}m | Disarms={res['disarms']}",
        focus="mission",
    )
    (out_dir / png_name).write_bytes(png)
    fd = res.get("flare_dists", {})
    print(
        f"[bench] Seed {seed} [{env_label}] DONE: gate={'PASS' if res['gate_passed'] else 'FAIL'}({res['gate_cross_err_m']}m) "
        f"| orange={res['orange_min_dist_m']}m | drum={res['drum_end_err_m']}m(drop={res['drop_fired']}) "
        f"| flares R={fd.get('flare_red')} Y={fd.get('flare_yellow')} B={fd.get('flare_blue')} ({res['flares_hit_count']}/3) "
        f"| surf={'PASS' if res['surfaced_ok'] else 'FAIL'}({res['surfacing_err_m']}m, z={res['end_z_m']}m) "
        f"| dur={res['duration_s']}s",
        flush=True,
    )
    return res


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--seeds", type=int, default=5)
    parser.add_argument("--port", type=int, default=8095)
    parser.add_argument("--domain", type=int, default=55)
    parser.add_argument("--max-s", type=int, default=850)
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--seed-list", type=str, default="",
                        help="逗号分隔的种子列表（如 2,4,5），优先于 --seeds")
    parser.add_argument("--env-presets", type=str, default="",
                        help=f"逗号分隔的水质/光照预设（可选：{','.join(ENV_PRESETS)}）")
    args = parser.parse_args()
    seed_list = ([int(s) for s in args.seed_list.split(",") if s.strip()]
                 if args.seed_list else list(range(args.seeds)))
    env_list = ([e.strip() for e in args.env_presets.split(",") if e.strip()]
                if args.env_presets else [""])
    unknown_envs = [e for e in env_list if e and e not in ENV_PRESETS]
    if unknown_envs:
        raise SystemExit(f"Unknown env presets: {unknown_envs}. Valid: {list(ENV_PRESETS)}")

    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_dir = REPO / "youlong" / "benchmarks" / f"sauvc_2027_{stamp}"
    out_dir.mkdir(parents=True, exist_ok=True)

    results = []
    try:
        for env_name in env_list:
            for s in seed_list:
                results.append(
                    run_one_seed(s, out_dir, args.port, args.domain, args.max_s, args.speed, env_name=env_name)
                )
    finally:
        if TMP_SCN_PATH.exists():
            TMP_SCN_PATH.unlink()

    gate_ok = sum(1 for r in results if r.get("gate_passed"))
    orange_ok = sum(1 for r in results if r.get("orange_clear"))
    drum_ok = sum(1 for r in results if r.get("drum_arrived"))
    flares_3_ok = sum(1 for r in results if r.get("flares_hit_count", 0) == 3)
    flares_total = sum(r.get("flares_hit_count", 0) for r in results)
    surf_ok = sum(1 for r in results if r.get("surfaced_ok"))

    summary = {
        "total_seeds": len(results),
        "orange_clear_rate": f"{orange_ok}/{len(results)}",
        "gate_pass_rate": f"{gate_ok}/{len(results)}",
        "drum_drop_rate": f"{drum_ok}/{len(results)}",
        "flares_all3_rate": f"{flares_3_ok}/{len(results)}",
        "flares_total_hits": f"{flares_total}/{len(results)*3}",
        "surfacing_rate": f"{surf_ok}/{len(results)}",
        "results": results,
    }
    (out_dir / "report.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding="utf-8")

    md = [
        f"# SAUVC 2027 Full-Mission Randomized Benchmark ({stamp})",
        "",
        f"- **Orange Clearance**: **{orange_ok}/{len(results)}**",
        f"- **Gate Pass Rate**: **{gate_ok}/{len(results)}**",
        f"- **Blue Drum Drop (≤0.6m + Servo)**: **{drum_ok}/{len(results)}**",
        f"- **3-Flare Bumps (R/Y/B ≤0.55m)**: **{flares_total}/{len(results)*3}** (All-3: **{flares_3_ok}/{len(results)}**)",
        f"- **Surfacing Square (2×2m, z≤0.35m)**: **{surf_ok}/{len(results)}**",
        "",
        "| Seed | Env | Orange (m) | Gate | Drum (m) | Flares R/Y/B (m) | Surfacing (m, z) | Disarms | Dur (s) |",
        "|---|---|---|---|---|---|---|---|---|",
    ]
    for r in results:
        fd = r.get("flare_dists", {})
        fl_str = f"{fd.get('flare_red')}/{fd.get('flare_yellow')}/{fd.get('flare_blue')} ({r.get('flares_hit_count')}/3)"
        sf_str = f"{'PASS' if r.get('surfaced_ok') else 'FAIL'} ({r.get('surfacing_err_m')}m, z={r.get('end_z_m')})"
        env_label = (r.get("truth") or {}).get("env", "clear_default")
        md.append(
            f"| {r['seed']} | {env_label} | {r.get('orange_min_dist_m')} | "
            f"{'PASS' if r.get('gate_passed') else 'FAIL'} ({r.get('gate_cross_err_m')}) | "
            f"{r.get('drum_end_err_m')} ({'✅' if r.get('drum_arrived') else '❌'}) | "
            f"{fl_str} | {sf_str} | {r.get('disarms')} | {r.get('duration_s')} |"
        )
    (out_dir / "report.md").write_text("\n".join(md) + "\n", encoding="utf-8")
    print("\n" + "\n".join(md), flush=True)
    print(f"\nSaved benchmark report to {out_dir}", flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
