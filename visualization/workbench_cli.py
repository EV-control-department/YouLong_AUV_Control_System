#!/usr/bin/env python3
"""Headless CLI for YouLong AUV Workbench (recording, replay analysis, exports).

Designed for both human terminal workflows and automated / AI-agent debugging
without requiring a browser or X11 display.

Examples::

    # List recorded runs in youlong/runs/
    python3 visualization/workbench_cli.py list

    # Summarize latest run (pose bounds, distance, tasks, per-node warn/error)
    python3 visualization/workbench_cli.py inspect latest
    python3 visualization/workbench_cli.py inspect latest --json

    # Slice per-node logs from a saved workbench run, rosbag2, or legacy sim.log
    python3 visualization/workbench_cli.py logs latest --node task_runner --level INFO
    python3 visualization/workbench_cli.py logs latest --level ERROR

    # Export headless 2D trajectory PNG & CSV (no display needed)
    python3 visualization/workbench_cli.py export-plot latest -o traj.png
    python3 visualization/workbench_cli.py export-csv latest -o traj.csv

    # Headless ROS 2 live recording (session.jsonl + optional rosbag2)
    python3 visualization/workbench_cli.py record --duration 60 --rosbag

    # Headless live per-node /rosout tail
    python3 visualization/workbench_cli.py live-logs --node task_runner --duration 30
"""

from __future__ import annotations

import argparse
import json
import sys
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Optional

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from scene_parser import parse_scene  # noqa: E402
from session_io import (  # noqa: E402
    DEFAULT_RUNS_ROOT,
    DEFAULT_SCENE,
    LEVEL_BY_NAME,
    discover_runs,
    export_logs_text,
    export_trajectory_csv,
    load_session,
    normalize_node_name,
    render_trajectory_png_bytes,
    resolve_run_path,
    summarize_session,
)


def _parse_level(val: str) -> int:
    if not val:
        return 0
    if val.isdigit():
        return int(val)
    return LEVEL_BY_NAME.get(val.strip().upper(), 0)


def cmd_list(args: argparse.Namespace) -> int:
    runs = discover_runs(args.runs_dir, limit=args.limit)
    if args.json:
        print(json.dumps(runs, ensure_ascii=False, indent=2))
        return 0
    if not runs:
        print(f"No runs found in {args.runs_dir}")
        return 0
    print(f"{'RUN ID':<32} {'KIND':<11} {'BAG':<4} {'DUR(s)':>7} {'SIZE(KB)':>9}  {'SCENE'}")
    print("-" * 88)
    for r in runs:
        dur = f"{r['duration_s']:.1f}" if r.get("duration_s") is not None else "-"
        bag = "yes" if r.get("has_rosbag") else "-"
        print(
            f"{r['id']:<32} {r['kind']:<11} {bag:<4} {dur:>7} {r['size_kb']:>9.1f}  "
            f"{r.get('scene_name') or '-'}"
        )
    return 0


def cmd_inspect(args: argparse.Namespace) -> int:
    path = resolve_run_path(args.run, args.runs_dir)
    sess = load_session(path, scene_override=args.scene)
    summ = summarize_session(sess)
    if args.json:
        print(json.dumps(summ, ensure_ascii=False, indent=2))
        return 0

    print(f"Run ID      : {summ['id']} ({summ['kind']})")
    print(f"Path        : {summ['path']}")
    print(f"Scene       : {summ['scene_name']}")
    print(f"Duration    : {summ['duration_s']} s | Frames: {summ['frame_count']} | Logs: {summ['log_count']}")
    print(f"Distance XY : {summ['distance_xy_m']} m")
    if summ["start_map"] and summ["end_map"]:
        print(f"Start (map) : {summ['start_map']}")
        print(f"End   (map) : {summ['end_map']}")
        print(f"Bounds(map) : X={summ['bounds_map']['x']} Y={summ['bounds_map']['y']} Z={summ['bounds_map']['z']}")
    print(f"Tasks seen  : {', '.join(summ['tasks_seen']) or '(none)'}")
    print(f"Alerts      : {summ['warn_count']} WARN, {summ['error_count']} ERROR")
    if summ["nodes"]:
        print("\nPer-node log counts:")
        for n in summ["nodes"]:
            print(
                f"  - {n['name']:<24} total={n['total']:<5} warn={n['warns']:<4} err={n['errors']}"
            )
    if summ["first_errors"]:
        print("\nFirst errors:")
        for e in summ["first_errors"]:
            print(f"  [+{e['t']:06.2f}s] [{e['node']}] {e['msg']}")
    return 0


def cmd_logs(args: argparse.Namespace) -> int:
    path = resolve_run_path(args.run, args.runs_dir)
    sess = load_session(path, scene_override=args.scene)
    text = export_logs_text(
        sess["logs"],
        node=args.node or "__all__",
        min_level=_parse_level(args.level),
        q=args.grep or "",
        since_s=args.since_s,
        until_s=args.until_s,
    )
    lines = text.splitlines()
    if args.tail and args.tail > 0 and len(lines) > args.tail:
        lines = lines[-args.tail:]
    out = "\n".join(lines) + ("\n" if lines else "")
    if args.output:
        Path(args.output).write_text(out, encoding="utf-8")
        print(f"Wrote {len(lines)} lines to {args.output}")
    else:
        sys.stdout.write(out)
    return 0


def cmd_export_csv(args: argparse.Namespace) -> int:
    path = resolve_run_path(args.run, args.runs_dir)
    sess = load_session(path, scene_override=args.scene)
    csv_text = export_trajectory_csv(sess["frames"])
    out_path = Path(args.output)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(csv_text, encoding="utf-8")
    print(f"Wrote {len(sess['frames'])} pose rows to {out_path}")
    return 0


def cmd_export_plot(args: argparse.Namespace) -> int:
    path = resolve_run_path(args.run, args.runs_dir)
    sess = load_session(path, scene_override=args.scene)
    trail = [
        fr["pose"]["map"][:3]
        for fr in sess["frames"]
        if (fr.get("pose") or {}).get("map")
    ]
    summ = summarize_session(sess)
    png = render_trajectory_png_bytes(
        sess["scene"],
        trail,
        title=f"Run {sess['id']} ({summ['scene_name']})",
        subtitle=(
            f"Duration: {summ['duration_s']}s | Distance: {summ['distance_xy_m']}m | "
            f"Tasks: {', '.join(summ['tasks_seen']) or 'none'} | Errors: {summ['error_count']}"
        ),
        focus=args.focus,
    )
    out_path = Path(args.output)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(png)
    print(f"Wrote trajectory PNG ({len(trail)} pts, {len(png)} bytes) to {out_path}")
    return 0


def cmd_record(args: argparse.Namespace) -> int:
    import workbench as wb

    if not wb.ROS_AVAILABLE and not args.demo:
        print("ERROR: ROS 2 is not sourced. Source /opt/ros/jazzy/setup.bash and workspace setups, or pass --demo.",
              file=sys.stderr)
        return 2

    scene_path = args.scene or DEFAULT_SCENE
    scene = parse_scene(scene_path)
    out_dir = args.out
    if out_dir is None:
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        out_dir = args.runs_dir / f"workbench_{stamp}"

    hub = wb.WorkbenchHub(
        scene,
        scene_path=scene_path,
        launch_log=args.launch_log,
        runs_root=args.runs_dir,
        record_dir=out_dir,
        record_rosbag=args.rosbag,
    )

    ros_node = None
    executor = None
    if args.demo:
        hub.start_demo()
    else:
        wb.rclpy.init(args=None)
        ros_node = wb.WorkbenchRosNode(hub)
        executor = wb.MultiThreadedExecutor(num_threads=2)
        executor.add_node(ros_node)
        threading.Thread(target=executor.spin, daemon=True).start()

    print(
        f"[workbench-cli] Recording to {out_dir} "
        f"(rosbag={args.rosbag}, duration={args.duration or 'until Ctrl+C'})",
        flush=True,
    )
    t0 = time.monotonic()
    try:
        while True:
            if args.duration and (time.monotonic() - t0) >= args.duration:
                break
            time.sleep(0.25)
    except KeyboardInterrupt:
        pass
    finally:
        st = hub.stop_recording()
        hub.stop()
        if executor is not None:
            executor.shutdown()
        if ros_node is not None:
            ros_node.destroy_node()
        if wb.ROS_AVAILABLE and wb.rclpy.ok():
            wb.rclpy.shutdown()
        print(f"[workbench-cli] Saved: {json.dumps(st, ensure_ascii=False)}", flush=True)
    return 0


def cmd_live_logs(args: argparse.Namespace) -> int:
    import workbench as wb

    if not wb.ROS_AVAILABLE:
        print("ERROR: ROS 2 is not sourced.", file=sys.stderr)
        return 2

    target_node = normalize_node_name(args.node) if args.node and args.node != "__all__" else "__all__"
    min_lvl = _parse_level(args.level)
    needle = (args.grep or "").strip().lower()

    hub = wb.WorkbenchHub(parse_scene(DEFAULT_SCENE))

    def _printer(entry: dict) -> None:
        if target_node != "__all__" and entry["node"] != target_node:
            return
        if min_lvl and entry["level"] < min_lvl:
            return
        if needle and needle not in entry["msg"].lower():
            return
        print(
            f"[{entry['ts_str']}] [{entry['level_name']:<5}] [{entry['node']}] {entry['msg']}",
            flush=True,
        )

    hub.logs.set_append_hook(_printer)
    wb.rclpy.init(args=None)
    ros_node = wb.WorkbenchRosNode(hub)
    executor = wb.MultiThreadedExecutor(num_threads=2)
    executor.add_node(ros_node)
    threading.Thread(target=executor.spin, daemon=True).start()

    t0 = time.monotonic()
    try:
        while True:
            if args.duration and (time.monotonic() - t0) >= args.duration:
                break
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    finally:
        hub.stop()
        executor.shutdown()
        ros_node.destroy_node()
        if wb.rclpy.ok():
            wb.rclpy.shutdown()
    return 0


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="workbench_cli.py",
        description="Headless CLI for YouLong AUV Workbench (record / inspect / replay logs / export plots)",
    )
    p.add_argument("--runs-dir", type=Path, default=DEFAULT_RUNS_ROOT,
                   help="Directory of saved runs (default: youlong/runs)")
    sub = p.add_subparsers(dest="cmd", required=True)

    sp_list = sub.add_parser("list", help="List recorded runs")
    sp_list.add_argument("--limit", type=int, default=30)
    sp_list.add_argument("--json", action="store_true")
    sp_list.set_defaults(func=cmd_list)

    sp_ins = sub.add_parser("inspect", help="Summarize a saved run (or 'latest')")
    sp_ins.add_argument("run", help="Run ID, path, or 'latest'")
    sp_ins.add_argument("--scene", type=Path, default=None)
    sp_ins.add_argument("--json", action="store_true")
    sp_ins.set_defaults(func=cmd_inspect)

    sp_logs = sub.add_parser("logs", help="Filter & print per-node logs from a saved run")
    sp_logs.add_argument("run", help="Run ID, path, or 'latest'")
    sp_logs.add_argument("--node", default="__all__", help="Node name (or __all__)")
    sp_logs.add_argument("--level", default="", help="Min level: DEBUG/INFO/WARN/ERROR")
    sp_logs.add_argument("--grep", default="", help="Case-insensitive keyword filter")
    sp_logs.add_argument("--since-s", type=float, default=None)
    sp_logs.add_argument("--until-s", type=float, default=None)
    sp_logs.add_argument("--tail", type=int, default=0, help="Show last N matching lines")
    sp_logs.add_argument("--scene", type=Path, default=None)
    sp_logs.add_argument("-o", "--output", default="", help="Write filtered logs to file")
    sp_logs.set_defaults(func=cmd_logs)

    sp_csv = sub.add_parser("export-csv", help="Export trajectory CSV from a saved run")
    sp_csv.add_argument("run", help="Run ID, path, or 'latest'")
    sp_csv.add_argument("-o", "--output", required=True, help="Output CSV path")
    sp_csv.add_argument("--scene", type=Path, default=None)
    sp_csv.set_defaults(func=cmd_export_csv)

    sp_plt = sub.add_parser("export-plot", help="Export headless 2D trajectory PNG")
    sp_plt.add_argument("run", help="Run ID, path, or 'latest'")
    sp_plt.add_argument("-o", "--output", required=True, help="Output PNG path")
    sp_plt.add_argument("--scene", type=Path, default=None)
    sp_plt.add_argument("--focus", choices=("mission", "full"), default="mission")
    sp_plt.set_defaults(func=cmd_export_plot)

    sp_rec = sub.add_parser("record", help="Headless ROS 2 session recorder")
    sp_rec.add_argument("--out", type=Path, default=None, help="Output run directory")
    sp_rec.add_argument("--scene", type=Path, default=DEFAULT_SCENE)
    sp_rec.add_argument("--duration", type=float, default=0.0, help="Seconds (0=until Ctrl+C)")
    sp_rec.add_argument("--rosbag", action="store_true", help="Also run ros2 bag record")
    sp_rec.add_argument("--launch-log", type=Path, default=None)
    sp_rec.add_argument("--demo", action="store_true", help="Record synthetic demo session")
    sp_rec.set_defaults(func=cmd_record)

    sp_live = sub.add_parser("live-logs", help="Headless live per-node /rosout tail")
    sp_live.add_argument("--node", default="__all__")
    sp_live.add_argument("--level", default="INFO")
    sp_live.add_argument("--grep", default="")
    sp_live.add_argument("--duration", type=float, default=0.0)
    sp_live.set_defaults(func=cmd_live_logs)

    return p


def main(argv: Optional[list[str]] = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    raise SystemExit(main())
