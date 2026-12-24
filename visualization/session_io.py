#!/usr/bin/env python3
"""Session recording, replay loading (JSONL / rosbag2 / legacy logs), and exports.

Pure Python core with optional ROS 2 / rosbag2_py / matplotlib integrations so
the same module powers:
  * ``visualization/workbench.py`` (Live + Replay web workbench)
  * ``visualization/workbench_cli.py`` (headless CLI for terminal / agent use)
"""

from __future__ import annotations

import csv
import io
import json
import math
import os
import re
import shutil
import subprocess
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Any, Optional

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
if str(HERE) not in sys.path if "sys" in globals() else False:
    pass

import sys  # noqa: E402

if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from scene_parser import odom_to_map, parse_scene  # noqa: E402

DEFAULT_RUNS_ROOT = REPO / "youlong" / "runs"
DEFAULT_SCENE = (
    REPO / "workspace_sim" / "src" / "stonefish_ros2" / "Data" / "sauvc_2027_finals.scn"
)

# Lightweight topics recorded when rosbag2 recording is enabled (excludes raw
# uncompressed camera images so bags stay compact and do not stall Stonefish).
DEFAULT_ROSBAG_TOPICS = (
    "/rosout",
    "/basic_motion/pose_info",
    "/perception/objects",
    "/perception/detection/front_left",
    "/perception/detection/front_right",
    "/perception/detection/down_left",
    "/perception/detection/down_right",
    "/task/status",
    "/zit6/state/status",
    "/hw/indicator_status",
)

LEVEL_DEBUG = 10
LEVEL_INFO = 20
LEVEL_WARN = 30
LEVEL_ERROR = 40
LEVEL_FATAL = 50

LEVEL_NAMES = {
    LEVEL_DEBUG: "DEBUG",
    LEVEL_INFO: "INFO",
    LEVEL_WARN: "WARN",
    LEVEL_ERROR: "ERROR",
    LEVEL_FATAL: "FATAL",
}

LEVEL_BY_NAME = {
    "DEBUG": LEVEL_DEBUG,
    "INFO": LEVEL_INFO,
    "WARN": LEVEL_WARN,
    "WARNING": LEVEL_WARN,
    "ERROR": LEVEL_ERROR,
    "ERR": LEVEL_ERROR,
    "FATAL": LEVEL_FATAL,
    "CRITICAL": LEVEL_FATAL,
}

TASK_STATUS_NAMES = {
    0: "IDLE",
    1: "RUNNING",
    2: "PAUSED",
    3: "DONE",
    4: "ERROR",
}

CONTROL_LEVEL_NAMES = {
    0: "NONE",
    1: "POS",
    2: "VEL",
    3: "FORCE",
}

_ANSI_RE = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
_PREFIX_PROC_RE = re.compile(r"^\[([A-Za-z0-9_.\-]+?)(?:-\d+)?\]\s*(.*)$")
_LAUNCH_META_RE = re.compile(
    r"^\[(DEBUG|INFO|WARN|WARNING|ERROR|FATAL)\]\s+\[([A-Za-z0-9_.\-]+?)(?:-\d+)?\]:\s*(.*)$"
)
_INNER_RCL_RE = re.compile(
    r"^\[(DEBUG|INFO|WARN|WARNING|ERROR|FATAL)\]\s+\[([0-9.]+)\]\s+\[([^\]]+)\]:\s*(.*)$"
)
_SIMPLE_LEVEL_RE = re.compile(r"^\[(DEBUG|INFO|WARN|WARNING|ERROR|FATAL)\]\s*:?\s*(.*)$")


def normalize_node_name(name: str) -> str:
    cleaned = (name or "").strip().lstrip("/")
    if not cleaned:
        return "launch"
    cleaned = re.sub(r"-\d+$", "", cleaned)
    if cleaned.startswith("stonefish_simulator"):
        return "stonefish_simulator"
    return cleaned


def fmt_ts(epoch_s: float) -> str:
    try:
        return datetime.fromtimestamp(float(epoch_s)).strftime("%H:%M:%S.%f")[:-3]
    except Exception:  # noqa: BLE001
        return "00:00:00.000"


def parse_launch_log_line(raw_line: str, last_node: str = "launch") -> Optional[dict]:
    """Parse one line from ``ros2 launch`` stdout/stderr into a structured entry."""
    line = _ANSI_RE.sub("", raw_line).rstrip("\r\n")
    if not line.strip():
        return None

    node = last_node
    level = LEVEL_INFO
    msg = line
    ts: Optional[float] = None
    is_rcl_formatted = False

    m_meta = _LAUNCH_META_RE.match(line)
    if m_meta:
        level = LEVEL_BY_NAME.get(m_meta.group(1).upper(), LEVEL_INFO)
        node = normalize_node_name(m_meta.group(2))
        msg = m_meta.group(3).strip()
    else:
        m_proc = _PREFIX_PROC_RE.match(line)
        if m_proc:
            candidate = m_proc.group(1)
            rest = m_proc.group(2)
            if candidate.upper() in LEVEL_BY_NAME:
                level = LEVEL_BY_NAME[candidate.upper()]
                msg = rest.strip()
            else:
                node = normalize_node_name(candidate)
                msg = rest
                m_rcl = _INNER_RCL_RE.match(rest)
                if m_rcl:
                    level = LEVEL_BY_NAME.get(m_rcl.group(1).upper(), LEVEL_INFO)
                    try:
                        ts = float(m_rcl.group(2))
                    except ValueError:
                        ts = None
                    rcl_node = normalize_node_name(m_rcl.group(3))
                    if rcl_node:
                        node = rcl_node
                    msg = m_rcl.group(4)
                    is_rcl_formatted = True
                else:
                    m_lvl = _SIMPLE_LEVEL_RE.match(rest)
                    if m_lvl:
                        level = LEVEL_BY_NAME.get(m_lvl.group(1).upper(), LEVEL_INFO)
                        msg = m_lvl.group(2)

    low = msg.lower()
    if level < LEVEL_ERROR and (
        "traceback (most recent call last)" in low
        or "error:" in low
        or "exception:" in low
        or "fatal" in low
        or "segmentation fault" in low
    ):
        level = LEVEL_ERROR
    elif level < LEVEL_WARN and ("warning:" in low or "[warn]" in low):
        level = LEVEL_WARN

    return {
        "node": node,
        "level": level,
        "msg": msg,
        "ts": ts,
        "is_rcl": is_rcl_formatted,
    }


# ---------------------------------------------------------------------------
# Session Recorder (JSONL + optional ros2 bag subprocess)
# ---------------------------------------------------------------------------
class SessionRecorder:
    """Writes a replayable workbench session bundle to ``run_dir``."""

    def __init__(
        self,
        run_dir: Path,
        *,
        scene_path: Optional[Path] = None,
        ros_domain_id: str = "0",
        record_rosbag: bool = False,
        rosbag_topics: tuple[str, ...] = DEFAULT_ROSBAG_TOPICS,
        pose_hz: float = 10.0,
        objects_hz: float = 5.0,
    ):
        self.run_dir = Path(run_dir)
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self.scene_path = Path(scene_path) if scene_path else DEFAULT_SCENE
        self.ros_domain_id = str(ros_domain_id)
        self.pose_interval = 1.0 / max(1.0, float(pose_hz))
        self.objects_interval = 1.0 / max(0.5, float(objects_hz))

        self._lock = threading.Lock()
        self._active = True
        self._started_wall = time.time()
        self._started_mono = time.monotonic()
        self._last_pose_t = -1e9
        self._last_obj_t = -1e9
        self._counts = {"pose": 0, "objects": 0, "task": 0, "zit": 0, "log": 0}
        self._jsonl_path = self.run_dir / "session.jsonl"
        self._meta_path = self.run_dir / "meta.json"
        self._fh = self._jsonl_path.open("a", encoding="utf-8", buffering=1)
        self._bag_proc: Optional[subprocess.Popen] = None
        self._bag_dir: Optional[Path] = None

        if record_rosbag and shutil.which("ros2"):
            self._start_rosbag(rosbag_topics)

        self._write_meta(running=True)

    @property
    def active(self) -> bool:
        return self._active

    def _start_rosbag(self, topics: tuple[str, ...]) -> None:
        bag_dir = self.run_dir / "rosbag2"
        if bag_dir.exists():
            bag_dir = self.run_dir / f"rosbag2_{int(time.time())}"
        cmd = ["ros2", "bag", "record", "-o", str(bag_dir), *topics]
        env = dict(os.environ)
        env["ROS_DOMAIN_ID"] = self.ros_domain_id
        try:
            log_fh = (self.run_dir / "rosbag_record.log").open("a", encoding="utf-8")
            self._bag_proc = subprocess.Popen(
                cmd,
                stdout=log_fh,
                stderr=subprocess.STDOUT,
                env=env,
            )
            self._bag_dir = bag_dir
        except Exception:  # noqa: BLE001
            self._bag_proc = None
            self._bag_dir = None

    def _rel_t(self) -> float:
        return round(max(0.0, time.monotonic() - self._started_mono), 3)

    def _emit(self, kind: str, data: dict, ts: Optional[float] = None) -> None:
        if not self._active:
            return
        rec = {
            "t": self._rel_t(),
            "ts": round(time.time() if ts is None else float(ts), 3),
            "kind": kind,
            "data": data,
        }
        line = json.dumps(rec, ensure_ascii=False, separators=(",", ":")) + "\n"
        with self._lock:
            if not self._active or self._fh.closed:
                return
            self._fh.write(line)
            self._counts[kind] = self._counts.get(kind, 0) + 1

    def record_pose(self, pose: dict) -> None:
        now = time.monotonic()
        if now - self._last_pose_t < self.pose_interval:
            return
        self._last_pose_t = now
        compact = {k: v for k, v in pose.items() if k != "recv"}
        self._emit("pose", compact)

    def record_objects(self, objects: list[dict]) -> None:
        now = time.monotonic()
        if now - self._last_obj_t < self.objects_interval:
            return
        self._last_obj_t = now
        self._emit("objects", {"items": objects})

    def record_task(self, task: dict) -> None:
        self._emit("task", task)

    def record_zit(self, zit: dict) -> None:
        self._emit("zit", zit)

    def record_log(self, entry: dict) -> None:
        self._emit(
            "log",
            {
                "seq": entry.get("seq"),
                "node": entry.get("node"),
                "level": entry.get("level"),
                "level_name": entry.get("level_name"),
                "msg": entry.get("msg"),
                "source": entry.get("source"),
            },
            ts=entry.get("ts"),
        )

    def _write_meta(self, *, running: bool) -> None:
        meta = {
            "format": "youlong_workbench_v1",
            "run_id": self.run_dir.name,
            "scene": str(self.scene_path),
            "scene_name": self.scene_path.name,
            "ros_domain_id": self.ros_domain_id,
            "started_at": round(self._started_wall, 3),
            "started_iso": datetime.fromtimestamp(self._started_wall).isoformat(
                timespec="seconds"
            ),
            "ended_at": None if running else round(time.time(), 3),
            "duration_s": round(max(0.0, time.monotonic() - self._started_mono), 2),
            "running": running,
            "has_rosbag": self._bag_dir is not None,
            "rosbag_dir": str(self._bag_dir.name) if self._bag_dir else None,
            "counts": dict(self._counts),
        }
        try:
            self._meta_path.write_text(
                json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8"
            )
        except OSError:
            pass

    def status(self) -> dict:
        return {
            "active": self._active,
            "run_id": self.run_dir.name,
            "run_dir": str(self.run_dir),
            "duration_s": round(max(0.0, time.monotonic() - self._started_mono), 1),
            "has_rosbag": self._bag_proc is not None and self._bag_proc.poll() is None,
            "counts": dict(self._counts),
        }

    def stop(self) -> dict:
        with self._lock:
            if not self._active:
                return self.status()
            self._active = False
            try:
                self._fh.flush()
                self._fh.close()
            except OSError:
                pass
        if self._bag_proc is not None and self._bag_proc.poll() is None:
            try:
                self._bag_proc.terminate()
                self._bag_proc.wait(timeout=4.0)
            except Exception:  # noqa: BLE001
                try:
                    self._bag_proc.kill()
                except Exception:  # noqa: BLE001
                    pass
        self._write_meta(running=False)
        return self.status()


# ---------------------------------------------------------------------------
# Run discovery & multi-format session loader
# ---------------------------------------------------------------------------
def _detect_scene_from_text(text: str) -> Path:
    if "sauvc_2027" in text:
        cand = REPO / "workspace_sim/src/stonefish_ros2/Data/sauvc_2027_finals.scn"
        if cand.is_file():
            return cand
    if "sauvc_2026" in text:
        cand = REPO / "workspace_sim/src/stonefish_ros2/Data/sauvc_2026_finals.scn"
        if cand.is_file():
            return cand
    if "wuurc" in text:
        cand = REPO / "workspace_sim/src/stonefish_ros2/Data/wuurc_murc_2026_auv.scn"
        if cand.is_file():
            return cand
    return DEFAULT_SCENE


def _dir_size_kb(path: Path) -> float:
    total = 0
    if path.is_file():
        return round(path.stat().st_size / 1024.0, 1)
    for p in path.rglob("*"):
        if p.is_file():
            try:
                total += p.stat().st_size
            except OSError:
                pass
    return round(total / 1024.0, 1)


def discover_runs(runs_root: Path = DEFAULT_RUNS_ROOT, limit: int = 80) -> list[dict]:
    """List saved workbench sessions, rosbag2 dirs, and legacy log runs."""
    root = Path(runs_root)
    if not root.is_dir():
        return []

    rows: list[dict] = []
    for entry in root.iterdir():
        if not entry.is_dir():
            continue
        session_jsonl = entry / "session.jsonl"
        meta_json = entry / "meta.json"
        rosbag_meta = entry / "metadata.yaml"
        nested_bag = entry / "rosbag2" / "metadata.yaml"
        log_files = [
            p for p in entry.glob("*.log") if p.is_file() and p.stat().st_size > 0
        ]

        kind = ""
        meta: dict[str, Any] = {}
        if session_jsonl.is_file():
            kind = "workbench"
            if meta_json.is_file():
                try:
                    meta = json.loads(meta_json.read_text(encoding="utf-8"))
                except Exception:  # noqa: BLE001
                    meta = {}
        elif rosbag_meta.is_file():
            kind = "rosbag2"
        elif log_files:
            kind = "legacy_log"
        else:
            continue

        mtime = entry.stat().st_mtime
        rows.append(
            {
                "id": entry.name,
                "path": str(entry),
                "kind": kind,
                "has_trajectory": kind in ("workbench", "rosbag2"),
                "has_rosbag": rosbag_meta.is_file() or nested_bag.is_file(),
                "scene_name": meta.get("scene_name") or "",
                "duration_s": meta.get("duration_s"),
                "counts": meta.get("counts") or {},
                "size_kb": _dir_size_kb(entry),
                "mtime": round(mtime, 1),
                "created": datetime.fromtimestamp(mtime).strftime("%Y-%m-%d %H:%M:%S"),
            }
        )

    rows.sort(key=lambda r: r["mtime"], reverse=True)
    return rows[:limit]


def resolve_run_path(
    run_ref: str, runs_root: Path = DEFAULT_RUNS_ROOT
) -> Path:
    """Resolve ``latest``, a run ID inside ``youlong/runs/``, or an explicit path."""
    if run_ref == "latest":
        runs = discover_runs(runs_root, limit=1)
        if not runs:
            raise FileNotFoundError(f"No runs found in {runs_root}")
        return Path(runs[0]["path"])
    direct = Path(run_ref)
    if direct.exists():
        return direct.resolve()
    candidate = Path(runs_root) / run_ref
    if candidate.exists():
        return candidate.resolve()
    raise FileNotFoundError(f"Run not found: {run_ref}")


def _build_node_stats(logs: list[dict]) -> list[dict]:
    stats: dict[str, dict[str, Any]] = {}
    for e in logs:
        name = e["node"]
        st = stats.get(name)
        if st is None:
            st = {
                "name": name,
                "total": 0,
                "warns": 0,
                "errors": 0,
                "last_ts": e.get("ts"),
                "last_ts_str": e.get("ts_str", ""),
                "last_level": e.get("level", LEVEL_INFO),
                "last_msg": "",
                "online": False,
            }
            stats[name] = st
        st["total"] += 1
        lvl = int(e.get("level", LEVEL_INFO))
        if lvl == LEVEL_WARN:
            st["warns"] += 1
        elif lvl >= LEVEL_ERROR:
            st["errors"] += 1
        st["last_ts"] = e.get("ts")
        st["last_ts_str"] = e.get("ts_str", "")
        st["last_level"] = lvl
        st["last_msg"] = str(e.get("msg", ""))[:160]

    priority = {
        "task_runner": 0,
        "basic_motion": 1,
        "vision": 2,
        "position": 3,
        "mcu_sim": 4,
        "nav_sim": 5,
        "stonefish_simulator": 6,
        "launch": 7,
    }
    return sorted(stats.values(), key=lambda r: (priority.get(r["name"], 50), r["name"]))


def _load_workbench_session(run_dir: Path, scene_override: Optional[Path] = None) -> dict:
    meta: dict[str, Any] = {}
    meta_path = run_dir / "meta.json"
    if meta_path.is_file():
        try:
            meta = json.loads(meta_path.read_text(encoding="utf-8"))
        except Exception:  # noqa: BLE001
            meta = {}

    frames: list[dict] = []
    logs: list[dict] = []
    events: list[dict] = []

    cur_objects: list[dict] = []
    cur_task: dict = {}
    cur_zit: dict = {}
    last_task_key = None
    seq = 0
    max_t = 0.0

    jsonl_path = run_dir / "session.jsonl"
    with jsonl_path.open("r", encoding="utf-8", errors="replace") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                rec = json.loads(line)
            except json.JSONDecodeError:
                continue
            t = float(rec.get("t", 0.0))
            ts = float(rec.get("ts", 0.0))
            max_t = max(max_t, t)
            kind = rec.get("kind")
            data = rec.get("data") or {}

            if kind == "objects":
                cur_objects = list(data.get("items") or [])
            elif kind == "task":
                cur_task = dict(data)
                tkey = (cur_task.get("status_name"), cur_task.get("current_task_name"))
                if tkey != last_task_key and cur_task.get("current_task_name"):
                    last_task_key = tkey
                    events.append(
                        {
                            "t": round(t, 3),
                            "kind": "task",
                            "label": f"{cur_task.get('current_task_name')} ({cur_task.get('status_name', '')})",
                        }
                    )
            elif kind == "zit":
                cur_zit = dict(data)
            elif kind == "pose":
                frames.append(
                    {
                        "t": round(t, 3),
                        "ts": round(ts, 3),
                        "pose": data,
                        "objects": cur_objects,
                        "task": cur_task,
                        "zit": cur_zit,
                    }
                )
            elif kind == "log":
                seq += 1
                lvl = int(data.get("level", LEVEL_INFO))
                entry = {
                    "seq": seq,
                    "t": round(t, 3),
                    "ts": round(ts, 3),
                    "ts_str": fmt_ts(ts) if ts > 0 else f"+{t:06.2f}s",
                    "node": normalize_node_name(str(data.get("node", "launch"))),
                    "level": lvl,
                    "level_name": LEVEL_NAMES.get(lvl, "INFO"),
                    "msg": str(data.get("msg", "")),
                    "source": str(data.get("source", "rosout")),
                }
                logs.append(entry)
                if lvl >= LEVEL_WARN:
                    events.append(
                        {
                            "t": round(t, 3),
                            "kind": "error" if lvl >= LEVEL_ERROR else "warn",
                            "node": entry["node"],
                            "label": f"[{entry['node']}] {entry['msg'][:80]}",
                        }
                    )

    scene_path = scene_override
    if scene_path is None:
        cand = Path(meta["scene"]) if meta.get("scene") else None
        if cand and cand.is_file():
            scene_path = cand
        else:
            scene_path = _detect_scene_from_text(
                json.dumps(meta) + " " + " ".join(e["msg"] for e in logs[:40])
            )
    scene = parse_scene(scene_path)

    return {
        "id": run_dir.name,
        "path": str(run_dir),
        "kind": "workbench",
        "meta": {
            **meta,
            "duration_s": round(max_t, 2),
            "scene": str(scene_path),
            "scene_name": scene_path.name,
            "frame_count": len(frames),
            "log_count": len(logs),
        },
        "scene": scene,
        "frames": frames,
        "logs": logs,
        "nodes": _build_node_stats(logs),
        "events": events[:500],
    }


def _load_rosbag2_session(bag_dir: Path, scene_override: Optional[Path] = None) -> dict:
    """Read a ROS 2 bag directly via ``rosbag2_py`` into the unified session schema."""
    try:
        import rosbag2_py
        import yaml
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except Exception as exc:  # noqa: BLE001
        raise RuntimeError(
            f"Loading rosbag2 requires sourced ROS 2 + rosbag2_py: {exc}"
        ) from exc

    meta_yaml = bag_dir / "metadata.yaml"
    storage_id = "mcap"
    if meta_yaml.is_file():
        info = yaml.safe_load(meta_yaml.read_text(encoding="utf-8")) or {}
        bag_info = info.get("rosbag2_bagfile_information") or {}
        storage_id = bag_info.get("storage_identifier") or storage_id

    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(bag_dir), storage_id=storage_id),
        rosbag2_py.ConverterOptions("cdr", "cdr"),
    )
    topic_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    msg_cls_cache: dict[str, Any] = {}

    wanted = {
        "/rosout",
        "/basic_motion/pose_info",
        "/perception/objects",
        "/task/status",
        "/zit6/state/status",
    }

    t0_ns: Optional[int] = None
    last_pose_t = -1e9
    cur_origin = [0.0, 0.0, 0.0, 0.0]
    cur_objects: list[dict] = []
    cur_task: dict = {}
    cur_zit: dict = {}
    last_task_key = None
    frames: list[dict] = []
    logs: list[dict] = []
    events: list[dict] = []
    seq = 0
    max_t = 0.0

    while reader.has_next():
        topic, raw, stamp_ns = reader.read_next()
        if topic not in wanted:
            continue
        if t0_ns is None:
            t0_ns = stamp_ns
        t = (stamp_ns - t0_ns) * 1e-9
        ts = stamp_ns * 1e-9
        max_t = max(max_t, t)

        type_str = topic_types.get(topic)
        if not type_str:
            continue
        cls = msg_cls_cache.get(type_str)
        if cls is None:
            try:
                cls = get_message(type_str)
                msg_cls_cache[type_str] = cls
            except Exception:  # noqa: BLE001
                continue
        try:
            msg = deserialize_message(raw, cls)
        except Exception:  # noqa: BLE001
            continue

        if topic == "/basic_motion/pose_info":
            if t - last_pose_t < 0.08:
                continue
            last_pose_t = t
            robot = [
                round(float(msg.robot_x), 3), round(float(msg.robot_y), 3),
                round(float(msg.robot_z), 3), round(float(msg.robot_yaw), 3),
            ]
            target = [
                round(float(msg.target_x), 3), round(float(msg.target_y), 3),
                round(float(msg.target_z), 3), round(float(msg.target_yaw), 3),
            ]
            origin = [
                round(float(msg.origin_x), 3), round(float(msg.origin_y), 3),
                round(float(msg.origin_z), 3), round(float(msg.origin_yaw), 3),
            ]
            cur_origin = origin
            map_pose = [round(v, 3) for v in odom_to_map(robot, origin)]
            map_target = [round(v, 3) for v in odom_to_map(target, origin)]
            frames.append(
                {
                    "t": round(t, 3),
                    "ts": round(ts, 3),
                    "pose": {
                        "odom": robot,
                        "origin": origin,
                        "map": map_pose,
                        "target_odom": target,
                        "target_map": map_target,
                        "roll": round(float(msg.robot_roll), 2),
                        "pitch": round(float(msg.robot_pitch), 2),
                    },
                    "objects": cur_objects,
                    "task": cur_task,
                    "zit": cur_zit,
                }
            )
        elif topic == "/perception/objects":
            # position.py already reconstructs map coordinates before
            # triangulation, so ObjectPosition.world_{x,y,z} is already in
            # the map frame (do NOT apply odom_to_map() again or every object
            # shifts/rotates by +origin!).
            items = []
            for obj in msg.objects:
                mx = float(getattr(obj, "world_x", 0.0))
                my = float(getattr(obj, "world_y", 0.0))
                mz = float(getattr(obj, "world_z", 0.0))
                items.append(
                    {
                        "class_name": str(getattr(obj, "class_name", "")),
                        "class_id": int(getattr(obj, "class_id", -1)),
                        "instance_id": int(getattr(obj, "instance_id", -1)),
                        "confidence": round(float(getattr(obj, "confidence", 0.0)), 3),
                        "x": round(mx, 3),
                        "y": round(my, 3),
                        "z": round(mz, 3),
                    }
                )
            cur_objects = items
        elif topic == "/task/status":
            st = int(msg.status)
            cur_task = {
                "status": st,
                "status_name": TASK_STATUS_NAMES.get(st, str(st)),
                "current_task_index": int(msg.current_task_index),
                "total_tasks": int(msg.total_tasks),
                "current_task_name": str(msg.current_task_name),
                "error_message": str(msg.error_message),
            }
            tkey = (cur_task["status_name"], cur_task["current_task_name"])
            if tkey != last_task_key and cur_task["current_task_name"]:
                last_task_key = tkey
                events.append(
                    {
                        "t": round(t, 3),
                        "kind": "task",
                        "label": f"{cur_task['current_task_name']} ({cur_task['status_name']})",
                    }
                )
        elif topic == "/zit6/state/status":
            lvl = int(msg.control_level)
            cur_zit = {
                "is_armed": bool(msg.is_armed),
                "arm_mode": int(msg.arm_mode),
                "control_level": lvl,
                "control_level_name": CONTROL_LEVEL_NAMES.get(lvl, str(lvl)),
                "navigation_ready": bool(msg.navigation_ready),
                "battery_voltage": round(float(msg.battery_voltage), 2),
                "cycle_time_ms": round(float(msg.cycle_time_ms), 2),
                "error_flags": int(msg.error_flags),
            }
        elif topic == "/rosout":
            seq += 1
            lvl = int(msg.level)
            node = normalize_node_name(msg.name)
            entry = {
                "seq": seq,
                "t": round(t, 3),
                "ts": round(ts, 3),
                "ts_str": fmt_ts(ts),
                "node": node,
                "level": lvl,
                "level_name": LEVEL_NAMES.get(lvl, "INFO"),
                "msg": str(msg.msg),
                "source": "rosbag2",
            }
            logs.append(entry)
            if lvl >= LEVEL_WARN:
                events.append(
                    {
                        "t": round(t, 3),
                        "kind": "error" if lvl >= LEVEL_ERROR else "warn",
                        "node": node,
                        "label": f"[{node}] {entry['msg'][:80]}",
                    }
                )

    scene_path = scene_override or _detect_scene_from_text(
        bag_dir.name + " " + " ".join(e["msg"] for e in logs[:40])
    )
    scene = parse_scene(scene_path)
    return {
        "id": bag_dir.name,
        "path": str(bag_dir),
        "kind": "rosbag2",
        "meta": {
            "run_id": bag_dir.name,
            "duration_s": round(max_t, 2),
            "scene": str(scene_path),
            "scene_name": scene_path.name,
            "frame_count": len(frames),
            "log_count": len(logs),
            "storage_id": storage_id,
        },
        "scene": scene,
        "frames": frames,
        "logs": logs,
        "nodes": _build_node_stats(logs),
        "events": events[:500],
    }


def _load_legacy_log_run(run_dir: Path, scene_override: Optional[Path] = None) -> dict:
    """Parse legacy ``sim.log`` / ``*.log`` directories into per-node logs."""
    logs: list[dict] = []
    events: list[dict] = []
    seq = 0
    t0: Optional[float] = None
    last_t = 0.0

    log_files = sorted(
        [p for p in run_dir.glob("*.log") if p.is_file() and p.stat().st_size > 0],
        key=lambda p: (0 if p.name in ("sim_launch.log", "sim.log") else 1, p.name),
    )
    sample_text = ""
    for lf in log_files:
        default_node = lf.stem
        last_node = default_node
        with lf.open("r", encoding="utf-8", errors="replace") as fh:
            for idx, raw in enumerate(fh):
                if idx < 40:
                    sample_text += raw
                parsed = parse_launch_log_line(raw, last_node)
                if not parsed:
                    continue
                last_node = parsed["node"]
                ts = parsed["ts"]
                if ts is not None and ts > 1e8:
                    if t0 is None:
                        t0 = ts
                    rel_t = max(0.0, ts - t0)
                    last_t = max(last_t, rel_t)
                    ts_str = fmt_ts(ts)
                else:
                    rel_t = last_t
                    ts_str = f"#{seq + 1:05d}"

                seq += 1
                lvl = int(parsed["level"])
                entry = {
                    "seq": seq,
                    "t": round(rel_t, 3),
                    "ts": round(ts or 0.0, 3),
                    "ts_str": ts_str,
                    "node": parsed["node"],
                    "level": lvl,
                    "level_name": LEVEL_NAMES.get(lvl, "INFO"),
                    "msg": parsed["msg"],
                    "source": lf.name,
                }
                logs.append(entry)
                if lvl >= LEVEL_WARN and len(events) < 500:
                    events.append(
                        {
                            "t": round(rel_t, 3),
                            "kind": "error" if lvl >= LEVEL_ERROR else "warn",
                            "node": entry["node"],
                            "label": f"[{entry['node']}] {entry['msg'][:80]}",
                        }
                    )
                if seq >= 20000:
                    break

    scene_path = scene_override or _detect_scene_from_text(sample_text)
    scene = parse_scene(scene_path)
    return {
        "id": run_dir.name,
        "path": str(run_dir),
        "kind": "legacy_log",
        "meta": {
            "run_id": run_dir.name,
            "duration_s": round(last_t, 2),
            "scene": str(scene_path),
            "scene_name": scene_path.name,
            "frame_count": 0,
            "log_count": len(logs),
        },
        "scene": scene,
        "frames": [],
        "logs": logs,
        "nodes": _build_node_stats(logs),
        "events": events,
    }


def load_session(path: str | Path, scene_override: Optional[Path] = None) -> dict:
    """Auto-detect format (workbench JSONL / rosbag2 / legacy log) and load."""
    p = Path(path).resolve()
    if p.is_file() and p.name == "session.jsonl":
        return _load_workbench_session(p.parent, scene_override=scene_override)
    if p.is_dir():
        if (p / "session.jsonl").is_file():
            return _load_workbench_session(p, scene_override=scene_override)
        if (p / "metadata.yaml").is_file():
            return _load_rosbag2_session(p, scene_override=scene_override)
        if (p / "rosbag2" / "metadata.yaml").is_file():
            return _load_rosbag2_session(p / "rosbag2", scene_override=scene_override)
        if any(p.glob("*.log")):
            return _load_legacy_log_run(p, scene_override=scene_override)
    raise ValueError(f"Unsupported session path (no session.jsonl, rosbag2, or *.log): {p}")


# ---------------------------------------------------------------------------
# Summary & Exports (CSV / Logs / Headless Matplotlib PNG)
# ---------------------------------------------------------------------------
def summarize_session(session: dict) -> dict:
    frames = session.get("frames") or []
    logs = session.get("logs") or []
    nodes = session.get("nodes") or []

    dist_xy = 0.0
    xs, ys, zs = [], [], []
    prev = None
    tasks_seen: list[str] = []
    for fr in frames:
        mp = (fr.get("pose") or {}).get("map") or []
        if len(mp) >= 3:
            xs.append(mp[0])
            ys.append(mp[1])
            zs.append(mp[2])
            if prev is not None:
                dist_xy += math.hypot(mp[0] - prev[0], mp[1] - prev[1])
            prev = mp
        tname = (fr.get("task") or {}).get("current_task_name") or ""
        if tname and (not tasks_seen or tasks_seen[-1] != tname):
            tasks_seen.append(tname)

    first_errors = [
        {"t": e.get("t"), "node": e["node"], "msg": e["msg"][:200]}
        for e in logs
        if int(e.get("level", 20)) >= LEVEL_ERROR
    ][:10]

    return {
        "id": session.get("id"),
        "path": session.get("path"),
        "kind": session.get("kind"),
        "scene_name": (session.get("meta") or {}).get("scene_name"),
        "duration_s": (session.get("meta") or {}).get("duration_s", 0.0),
        "frame_count": len(frames),
        "log_count": len(logs),
        "distance_xy_m": round(dist_xy, 3),
        "start_map": frames[0]["pose"].get("map") if frames else None,
        "end_map": frames[-1]["pose"].get("map") if frames else None,
        "bounds_map": {
            "x": [round(min(xs), 3), round(max(xs), 3)] if xs else None,
            "y": [round(min(ys), 3), round(max(ys), 3)] if ys else None,
            "z": [round(min(zs), 3), round(max(zs), 3)] if zs else None,
        },
        "tasks_seen": tasks_seen,
        "warn_count": sum(int(n.get("warns", 0)) for n in nodes),
        "error_count": sum(int(n.get("errors", 0)) for n in nodes),
        "nodes": [
            {
                "name": n["name"],
                "total": n["total"],
                "warns": n["warns"],
                "errors": n["errors"],
            }
            for n in nodes
        ],
        "first_errors": first_errors,
    }


def export_trajectory_csv(frames: list[dict]) -> str:
    buf = io.StringIO()
    writer = csv.writer(buf)
    writer.writerow(
        [
            "t_s",
            "x_map",
            "y_map",
            "z_map",
            "yaw_map_deg",
            "x_odom",
            "y_odom",
            "z_odom",
            "yaw_odom_deg",
            "target_x_map",
            "target_y_map",
            "task_name",
            "task_status",
        ]
    )
    for fr in frames:
        p = fr.get("pose") or {}
        mp = p.get("map") or [None, None, None, None]
        od = p.get("odom") or [None, None, None, None]
        tg = p.get("target_map") or [None, None, None, None]
        tk = fr.get("task") or {}
        writer.writerow(
            [
                fr.get("t", 0.0),
                mp[0], mp[1], mp[2], mp[3] if len(mp) > 3 else None,
                od[0], od[1], od[2], od[3] if len(od) > 3 else None,
                tg[0], tg[1],
                tk.get("current_task_name", ""),
                tk.get("status_name", ""),
            ]
        )
    return buf.getvalue()


def export_logs_text(
    logs: list[dict],
    *,
    node: str = "__all__",
    min_level: int = 0,
    q: str = "",
    since_s: Optional[float] = None,
    until_s: Optional[float] = None,
) -> str:
    needle = q.strip().lower()
    norm = normalize_node_name(node) if node and node != "__all__" else "__all__"
    lines: list[str] = []
    for e in logs:
        if norm != "__all__" and e.get("node") != norm:
            continue
        if min_level and int(e.get("level", 20)) < min_level:
            continue
        t = float(e.get("t", 0.0))
        if since_s is not None and t < since_s:
            continue
        if until_s is not None and t > until_s:
            continue
        if needle and needle not in str(e.get("msg", "")).lower() and needle not in str(e.get("node", "")).lower():
            continue
        lines.append(
            f"[+{t:07.2f}s] [{e.get('ts_str', '')}] [{e.get('level_name', 'INFO'):<5}] "
            f"[{e.get('node', '')}] {e.get('msg', '')}"
        )
    return "\n".join(lines) + ("\n" if lines else "")


_MPL_COLORS = {
    "red": "#ef4444",
    "green": "#22c55e",
    "blue": "#3b82f6",
    "yellow": "#eab308",
    "orange": "#f97316",
    "white": "#cbd5e1",
    "black": "#475569",
    "gray": "#94a3b8",
    "cyan": "#06b6d4",
    "magenta": "#d946ef",
}


def render_trajectory_png_bytes(
    scene: dict,
    trail_map: list[list[float]],
    *,
    title: str = "YouLong AUV Trajectory",
    subtitle: str = "",
    focus: str = "mission",
    events: Optional[list[dict]] = None,
    objects: Optional[list[dict]] = None,
) -> bytes:
    """Headless matplotlib PNG export of the 2D arena + trajectory (no X11 needed).

    Matches SAUVC 2027 Rulebook Figure 5 native orientation:
      * Horizontal axis = X [m] (0..50m: Qualification Arenas left, Main Arena right)
      * Vertical axis   = Y [m] (-12.5m Target Zone TOP, +12.5m Start Wall BOTTOM)
    """
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.patches as mpatches
    import matplotlib.pyplot as plt
    import numpy as np

    arena = scene.get("arena") or {
        "x_min": 0.0, "x_max": 50.0, "y_min": -12.5, "y_max": 12.5,
    }
    is_50x25 = (arena["x_max"] - arena["x_min"]) > 35.0

    fig, ax = plt.subplots(figsize=(12.5, 6.8), dpi=150)
    fig.patch.set_facecolor("#0b1220")
    ax.set_facecolor("#0f1a2e")

    # Pool rectangle (horizontal = X, vertical = Y with -Y top / +Y bottom)
    ax.add_patch(
        mpatches.Rectangle(
            (arena["x_min"], arena["y_min"]),
            arena["x_max"] - arena["x_min"],
            arena["y_max"] - arena["y_min"],
            facecolor="#102138",
            edgecolor="#38bdf8",
            linewidth=1.6,
            zorder=1,
        )
    )

    if is_50x25:
        # Qualification / Main Arena divider at X = 10 m
        ax.plot([10.0, 10.0], [arena["y_min"], arena["y_max"]],
                color="#94a3b8", linestyle="--", linewidth=1.1, alpha=0.45, zorder=2)
        # Orange obstacle zone band (Y in [4.5, 8.5], Main Arena X >= 10)
        ax.add_patch(
            mpatches.Rectangle(
                (10.0, 4.5),
                arena["x_max"] - 10.0,
                4.0,
                facecolor="#f97316",
                alpha=0.07,
                zorder=1,
            )
        )
        # Nav Gate horizontal reference line at Y = 0.5
        ax.plot([10.0, arena["x_max"]], [0.5, 0.5],
                color="#38bdf8", linestyle=":", linewidth=1.0, alpha=0.35, zorder=2)

    objs = scene.get("objects", [])
    seen_labels: set[str] = set()

    # Pass 1: target mat, start zone, surfacing square, qual lanes
    for obj in objs:
        cat = obj.get("category", "prop")
        if cat in ("wall", "floor"):
            continue
        x, y = float(obj["x"]), float(obj["y"])
        dims = obj.get("dimensions") or [0.2, 0.2, 0.2]
        dx, dy = max(0.06, abs(dims[0])), max(0.06, abs(dims[1]))

        if cat == "target":
            ax.add_patch(
                mpatches.Rectangle(
                    (x - dx / 2, y - dy / 2), dx, dy,
                    facecolor="#15803d", edgecolor="#22c55e", alpha=0.42,
                    linewidth=1.5, zorder=2,
                )
            )
            if "TargetMat" not in seen_labels:
                ax.text(x, y - dy / 2 - 0.4, "Target Zone (8×2m)", color="#86efac",
                        fontsize=8, ha="center", zorder=6)
                seen_labels.add("TargetMat")
        elif cat == "zone":
            ax.add_patch(
                mpatches.Rectangle(
                    (x - dx / 2, y - dy / 2), dx, dy,
                    facecolor="none", edgecolor="#e2e8f0", linewidth=1.6, zorder=3,
                )
            )
            if "Start" not in seen_labels:
                ax.text(x, y - dy / 2 - 0.4, "Starting Zone", color="#e2e8f0",
                        fontsize=7.5, ha="center", zorder=6)
                seen_labels.add("Start")
        elif cat == "surfacing":
            ax.add_patch(
                mpatches.Rectangle(
                    (x - 1.0, y - 1.0), 2.0, 2.0,
                    facecolor="none", edgecolor="#e2e8f0", linewidth=1.6, zorder=3,
                )
            )
            for cx, cy in ((-1, -1), (1, -1), (-1, 1), (1, 1)):
                ax.scatter([x + cx], [y + cy], s=18, color="#3b82f6", marker="s", zorder=4)
            if "Surf" not in seen_labels:
                ax.text(x, y - 1.4, "Surfacing Square", color="#93c5fd",
                        fontsize=7.5, ha="center", zorder=6)
                seen_labels.add("Surf")
        elif cat == "qual_start":
            ax.add_patch(
                mpatches.Rectangle(
                    (x - 0.1, y - dy / 2), 0.25, dy,
                    facecolor="#eab308", edgecolor="#eab308", zorder=3,
                )
            )
        elif cat == "qual_gate":
            ax.plot([x, x], [y - dy / 2, y + dy / 2],
                    color="#cbd5e1", linewidth=2.0, zorder=3)
            ax.scatter([x, x], [y - dy / 2, y + dy / 2],
                       s=28, color="#f97316", edgecolors="#fff", linewidths=0.6, zorder=4)

    # Pass 2: nav gate (red port left + green starboard right), drums, flares, pinger
    for obj in objs:
        cat = obj.get("category", "prop")
        if cat in ("wall", "floor"):
            continue
        x, y = float(obj["x"]), float(obj["y"])
        dims = obj.get("dimensions") or [0.2, 0.2, 0.2]
        col = _MPL_COLORS.get(obj.get("color", "gray"), "#94a3b8")

        if cat == "gate":
            if obj.get("shape") == "model" or obj.get("name") == "navigation_gate":
                hw = max(1.5, abs(dims[0])) / 2.0
                ax.plot([x - hw, x + hw], [y, y], color="#e2e8f0", linewidth=2.5, zorder=4)
                ax.scatter([x - hw], [y], s=55, color="#ef4444", edgecolors="#fff", linewidths=1.0, zorder=5)
                ax.scatter([x + hw], [y], s=55, color="#22c55e", edgecolors="#fff", linewidths=1.0, zorder=5)
                if "Gate" not in seen_labels:
                    ax.text(x, y - 0.6, "Nav Gate", color="#f8fafc", fontsize=8, ha="center", zorder=6)
                    seen_labels.add("Gate")
            else:
                dx, dy = max(0.12, abs(dims[0])), max(0.12, abs(dims[1]))
                ax.add_patch(mpatches.Rectangle((x - dx / 2, y - dy / 2), dx, dy, facecolor=col, zorder=4))
        elif cat == "drum":
            ax.add_patch(
                mpatches.Circle(
                    (x, y), 0.30, facecolor=col, edgecolor="#f8fafc",
                    linewidth=1.1, alpha=0.92, zorder=5,
                )
            )
        elif cat == "flare":
            ax.add_patch(
                mpatches.Circle(
                    (x, y), 0.16, facecolor=col, edgecolor="#f8fafc",
                    linewidth=0.8, zorder=5,
                )
            )
            if obj.get("color") == "orange" and "OrangeFlare" not in seen_labels:
                ax.add_patch(
                    mpatches.Circle(
                        (x, y), 1.0, facecolor="none", edgecolor="#fb923c",
                        linestyle=":", linewidth=1.1, alpha=0.75, zorder=4,
                    )
                )
                ax.text(x + 0.45, y - 0.45, "Orange Obstacle", color="#fdba74",
                        fontsize=7.5, ha="left", zorder=6)
                seen_labels.add("OrangeFlare")
        elif cat == "pinger":
            ax.scatter([x], [y], marker="*", s=95, color="#facc15",
                       edgecolors="#0f172a", linewidths=0.6, zorder=6)

    if objects:
        ox = [o["x"] for o in objects if "x" in o and "y" in o]
        oy = [o["y"] for o in objects if "x" in o and "y" in o]
        if ox:
            ax.scatter(ox, oy, marker="D", s=40, facecolors="none",
                       edgecolors="#f472b6", linewidths=1.2, zorder=7, label="Perceived")

    if trail_map:
        xs = np.array([p[0] for p in trail_map], dtype=float)
        ys = np.array([p[1] for p in trail_map], dtype=float)
        ax.plot(xs, ys, color="#38bdf8", linewidth=2.2, alpha=0.92, zorder=8,
                label=f"AUV Path ({len(xs)} pts)")
        ax.scatter([xs[0]], [ys[0]], s=80, color="#22c55e", edgecolors="#ffffff",
                   linewidths=1.2, zorder=9, label="Start")
        ax.scatter([xs[-1]], [ys[-1]], s=95, color="#f43f5e", marker="^",
                   edgecolors="#ffffff", linewidths=1.2, zorder=10, label="End")

    if focus == "mission" and is_50x25:
        x_lo, x_hi = 9.5, 48.0
        y_lo, y_hi = arena["y_min"] - 0.8, arena["y_max"] + 0.8
    else:
        x_lo, x_hi = arena["x_min"] - 0.8, arena["x_max"] + 0.8
        y_lo, y_hi = arena["y_min"] - 0.8, arena["y_max"] + 0.8

    ax.set_xlim(x_lo, x_hi)
    ax.set_ylim(y_hi, y_lo)  # Invert Y: -12.5 Target Zone TOP, +12.5 Start Wall BOTTOM
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, color="#1e3a5f", linestyle="--", linewidth=0.6, alpha=0.6)
    ax.tick_params(colors="#94a3b8", labelsize=8.5)
    for spine in ax.spines.values():
        spine.set_color("#334155")
    ax.set_xlabel("X [m] (Qualification 0..10m | Main Arena 10..50m)", color="#cbd5e1", fontsize=9.5)
    ax.set_ylabel("Y [m] (-12.5m Target Top ←  → +12.5m Start Bottom)", color="#cbd5e1", fontsize=9.5)
    ax.set_title(
        f"{title}\n{subtitle}" if subtitle else title,
        color="#f1f5f9",
        fontsize=11,
        fontweight="bold",
        pad=10,
    )
    if trail_map:
        leg = ax.legend(loc="upper right", facecolor="#0f172a", edgecolor="#334155",
                        labelcolor="#e2e8f0", fontsize=8)
        leg.set_zorder(12)

    out = io.BytesIO()
    fig.savefig(out, format="png", bbox_inches="tight", facecolor=fig.get_facecolor())
    plt.close(fig)
    return out.getvalue()
