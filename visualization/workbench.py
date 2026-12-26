#!/usr/bin/env python3
"""YouLong AUV Workbench Server (Live ROS 2 + Session Recording + Replay).

Combines three capabilities in one zero-dependency web server:
  1. **Live Telemetry & Per-Node Logs**: Subscribes to ``/rosout``,
     ``/basic_motion/pose_info``, ``/perception/objects``, ``/task/status``,
     ``/zit6/state/status``, ``/hw/indicator_status``, plus optional tailing of
     the ``ros2 launch`` log file so Stonefish C++ output and Python tracebacks
     are isolated per node.
  2. **Session Recording**: Records replayable ``session.jsonl`` + ``meta.json``
     (and optional ``ros2 bag record`` into ``rosbag2/``) inside
     ``youlong/runs/workbench_<timestamp>/``.
  3. **Replay & Export**: Loads any saved workbench run, ``rosbag2`` directory,
     or legacy ``youlong/runs/*/sim.log`` directory for timeline scrubbing,
     synced 2D playback, per-node log inspection, and PNG/CSV/log export.

Usage::

    python3 visualization/workbench.py \\
        --scene workspace_sim/src/stonefish_ros2/Data/sauvc_2027_finals.scn \\
        --port 8098
    python3 visualization/workbench.py --demo --port 8098
    python3 visualization/workbench.py --replay latest --port 8098
"""

from __future__ import annotations

import argparse
import collections
import hmac
import json
import math
import os
import re
import secrets
import sys
import threading
from http.cookies import SimpleCookie
import time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Optional
from urllib.error import HTTPError, URLError
from urllib.parse import parse_qs, unquote, urlparse
from urllib.request import ProxyHandler, Request, build_opener

_LOCAL_OPENER = build_opener(ProxyHandler({}))
_VALID_VISION_STREAMS = frozenset({
    "front",
    "down",
    "front_annotated",
    "down_annotated",
})


def _probe_gortc_status(gortc_port: int, timeout_s: float = 0.4, host: str = "127.0.0.1") -> dict:
    """Check whether go2rtc gateway is online and list its active streams."""
    clean_host = (host or "127.0.0.1").strip() or "127.0.0.1"
    base = f"http://{clean_host}:{int(gortc_port)}"
    try:
        req = Request(f"{base}/api/streams", method="GET")
        with _LOCAL_OPENER.open(req, timeout=timeout_s) as resp:
            payload = json.loads(resp.read().decode("utf-8", errors="replace"))
        streams = sorted(payload.keys()) if isinstance(payload, dict) else []
        return {
            "gortc_online": True,
            "gortc_host": clean_host,
            "gortc_port": int(gortc_port),
            "gortc_streams": streams,
        }
    except (HTTPError, URLError, TimeoutError, OSError, ValueError):
        return {
            "gortc_online": False,
            "gortc_host": clean_host,
            "gortc_port": int(gortc_port),
            "gortc_streams": [],
        }


def _fetch_vision_status(mjpeg_port: int, timeout_s: float = 0.8, host: str = "127.0.0.1") -> dict:
    """Query vision.py /status (falling back gracefully for older vision processes)."""
    clean_host = (host or "127.0.0.1").strip() or "127.0.0.1"
    gortc_port = int(os.environ.get("YOULONG_GORTC_HTTP_PORT", "1984"))
    gortc_info = _probe_gortc_status(gortc_port, host=clean_host)
    base = f"http://{clean_host}:{int(mjpeg_port)}"
    try:
        req = Request(f"{base}/status", method="GET")
        with _LOCAL_OPENER.open(req, timeout=timeout_s) as resp:
            data = json.loads(resp.read().decode("utf-8", errors="replace"))
        if isinstance(data, dict):
            data.setdefault("ok", True)
            data["online"] = True
            data["mjpeg_host"] = clean_host
            data["mjpeg_port"] = int(mjpeg_port)
            data.update(gortc_info)
            return data
    except HTTPError as exc:
        if exc.code == 404:
            # Older vision.py without /status endpoint, check TCP reachability via /front_annotated headers
            return {
                "online": True,
                "legacy": True,
                "mjpeg_port": int(mjpeg_port),
                "model_name": "unknown (legacy vision.py)",
                "message": "vision.py 在线，但为旧版本（无 /status 接口，重启 vision 后可显示权重/FPS 元数据）",
                **gortc_info,
            }
        return {
            "online": False,
            "mjpeg_port": int(mjpeg_port),
            "error": f"HTTP {exc.code}",
            **gortc_info,
        }
    except (URLError, TimeoutError, OSError, ValueError) as exc:
        return {
            "online": False,
            "mjpeg_port": int(mjpeg_port),
            "error": str(exc),
            **gortc_info,
        }
    return {
        "online": False,
        "mjpeg_port": int(mjpeg_port),
        "error": "invalid status payload",
        **gortc_info,
    }

HERE = Path(__file__).resolve().parent
REPO = HERE.parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

DEFAULT_SCENE = (
    REPO / "workspace_sim" / "src" / "stonefish_ros2" / "Data" / "sauvc_2027_finals.scn"
)
DEFAULT_TASKS_CONFIG = (
    REPO / "workspace_auv" / "src" / "uv_task" / "config" / "tasks.json"
)
DEFAULT_RUNS_ROOT = REPO / "youlong" / "runs"

try:  # Optional so --demo, --replay, and unit tests work without ROS sourced
    import rclpy
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import Log as RosLog
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import (
        DurabilityPolicy,
        HistoryPolicy,
        QoSProfile,
        ReliabilityPolicy,
    )
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from uv_msgs.msg import ObjectPositionArray, PoseInfo, TaskStatus
    from uv_msgs.srv import ExecTask, RunTask
    from zit6_interfaces.msg import ZitStatus

    ROS_AVAILABLE = True
except Exception:  # noqa: BLE001
    rclpy = None  # type: ignore
    Node = object  # type: ignore
    ROS_AVAILABLE = False

from scene_parser import odom_to_map, parse_scene, summarize_scene  # noqa: E402
from session_io import (  # noqa: E402
    CONTROL_LEVEL_NAMES,
    LEVEL_DEBUG,
    LEVEL_ERROR,
    LEVEL_INFO,
    LEVEL_NAMES,
    LEVEL_WARN,
    TASK_STATUS_NAMES,
    SessionRecorder,
    discover_runs,
    export_logs_text,
    export_trajectory_csv,
    fmt_ts,
    load_session,
    normalize_node_name,
    parse_launch_log_line,
    render_trajectory_png_bytes,
    resolve_run_path,
    summarize_session,
)
from sim_launcher import (
    SimManager,
    list_env_presets,
    list_scenarios,
    read_tasks_config,
    write_tasks_config,
)


# ---------------------------------------------------------------------------
# Per-node live log ring buffer
# ---------------------------------------------------------------------------
class NodeLogStore:
    """Thread-safe bounded ring buffers partitioned by ROS 2 node name."""

    def __init__(self, per_node_max: int = 2000, global_max: int = 8000):
        self.per_node_max = per_node_max
        self.global_max = global_max
        self._lock = threading.Lock()
        self._seq = 0
        self._global: collections.deque[dict] = collections.deque(maxlen=global_max)
        self._by_node: dict[str, collections.deque[dict]] = {}
        self._stats: dict[str, dict[str, Any]] = {}
        self._online_nodes: set[str] = set()
        self._recent_rosout: dict[tuple[str, str], float] = {}
        self._on_append: Any = None

    def set_append_hook(self, callback: Any) -> None:
        self._on_append = callback

    def _ensure_node_locked(self, node: str) -> dict[str, Any]:
        if node not in self._by_node:
            self._by_node[node] = collections.deque(maxlen=self.per_node_max)
        if node not in self._stats:
            self._stats[node] = {
                "name": node,
                "total": 0,
                "warns": 0,
                "errors": 0,
                "last_ts": None,
                "last_ts_str": "",
                "last_level": LEVEL_INFO,
                "last_msg": "",
                "online": node in self._online_nodes,
            }
        return self._stats[node]

    def set_online_nodes(self, names: list[str]) -> None:
        cleaned = {normalize_node_name(n) for n in names if n}
        cleaned.discard("auv_workbench")
        with self._lock:
            self._online_nodes = cleaned
            for name in cleaned:
                self._ensure_node_locked(name)
            for name, st in self._stats.items():
                st["online"] = name in cleaned

    def append(
        self,
        node: str,
        level: int,
        msg: str,
        *,
        source: str = "rosout",
        ts: Optional[float] = None,
        dedup_stdout: bool = False,
    ) -> Optional[dict]:
        norm = normalize_node_name(node)
        now = time.time() if ts is None else float(ts)
        level_int = int(level)
        if level_int not in LEVEL_NAMES:
            level_int = LEVEL_INFO
        text = str(msg).rstrip()
        if not text:
            return None

        with self._lock:
            key = (norm, text[:240])
            if source == "rosout":
                self._recent_rosout[key] = now
                if len(self._recent_rosout) > 2048:
                    cutoff = now - 5.0
                    self._recent_rosout = {
                        k: v for k, v in self._recent_rosout.items() if v >= cutoff
                    }
            elif dedup_stdout:
                seen_at = self._recent_rosout.get(key)
                if seen_at is not None and abs(now - seen_at) <= 2.5:
                    return None

            self._seq += 1
            entry = {
                "seq": self._seq,
                "ts": round(now, 3),
                "ts_str": fmt_ts(now),
                "node": norm,
                "level": level_int,
                "level_name": LEVEL_NAMES[level_int],
                "msg": text,
                "source": source,
            }
            st = self._ensure_node_locked(norm)
            self._by_node[norm].append(entry)
            self._global.append(entry)
            st["total"] += 1
            if level_int == LEVEL_WARN:
                st["warns"] += 1
            elif level_int >= LEVEL_ERROR:
                st["errors"] += 1
            st["last_ts"] = entry["ts"]
            st["last_ts_str"] = entry["ts_str"]
            st["last_level"] = level_int
            st["last_msg"] = text[:160]

        if self._on_append is not None:
            try:
                self._on_append(entry)
            except Exception:  # noqa: BLE001
                pass
        return entry

    def clear(self, node: Optional[str] = None) -> None:
        with self._lock:
            if not node or node == "__all__":
                self._global.clear()
                for buf in self._by_node.values():
                    buf.clear()
                for st in self._stats.values():
                    st["total"] = 0
                    st["warns"] = 0
                    st["errors"] = 0
                    st["last_msg"] = ""
            else:
                norm = normalize_node_name(node)
                if norm in self._by_node:
                    self._by_node[norm].clear()
                if norm in self._stats:
                    self._stats[norm]["total"] = 0
                    self._stats[norm]["warns"] = 0
                    self._stats[norm]["errors"] = 0
                    self._stats[norm]["last_msg"] = ""
                self._global = collections.deque(
                    (e for e in self._global if e["node"] != norm),
                    maxlen=self.global_max,
                )

    def node_summaries(self) -> list[dict]:
        with self._lock:
            rows = [dict(st) for st in self._stats.values()]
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
        rows.sort(
            key=lambda r: (
                0 if r["online"] else 1,
                priority.get(r["name"], 50),
                r["name"],
            )
        )
        return rows

    def query(
        self,
        *,
        node: str = "__all__",
        since: int = 0,
        min_level: int = 0,
        q: str = "",
        limit: int = 500,
    ) -> dict:
        needle = q.strip().lower()
        lim = max(1, min(int(limit), 3000))
        with self._lock:
            latest_seq = self._seq
            if not node or node == "__all__":
                source_buf = list(self._global)
            else:
                norm = normalize_node_name(node)
                source_buf = list(self._by_node.get(norm, ()))

        out: list[dict] = []
        for entry in source_buf:
            if entry["seq"] <= since:
                continue
            if min_level and entry["level"] < min_level:
                continue
            if (
                needle
                and needle not in entry["msg"].lower()
                and needle not in entry["node"].lower()
            ):
                continue
            out.append(entry)

        if len(out) > lim:
            out = out[-lim:]

        return {
            "node": node,
            "latest_seq": latest_seq,
            "count": len(out),
            "entries": out,
        }

    def export_text(self, node: str = "__all__") -> str:
        res = self.query(node=node, since=0, limit=3000)
        lines = [
            f"[{e['ts_str']}] [{e['level_name']:<5}] [{e['node']}] {e['msg']}"
            for e in res["entries"]
        ]
        return "\n".join(lines) + ("\n" if lines else "")


# ---------------------------------------------------------------------------
# Launch log file tailer
# ---------------------------------------------------------------------------
class LaunchLogTailer:
    """Tails the combined ``ros2 launch`` output log and routes lines per node."""

    def __init__(self, log_path: Path, store: NodeLogStore, poll_s: float = 0.2):
        self.log_path = Path(log_path)
        self.store = store
        self.poll_s = poll_s
        self._stop = threading.Event()
        self._offset = 0
        self._last_node = "launch"
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def _loop(self) -> None:
        while not self._stop.is_set():
            try:
                if self.log_path.is_file():
                    size = self.log_path.stat().st_size
                    if size < self._offset:
                        self._offset = 0
                    if size > self._offset:
                        with self.log_path.open("r", encoding="utf-8", errors="replace") as fh:
                            fh.seek(self._offset)
                            chunk = fh.read()
                            self._offset = fh.tell()
                        for raw in chunk.splitlines():
                            parsed = parse_launch_log_line(raw, self._last_node)
                            if not parsed:
                                continue
                            self._last_node = parsed["node"]
                            self.store.append(
                                parsed["node"],
                                parsed["level"],
                                parsed["msg"],
                                source="stdout",
                                ts=parsed["ts"],
                                dedup_stdout=parsed["is_rcl"],
                            )
            except OSError:
                pass
            time.sleep(self.poll_s)


# ---------------------------------------------------------------------------
# Shared Workbench Hub (Live + Recording + Replay cache)
# ---------------------------------------------------------------------------
class WorkbenchHub:
    def __init__(
        self,
        scene: dict,
        *,
        scene_path: Path = DEFAULT_SCENE,
        mjpeg_port: int = 8090,
        tasks_config: Optional[Path] = None,
        launch_log: Optional[Path] = None,
        runs_root: Path = DEFAULT_RUNS_ROOT,
        record_dir: Optional[Path] = None,
        record_rosbag: bool = False,
        initial_replay: Optional[str] = None,
        ros_domain_id: Optional[str] = None,
    ):
        self.scene = scene
        self.scene_path = Path(scene_path)
        self.mjpeg_port = int(mjpeg_port)
        self.tasks_config = tasks_config
        self.launch_log = launch_log
        self.runs_root = Path(runs_root)
        self.initial_replay = initial_replay or ""
        self.ros_domain_id = ros_domain_id or os.environ.get("ROS_DOMAIN_ID", "0")
        self.logs = NodeLogStore()
        self.lock = threading.Lock()
        self.started_wall = time.time()

        self.pose: Optional[dict] = None
        self.trail_map: collections.deque[list[float]] = collections.deque(maxlen=4000)
        self.live_frames: collections.deque[dict] = collections.deque(maxlen=4000)
        self.objects: list[dict] = []
        self.task_status: dict = {
            "status": 0,
            "status_name": "IDLE",
            "current_task_index": 0,
            "total_tasks": 0,
            "current_task_name": "",
            "error_message": "",
            "age_s": None,
        }
        self._task_recv: Optional[float] = None
        self.zit_status: dict = {}
        self._zit_recv: Optional[float] = None
        self.indicator_status: dict = {}
        self._indicator_recv: Optional[float] = None

        self._cmd_handler: Any = None
        self._recorder: Optional[SessionRecorder] = None
        self._replay_cache: dict[str, dict] = {}
        self._custom_runs: dict[str, Path] = {}
        self.sim = SimManager()

        self.logs.set_append_hook(self._on_log_entry)
        if record_dir is not None:
            self.start_recording(record_dir, record_rosbag=record_rosbag)

        self._tailer: Optional[LaunchLogTailer] = None
        if launch_log is not None:
            self._tailer = LaunchLogTailer(launch_log, self.logs)
        self._demo_thread: Optional[threading.Thread] = None
        self._demo_stop = threading.Event()
        self._configured_tasks = self._load_tasks_config()

    def _on_log_entry(self, entry: dict) -> None:
        rec = self._recorder
        if rec is not None and rec.active:
            rec.record_log(entry)

    def _load_tasks_config(self) -> list[dict]:
        if not self.tasks_config or not self.tasks_config.is_file():
            return []
        try:
            data = json.loads(self.tasks_config.read_text(encoding="utf-8"))
            if isinstance(data, dict) and isinstance(data.get("tasks"), list):
                return data["tasks"]
            if isinstance(data, list):
                return data
        except Exception:  # noqa: BLE001
            pass
        return []

    def set_command_handler(self, handler: Any) -> None:
        self._cmd_handler = handler

    # ---- Recording control -----------------------------------------------
    def start_recording(
        self, run_dir: Optional[Path] = None, *, record_rosbag: bool = False
    ) -> dict:
        with self.lock:
            if self._recorder is not None and self._recorder.active:
                return {"ok": True, "message": "Already recording", **self._recorder.status()}
            if run_dir is None:
                stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
                run_dir = self.runs_root / f"workbench_{stamp}"
            self._recorder = SessionRecorder(
                run_dir,
                scene_path=self.scene_path,
                ros_domain_id=self.ros_domain_id,
                record_rosbag=record_rosbag,
            )
            st = self._recorder.status()
        return {"ok": True, "message": f"Recording to {st['run_id']}", **st}

    def stop_recording(self) -> dict:
        with self.lock:
            rec = self._recorder
        if rec is None or not rec.active:
            return {"ok": True, "message": "Not recording", "active": False}
        st = rec.stop()
        return {"ok": True, "message": f"Saved run {st['run_id']}", **st}

    def recording_status(self) -> dict:
        rec = self._recorder
        if rec is None:
            return {"active": False, "run_id": "", "duration_s": 0.0, "has_rosbag": False}
        return rec.status()

    # ---- Replay loader & cache -------------------------------------------
    def list_runs(self) -> list[dict]:
        runs = discover_runs(self.runs_root)
        known = {r["id"] for r in runs}
        for cid, cpath in self._custom_runs.items():
            if cid not in known and cpath.exists():
                runs.insert(
                    0,
                    {
                        "id": cid,
                        "path": str(cpath),
                        "kind": "custom",
                        "has_trajectory": True,
                        "has_rosbag": (cpath / "metadata.yaml").is_file(),
                        "scene_name": "",
                        "duration_s": None,
                        "counts": {},
                        "size_kb": 0.0,
                        "mtime": time.time(),
                        "created": "custom",
                    },
                )
        return runs

    def register_custom_run(self, raw_path: str) -> dict:
        p = Path(raw_path).expanduser().resolve()
        sess = load_session(p)
        run_id = sess["id"]
        self._custom_runs[run_id] = p
        self._replay_cache[run_id] = sess
        return {
            "ok": True,
            "id": run_id,
            "summary": summarize_session(sess),
        }

    def get_replay_session(self, run_id: str, *, force_reload: bool = False) -> dict:
        if not force_reload and run_id in self._replay_cache:
            return self._replay_cache[run_id]
        if run_id in self._custom_runs:
            path = self._custom_runs[run_id]
        else:
            path = resolve_run_path(run_id, self.runs_root)
        sess = load_session(path)
        if len(self._replay_cache) > 6:
            self._replay_cache.pop(next(iter(self._replay_cache)))
        self._replay_cache[sess["id"]] = sess
        return sess

    # ---- Live updates ----------------------------------------------------
    def update_pose(
        self,
        *,
        robot: list[float],
        target: list[float],
        origin: list[float],
        roll: float = 0.0,
        pitch: float = 0.0,
        gt_map: Optional[list[float]] = None,
    ) -> None:
        now = time.monotonic()
        try:
            map_pose = list(odom_to_map(robot, origin))
            map_target = list(odom_to_map(target, origin))
        except Exception:  # noqa: BLE001
            map_pose, map_target = list(robot[:4]), list(target[:4])

        pose_dict = {
            "odom": [round(float(v), 3) for v in robot[:4]],
            "origin": [round(float(v), 3) for v in origin[:4]],
            "map": [round(float(v), 3) for v in map_pose[:4]],
            "target_odom": [round(float(v), 3) for v in target[:4]],
            "target_map": [round(float(v), 3) for v in map_target[:4]],
            "roll": round(float(roll), 2),
            "pitch": round(float(pitch), 2),
            "recv": now,
        }
        if gt_map is not None and len(gt_map) >= 3:
            pose_dict["gt_map"] = [round(float(v), 3) for v in gt_map[:3]]
        with self.lock:
            self.pose = pose_dict
            pt = [round(map_pose[0], 3), round(map_pose[1], 3), round(map_pose[2], 3)]
            if not self.trail_map or math.hypot(
                pt[0] - self.trail_map[-1][0], pt[1] - self.trail_map[-1][1]
            ) >= 0.04:
                self.trail_map.append(pt)
                self.live_frames.append(
                    {
                        "t": round(max(0.0, time.time() - self.started_wall), 3),
                        "pose": {k: v for k, v in pose_dict.items() if k != "recv"},
                        "task": dict(self.task_status),
                    }
                )
        rec = self._recorder
        if rec is not None and rec.active:
            rec.record_pose(pose_dict)

    def clear_trail(self) -> None:
        with self.lock:
            self.trail_map.clear()
            self.live_frames.clear()

    def execute_command(self, action: str, payload: dict) -> dict:
        if action == "trail_clear":
            self.clear_trail()
            return {"ok": True, "message": "Trail cleared"}
        if action == "logs_clear":
            self.logs.clear(payload.get("node"))
            return {"ok": True, "message": "Logs cleared"}
        if self._demo_thread is not None:
            self.logs.append(
                "task_runner",
                LEVEL_INFO,
                f"[demo] Received command '{action}' payload={json.dumps(payload, ensure_ascii=False)}",
                source="demo",
            )
            return {"ok": True, "message": f"[demo] simulated '{action}'"}
        if self._cmd_handler is None:
            return {"ok": False, "message": "ROS 2 node not connected"}
        return self._cmd_handler(action, payload)

    def start_sim(self, payload: dict) -> dict:
        base_scenario = str(payload.get("scenario") or "").strip()
        if not base_scenario:
            opts = list_scenarios()
            base_scenario = opts[0] if opts else self.scene_path.name
        raw_seed = payload.get("seed")
        seed = None
        if raw_seed not in (None, "", "none"):
            seed = int(raw_seed)
        env_name = str(payload.get("env") or "clear_default").strip()
        speed = float(payload.get("speed") or 1.0)
        auto_run = bool(payload.get("auto_run", False))
        raw_domain = payload.get("domain")
        domain = int(raw_domain) if raw_domain not in (None, "") else int(self.ros_domain_id)
        sim_rate = float(payload.get("sim_rate") or 240.0)
        model_path = str(payload.get("model_path") or "").strip()
        mode = str(payload.get("mode") or "local").strip()
        remote_host = str(payload.get("remote_host") or "192.168.10.63").strip()
        max_cam_fps = float(payload.get("max_cam_fps") or 5.0)
        prior_noise_scale = float(
            payload.get("prior_noise_scale") if payload.get("prior_noise_scale") is not None else 1.0
        )

        if self._recorder is not None and self._recorder.active:
            self._recorder.stop()
        if self._tailer is not None:
            self._tailer.stop()
            self._tailer = None

        meta = self.sim.start(
            base_scenario=base_scenario,
            seed=seed,
            env_name=env_name,
            speed=speed,
            domain=domain,
            auto_run=auto_run,
            sim_rate=sim_rate,
            model_path=model_path,
            mode=mode,
            remote_host=remote_host,
            max_cam_fps=max_cam_fps,
            prior_noise_scale=prior_noise_scale,
        )
        scn_path = Path(meta["scenario_path"])
        try:
            new_scene = parse_scene(scn_path)
            with self.lock:
                self.scene = new_scene
                self.scene_path = scn_path
                self.trail_map.clear()
                self.live_frames.clear()
                self.objects = []
                self.pose = None
        except Exception as exc:  # noqa: BLE001
            self.logs.append("workbench", LEVEL_WARN, f"parse_scene failed: {exc}")

        self.launch_log = Path(meta["log_path"])
        self._tailer = LaunchLogTailer(self.launch_log, self.logs)
        self.start_recording(Path(meta["run_dir"]), record_rosbag=False)
        self.logs.append(
            "workbench",
            LEVEL_INFO,
            f"Sim started: scenario={meta['scenario']} seed={seed} env={env_name} speed={speed}x auto_run={auto_run}",
        )
        return {"ok": True, "sim": meta}

    def stop_sim(self) -> dict:
        if self._tailer is not None:
            self._tailer.stop()
            self._tailer = None
        if self._recorder is not None and self._recorder.active:
            self._recorder.stop()
        meta = self.sim.stop()
        self.logs.append("workbench", LEVEL_INFO, "Simulation stopped cleanly.")
        return {"ok": True, "sim": meta}

    def snapshot(self) -> dict:
        now_mono = time.monotonic()
        now_wall = time.time()
        with self.lock:
            pose_out: dict[str, Any] = {}
            if self.pose:
                pose_out = {k: v for k, v in self.pose.items() if k != "recv"}
                pose_out["age_s"] = round(max(0.0, now_mono - self.pose["recv"]), 2)
            trail = list(self.trail_map)
            objects = list(self.objects)
            task = dict(self.task_status)
            task["age_s"] = (
                None
                if self._task_recv is None
                else round(max(0.0, now_mono - self._task_recv), 2)
            )
            zit = dict(self.zit_status)
            zit["age_s"] = (
                None
                if self._zit_recv is None
                else round(max(0.0, now_mono - self._zit_recv), 2)
            )
            indicator = dict(self.indicator_status)
            ind_age = (
                None
                if self._indicator_recv is None
                else round(max(0.0, now_mono - self._indicator_recv), 2)
            )
            indicator["age_s"] = ind_age
            indicator["connected"] = ind_age is not None and ind_age <= 1.5

        return {
            "now": round(now_wall, 3),
            "uptime_s": round(max(0.0, now_wall - self.started_wall), 1),
            "source": "demo" if self._demo_thread is not None else "ros",
            "initial_replay": self.initial_replay,
            "ros_domain_id": self.ros_domain_id,
            "mjpeg_port": self.mjpeg_port,
            "scene_source": self.scene_path.name,
            "scene_counts": summarize_scene(self.scene),
            "recording": self.recording_status(),
            "pose": pose_out,
            "trail": trail,
            "objects": objects,
            "task": task,
            "configured_tasks": self._configured_tasks,
            "zit": zit,
            "indicator": indicator,
            "nodes": self.logs.node_summaries(),
        }

    # ---- Demo simulator --------------------------------------------------
    def start_demo(self) -> None:
        self._demo_stop.clear()
        self._demo_thread = threading.Thread(target=self._demo_loop, daemon=True)
        self._demo_thread.start()

    def stop(self) -> None:
        self._demo_stop.set()
        if self._tailer is not None:
            self._tailer.stop()
        if self._recorder is not None and self._recorder.active:
            self._recorder.stop()
        try:
            self.sim.stop()
        except Exception:  # noqa: BLE001
            pass

    def _demo_loop(self) -> None:
        demo_nodes = [
            "stonefish_simulator",
            "mcu_sim",
            "nav_sim",
            "basic_motion",
            "vision",
            "position",
            "task_runner",
        ]
        self.logs.set_online_nodes(demo_nodes)
        self.logs.append("launch", LEVEL_INFO, "Started SAUVC 2027 demo workbench stack")
        self.logs.append(
            "stonefish_simulator",
            LEVEL_INFO,
            "Loaded scenario sauvc_2027_finals.scn (240 Hz, high rendering)",
        )
        self.logs.append(
            "vision",
            LEVEL_INFO,
            "Loaded YOLO11n model SAUVC_2027_yolo11n_150ep.pt (12 classes) on CUDA:0",
        )
        self.logs.append("mcu_sim", LEVEL_INFO, "MCU simulator ready (armed=True, POS loop)")
        self.logs.append(
            "task_runner",
            LEVEL_INFO,
            "Starting task sequence: [avoid_orange_flare, pass_gate]",
        )

        origin = [0.7, 0.0, 0.04, 0.0]
        t0 = time.monotonic()
        last_log_tick = -1
        while not self._demo_stop.is_set():
            t = (time.monotonic() - t0) % 45.0
            if t < 18.0:
                frac = t / 18.0
                x = 12.3 * frac
                y = -1.6 * math.sin(math.pi * (x - 3.5) / 4.3) if 3.5 < x < 7.8 else 0.0
                z = min(0.85, 0.2 + 0.15 * t)
                target = [min(13.0, x + 1.5), 0.0 if x >= 8.0 else y, 0.85, 0.0]
                t_idx, t_name, t_status = 0, "avoid_orange_flare", 1
            elif t < 36.0:
                u = (t - 18.0) / 18.0
                if u < 0.35:
                    x = 10.8
                    y = 1.2 * math.sin(u / 0.35 * 2.0 * math.pi)
                elif u < 0.65:
                    alpha = (u - 0.35) / 0.30
                    x = 10.8
                    y = 0.5 * (1.0 - alpha)
                else:
                    alpha = (u - 0.65) / 0.35
                    x = 10.8 + 4.8 * alpha
                    y = 0.0
                z = 0.85
                target = [15.6 if u >= 0.65 else x, 0.0, 0.85, 0.0]
                t_idx, t_name, t_status = 1, "pass_gate", 1
            else:
                x, y, z = 15.6, 0.0, 0.85
                target = [15.6, 0.0, 0.85, 0.0]
                t_idx, t_name, t_status = 2, "pass_gate", 3

            if t < 0.3:
                self.clear_trail()

            task_snap = {
                "status": t_status,
                "status_name": TASK_STATUS_NAMES.get(t_status, "IDLE"),
                "current_task_index": t_idx,
                "total_tasks": 2,
                "current_task_name": t_name,
                "error_message": "",
            }
            zit_snap = {
                "is_armed": True,
                "arm_mode": 0,
                "control_level": 1,
                "control_level_name": "POS",
                "navigation_ready": True,
                "battery_voltage": 24.6,
                "cycle_time_ms": 4.1,
                "error_flags": 0,
            }
            objs = [
                {
                    "class_name": "orange_flare", "class_id": 6, "confidence": 0.91,
                    "x": 6.0, "y": 0.9, "z": 1.25,
                },
                {
                    "class_name": "gate_red_stick", "class_id": 3, "confidence": 0.88,
                    "x": 12.7, "y": -0.78, "z": 1.2,
                },
                {
                    "class_name": "gate_green_stick", "class_id": 2, "confidence": 0.86,
                    "x": 12.7, "y": 0.78, "z": 1.2,
                },
            ]
            with self.lock:
                self.task_status = task_snap
                self._task_recv = time.monotonic()
                self.zit_status = zit_snap
                self._zit_recv = time.monotonic()
                self.objects = objs
            self.update_pose(
                robot=[x, y, z, 0.0],
                target=target,
                origin=origin,
                roll=0.4 * math.sin(t),
                pitch=-0.3 * math.cos(t),
            )
            rec = self._recorder
            if rec is not None and rec.active:
                rec.record_objects(objs)
                rec.record_task(task_snap)
                rec.record_zit(zit_snap)

            tick = int(t // 2)
            if tick != last_log_tick:
                last_log_tick = tick
                if t < 18.0:
                    if 3.5 < x < 7.8:
                        self.logs.append(
                            "vision", LEVEL_WARN,
                            f"front_left detected orange_flare conf=0.91 cx=632 (x={x:.2f}m)",
                        )
                        self.logs.append(
                            "task_runner", LEVEL_INFO,
                            f"[avoid_orange_flare] flare ahead -> strafe left y={y:.2f}m",
                        )
                    else:
                        self.logs.append(
                            "basic_motion", LEVEL_INFO,
                            f"SET target=({target[0]:.2f}, {target[1]:.2f}, {target[2]:.2f})",
                        )
                elif t < 36.0:
                    self.logs.append(
                        "vision", LEVEL_INFO,
                        "front stereo: gate_red_stick(0.88) + gate_green_stick(0.86)",
                    )
                    self.logs.append(
                        "task_runner", LEVEL_INFO,
                        f"[pass_gate] stereo triangulate center_y=0.02m -> wset y={y:.2f}m",
                    )
                else:
                    self.logs.append(
                        "task_runner", LEVEL_INFO,
                        "[pass_gate] BMOVE +4.0m complete! All tasks finished.",
                    )
                if tick % 5 == 0:
                    self.logs.append(
                        "position", LEVEL_DEBUG,
                        f"3D tracker active objects=3 odom=({x:.2f},{y:.2f},{z:.2f})",
                    )
            time.sleep(0.2)


# ---------------------------------------------------------------------------
# ROS 2 Node bridge
# ---------------------------------------------------------------------------
if ROS_AVAILABLE:

    class WorkbenchRosNode(Node):
        def __init__(self, hub: WorkbenchHub):
            super().__init__("auv_workbench")
            self.hub = hub
            self._cb_group = ReentrantCallbackGroup()
            self._gt_map_xyz: Optional[list[float]] = None

            rosout_qos = QoSProfile(
                depth=500,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
            )
            self.create_subscription(
                RosLog, "/rosout", self._on_rosout, rosout_qos,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                PoseInfo, "/basic_motion/pose_info", self._on_pose, 20,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                Odometry, "/auv/odometry", self._on_gt_odom, 20,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                ObjectPositionArray, "/perception/objects", self._on_objects, 10,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                TaskStatus, "/task/status", self._on_task_status, 10,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                ZitStatus, "/zit6/state/status", self._on_zit_status, 10,
                callback_group=self._cb_group,
            )
            self.create_subscription(
                String, "/hw/indicator_status", self._on_indicator, 10,
                callback_group=self._cb_group,
            )

            self._cli_task_run = self.create_client(
                RunTask, "/task/run", callback_group=self._cb_group
            )
            self._cli_task_stop = self.create_client(
                Trigger, "/task/stop", callback_group=self._cb_group
            )
            self._cli_task_exec = self.create_client(
                ExecTask, "/task/exec", callback_group=self._cb_group
            )
            self._cli_hold = self.create_client(
                Trigger, "/basic_motion/hold", callback_group=self._cb_group
            )
            self._cli_estop = self.create_client(
                Trigger, "/basic_motion/estop", callback_group=self._cb_group
            )
            self._cli_clear_estop = self.create_client(
                Trigger, "/basic_motion/clear_estop", callback_group=self._cb_group
            )

            self.create_timer(1.5, self._poll_graph, callback_group=self._cb_group)
            self.hub.set_command_handler(self.handle_command)

        def _poll_graph(self) -> None:
            try:
                self.hub.logs.set_online_nodes(self.get_node_names())
            except Exception:  # noqa: BLE001
                pass

        def _on_rosout(self, msg: RosLog) -> None:
            node_name = normalize_node_name(msg.name)
            if node_name == "auv_workbench":
                return
            ts = msg.stamp.sec + msg.stamp.nanosec * 1e-9
            if ts <= 0:
                ts = time.time()
            self.hub.logs.append(
                node_name, int(msg.level), msg.msg, source="rosout", ts=ts
            )

        def _on_gt_odom(self, msg: Odometry) -> None:
            p = msg.pose.pose.position
            self._gt_map_xyz = [float(p.x), float(p.y), float(p.z)]

        def _on_pose(self, msg: PoseInfo) -> None:
            self.hub.update_pose(
                robot=[msg.robot_x, msg.robot_y, msg.robot_z, msg.robot_yaw],
                target=[msg.target_x, msg.target_y, msg.target_z, msg.target_yaw],
                origin=[msg.origin_x, msg.origin_y, msg.origin_z, msg.origin_yaw],
                roll=float(msg.robot_roll),
                pitch=float(msg.robot_pitch),
                gt_map=self._gt_map_xyz,
            )

        def _on_objects(self, msg: ObjectPositionArray) -> None:
            # position.py already reconstructs map coordinates before triangulation,
            # so ObjectPosition.world_{x,y,z} is already in the map frame (do NOT apply
            # odom_to_map() again or every object shifts/rotates by +origin!).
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
            with self.hub.lock:
                self.hub.objects = items
            rec = self.hub._recorder
            if rec is not None and rec.active:
                rec.record_objects(items)

        def _on_task_status(self, msg: TaskStatus) -> None:
            st = int(msg.status)
            snap = {
                "status": st,
                "status_name": TASK_STATUS_NAMES.get(st, str(st)),
                "current_task_index": int(msg.current_task_index),
                "total_tasks": int(msg.total_tasks),
                "current_task_name": str(msg.current_task_name),
                "error_message": str(msg.error_message),
            }
            with self.hub.lock:
                self.hub.task_status = snap
                self.hub._task_recv = time.monotonic()
            rec = self.hub._recorder
            if rec is not None and rec.active:
                rec.record_task(snap)

        def _on_zit_status(self, msg: ZitStatus) -> None:
            lvl = int(msg.control_level)
            snap = {
                "is_armed": bool(msg.is_armed),
                "arm_mode": int(msg.arm_mode),
                "control_level": lvl,
                "control_level_name": CONTROL_LEVEL_NAMES.get(lvl, str(lvl)),
                "navigation_ready": bool(msg.navigation_ready),
                "battery_voltage": round(float(msg.battery_voltage), 2),
                "cycle_time_ms": round(float(msg.cycle_time_ms), 2),
                "error_flags": int(msg.error_flags),
            }
            with self.hub.lock:
                self.hub.zit_status = snap
                self.hub._zit_recv = time.monotonic()
            rec = self.hub._recorder
            if rec is not None and rec.active:
                rec.record_zit(snap)

        def _on_indicator(self, msg: String) -> None:
            try:
                data = json.loads(msg.data)
            except Exception:  # noqa: BLE001
                data = {"raw": msg.data}
            with self.hub.lock:
                self.hub.indicator_status = data if isinstance(data, dict) else {"value": data}
                self.hub._indicator_recv = time.monotonic()

        def _call_sync(self, client: Any, req: Any, timeout_s: float = 3.0) -> dict:
            if not client.wait_for_service(timeout_sec=1.0):
                return {"ok": False, "message": f"Service {client.srv_name} unavailable"}
            fut = client.call_async(req)
            ev = threading.Event()
            fut.add_done_callback(lambda _f: ev.set())
            if not ev.wait(timeout=timeout_s):
                return {"ok": False, "message": f"Service {client.srv_name} timed out"}
            try:
                res = fut.result()
                return {
                    "ok": bool(getattr(res, "success", True)),
                    "message": str(getattr(res, "message", "ok")),
                }
            except Exception as exc:  # noqa: BLE001
                return {"ok": False, "message": f"Service error: {exc}"}

        def handle_command(self, action: str, payload: dict) -> dict:
            if action == "task_run":
                req = RunTask.Request()
                req.task_name = str(payload.get("task_name", ""))
                req.start = True
                return self._call_sync(self._cli_task_run, req)
            if action == "task_stop":
                return self._call_sync(self._cli_task_stop, Trigger.Request())
            if action == "task_exec":
                req = ExecTask.Request()
                req.task_name = str(payload.get("task_name", ""))
                params = payload.get("params_json", "{}")
                if isinstance(params, dict):
                    params = json.dumps(params, ensure_ascii=False)
                req.params_json = str(params)
                req.timeout = float(payload.get("timeout", 0.0))
                return self._call_sync(self._cli_task_exec, req, timeout_s=5.0)
            if action == "motion_hold":
                return self._call_sync(self._cli_hold, Trigger.Request())
            if action == "motion_estop":
                return self._call_sync(self._cli_estop, Trigger.Request())
            if action == "motion_clear_estop":
                return self._call_sync(self._cli_clear_estop, Trigger.Request())
            return {"ok": False, "message": f"Unknown action: {action}"}


# ---------------------------------------------------------------------------
# HTTP server
# ---------------------------------------------------------------------------
def _downsample_frames(frames: list[dict], max_frames: int = 3500) -> list[dict]:
    if len(frames) <= max_frames:
        return frames
    step = len(frames) / float(max_frames)
    out = [frames[int(i * step)] for i in range(max_frames - 1)]
    out.append(frames[-1])
    return out


def make_handler(hub: WorkbenchHub, html_path: Path):
    admin_password = os.environ.get("WORKBENCH_ADMIN_PASSWORD", "Helium")
    auth_lock = threading.Lock()
    admin_sessions: set[str] = set()
    cookie_name = "wb_session"

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format: str, *args: Any) -> None:  # noqa: A002
            return

        def _get_session_token(self) -> str:
            hdr_token = (self.headers.get("X-WB-Token") or "").strip()
            if hdr_token:
                return hdr_token
            raw_cookie = self.headers.get("Cookie", "")
            if not raw_cookie:
                return ""
            jar = SimpleCookie()
            try:
                jar.load(raw_cookie)
            except Exception:  # noqa: BLE001
                return ""
            morsel = jar.get(cookie_name)
            return morsel.value if morsel else ""

        def _is_authenticated(self) -> bool:
            token = self._get_session_token()
            if not token:
                return False
            with auth_lock:
                return token in admin_sessions

        def _send_bytes(
            self,
            body: bytes,
            content_type: str,
            status: int = 200,
            filename: Optional[str] = None,
            extra_headers: Optional[list[tuple[str, str]]] = None,
        ) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            if filename:
                self.send_header("Content-Disposition", f'attachment; filename="{filename}"')
            if extra_headers:
                for k, v in extra_headers:
                    self.send_header(k, v)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _send_json(
            self,
            data: Any,
            status: int = 200,
            extra_headers: Optional[list[tuple[str, str]]] = None,
        ) -> None:
            self._send_bytes(
                json.dumps(data, ensure_ascii=False).encode("utf-8"),
                "application/json; charset=utf-8",
                status=status,
                extra_headers=extra_headers,
            )

        def _send_text(
            self,
            text: str,
            content_type: str = "text/plain; charset=utf-8",
            status: int = 200,
            filename: Optional[str] = None,
        ) -> None:
            self._send_bytes(text.encode("utf-8"), content_type, status, filename)

        def do_GET(self) -> None:  # noqa: N802
            parsed = urlparse(self.path)
            path = parsed.path
            qs = parse_qs(parsed.query)

            if path in ("/", "/index.html"):
                try:
                    self._send_text(
                        html_path.read_text(encoding="utf-8"),
                        "text/html; charset=utf-8",
                    )
                except OSError as exc:
                    self._send_text(f"UI missing: {exc}", status=500)
                return

            if path == "/api/auth/status":
                authed = self._is_authenticated()
                self._send_json({
                    "authenticated": authed,
                    "role": "admin" if authed else "guest",
                })
                return

            if path == "/api/scene":
                self._send_json(hub.scene)
                return

            if path == "/api/state":
                self._send_json(hub.snapshot())
                return

            if path == "/api/vision/status":
                vision_host = (hub.sim.status().get("vision_host") or os.environ.get("YOULONG_VISION_HOST", "127.0.0.1")).strip()
                self._send_json(_fetch_vision_status(hub.mjpeg_port, host=vision_host) if "host" in _fetch_vision_status.__code__.co_varnames else _fetch_vision_status(hub.mjpeg_port))
                return

            if path.startswith("/api/vision/snapshot/"):
                stream_name = path[len("/api/vision/snapshot/"):].strip("/")
                if stream_name not in _VALID_VISION_STREAMS:
                    self._send_json({"ok": False, "error": "invalid stream"}, status=400)
                    return
                vision_host = (hub.sim.status().get("vision_host") or os.environ.get("YOULONG_VISION_HOST", "127.0.0.1")).strip()
                upstream_url = f"http://{vision_host}:{int(hub.mjpeg_port)}/snapshot/{stream_name}"
                try:
                    req = Request(upstream_url, method="GET")
                    with _LOCAL_OPENER.open(req, timeout=2.0) as resp:
                        body = resp.read()
                    self._send_bytes(body, "image/jpeg")
                except (HTTPError, URLError, TimeoutError, OSError) as exc:
                    self._send_json(
                        {"ok": False, "error": f"snapshot unavailable: {exc}", "stream": stream_name},
                        status=503,
                    )
                return

            if path == "/api/logs":
                node = (qs.get("node") or ["__all__"])[0]
                since = int((qs.get("since") or ["0"])[0] or 0)
                min_level = int((qs.get("min_level") or ["0"])[0] or 0)
                q = (qs.get("q") or [""])[0]
                limit = int((qs.get("limit") or ["600"])[0] or 600)
                self._send_json(
                    hub.logs.query(
                        node=node, since=since, min_level=min_level, q=q, limit=limit
                    )
                )
                return

            if path == "/api/logs/export":
                node = (qs.get("node") or ["__all__"])[0]
                safe = re.sub(r"[^A-Za-z0-9_.\-]", "_", node)
                self._send_text(
                    hub.logs.export_text(node=node), filename=f"auv_live_{safe}.log"
                )
                return

            if path == "/api/live/export/csv":
                with hub.lock:
                    frames = list(hub.live_frames)
                self._send_text(
                    export_trajectory_csv(frames),
                    "text/csv; charset=utf-8",
                    filename="auv_live_trajectory.csv",
                )
                return

            if path == "/api/live/export/png":
                focus = (qs.get("focus") or ["mission"])[0]
                with hub.lock:
                    trail = list(hub.trail_map)
                    objs = list(hub.objects)
                png = render_trajectory_png_bytes(
                    hub.scene,
                    trail,
                    title=f"YouLong AUV Live Trajectory ({hub.scene_path.name})",
                    subtitle=f"Points: {len(trail)} | Exported {datetime.now().strftime('%Y-%m-%d %H:%M:%S')}",
                    focus=focus,
                    objects=objs,
                )
                self._send_bytes(png, "image/png", filename="auv_live_trajectory.png")
                return

            if path == "/api/runs":
                self._send_json({"runs": hub.list_runs()})
                return

            if path == "/api/sim/options":
                self._send_json({
                    "scenarios": list_scenarios(),
                    "envs": list_env_presets(),
                    "sim": hub.sim.status(),
                })
                return

            if path == "/api/sim/status":
                self._send_json(hub.sim.status())
                return

            if path == "/api/tasks/config":
                try:
                    self._send_json(
                        read_tasks_config(hub.tasks_config) if hub.tasks_config else read_tasks_config()
                    )
                except Exception as exc:  # noqa: BLE001
                    self._send_json({"ok": False, "message": str(exc)}, status=500)
                return

            # Replay endpoints: /api/runs/<run_id>/<subpath>
            m_run = re.match(r"^/api/runs/([^/]+)/(.+)$", path)
            if m_run:
                run_id = unquote(m_run.group(1))
                sub = m_run.group(2)
                force = (qs.get("reload") or ["0"])[0] == "1"
                try:
                    sess = hub.get_replay_session(run_id, force_reload=force)
                except Exception as exc:  # noqa: BLE001
                    self._send_json({"error": str(exc)}, status=404)
                    return

                if sub == "summary":
                    self._send_json(summarize_session(sess))
                    return
                if sub == "timeline":
                    self._send_json(
                        {
                            "id": sess["id"],
                            "path": sess["path"],
                            "kind": sess["kind"],
                            "meta": sess["meta"],
                            "scene": sess["scene"],
                            "summary": summarize_session(sess),
                            "frames": _downsample_frames(sess["frames"], 3500),
                            "logs": sess["logs"][-15000:],
                            "nodes": sess["nodes"],
                            "events": sess["events"],
                        }
                    )
                    return
                if sub == "export/csv":
                    safe = re.sub(r"[^A-Za-z0-9_.\-]", "_", sess["id"])
                    self._send_text(
                        export_trajectory_csv(sess["frames"]),
                        "text/csv; charset=utf-8",
                        filename=f"{safe}_trajectory.csv",
                    )
                    return
                if sub == "export/logs":
                    node = (qs.get("node") or ["__all__"])[0]
                    min_level = int((qs.get("min_level") or ["0"])[0] or 0)
                    q = (qs.get("q") or [""])[0]
                    safe = re.sub(r"[^A-Za-z0-9_.\-]", "_", f"{sess['id']}_{node}")
                    self._send_text(
                        export_logs_text(
                            sess["logs"], node=node, min_level=min_level, q=q
                        ),
                        filename=f"{safe}.log",
                    )
                    return
                if sub == "export/png":
                    focus = (qs.get("focus") or ["mission"])[0]
                    trail = [
                        fr["pose"]["map"][:3]
                        for fr in sess["frames"]
                        if (fr.get("pose") or {}).get("map")
                    ]
                    summ = summarize_session(sess)
                    safe = re.sub(r"[^A-Za-z0-9_.\-]", "_", sess["id"])
                    png = render_trajectory_png_bytes(
                        sess["scene"],
                        trail,
                        title=f"Run {sess['id']} ({sess['meta'].get('scene_name', '')})",
                        subtitle=(
                            f"Duration: {summ['duration_s']}s | Distance: {summ['distance_xy_m']}m | "
                            f"Tasks: {', '.join(summ['tasks_seen']) or 'none'} | "
                            f"Errors: {summ['error_count']}"
                        ),
                        focus=focus,
                    )
                    self._send_bytes(
                        png, "image/png", filename=f"{safe}_trajectory.png"
                    )
                    return

            self._send_json({"error": "not found"}, status=404)

        def do_POST(self) -> None:  # noqa: N802
            parsed = urlparse(self.path)
            length = int(self.headers.get("Content-Length", "0") or 0)
            raw = self.rfile.read(min(length, 65536)) if length > 0 else b"{}"
            try:
                payload = json.loads(raw.decode("utf-8") or "{}")
            except Exception:  # noqa: BLE001
                payload = {}

            if parsed.path == "/api/auth/login":
                pw = str(payload.get("password", "")).strip()
                if not hmac.compare_digest(pw.encode("utf-8"), admin_password.encode("utf-8")):
                    self._send_json({"ok": False, "message": "密码错误"}, status=403)
                    return
                token = secrets.token_urlsafe(32)
                with auth_lock:
                    admin_sessions.add(token)
                self._send_json(
                    {"ok": True, "authenticated": True, "role": "admin", "token": token},
                    extra_headers=[(
                        "Set-Cookie",
                        f"{cookie_name}={token}; HttpOnly; SameSite=Lax; Path=/",
                    )],
                )
                return

            if parsed.path == "/api/auth/logout":
                token = self._get_session_token()
                if token:
                    with auth_lock:
                        admin_sessions.discard(token)
                self._send_json(
                    {"ok": True, "authenticated": False, "role": "guest"},
                    extra_headers=[(
                        "Set-Cookie",
                        f"{cookie_name}=; Max-Age=0; HttpOnly; SameSite=Lax; Path=/",
                    )],
                )
                return

            # All mutating operations below require admin authentication.
            if not self._is_authenticated():
                self._send_json(
                    {
                        "ok": False,
                        "auth_required": True,
                        "message": "当前为访客模式（只读），请先登录管理员密码",
                    },
                    status=401,
                )
                return

            if parsed.path.startswith("/api/cmd/"):
                action = parsed.path[len("/api/cmd/"):]
                res = hub.execute_command(action, payload)
                self._send_json(res, status=200 if res.get("ok") else 400)
                return

            if parsed.path == "/api/record/start":
                res = hub.start_recording(
                    record_rosbag=bool(payload.get("rosbag", False))
                )
                self._send_json(res)
                return

            if parsed.path == "/api/record/stop":
                self._send_json(hub.stop_recording())
                return

            if parsed.path == "/api/sim/start":
                try:
                    self._send_json(hub.start_sim(payload))
                except Exception as exc:  # noqa: BLE001
                    self._send_json({"ok": False, "message": str(exc)}, status=400)
                return

            if parsed.path == "/api/sim/stop":
                self._send_json(hub.stop_sim())
                return

            if parsed.path == "/api/tasks/config":
                raw_text = str(payload.get("raw", ""))
                try:
                    res = write_tasks_config(raw_text)
                    self._send_json(res)
                except Exception as exc:  # noqa: BLE001
                    self._send_json({"ok": False, "message": str(exc)}, status=400)
                return

            if parsed.path == "/api/runs/load":
                raw_path = str(payload.get("path", "")).strip()
                if not raw_path:
                    self._send_json({"ok": False, "message": "path required"}, status=400)
                    return
                try:
                    self._send_json(hub.register_custom_run(raw_path))
                except Exception as exc:  # noqa: BLE001
                    self._send_json({"ok": False, "message": str(exc)}, status=400)
                return

            self._send_json({"error": "not found"}, status=404)

    return Handler


def create_server(
    hub: WorkbenchHub, host: str = "127.0.0.1", port: int = 8098
) -> ThreadingHTTPServer:
    html_path = HERE / "workbench.html"
    ThreadingHTTPServer.allow_reuse_address = True
    return ThreadingHTTPServer((host, int(port)), make_handler(hub, html_path))


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------
def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="YouLong AUV Workbench Server")
    parser.add_argument("--scene", type=Path, default=DEFAULT_SCENE,
                        help="Stonefish .scn file for 2D arena visualization")
    parser.add_argument("--host", default="127.0.0.1", help="HTTP bind address")
    parser.add_argument("--port", type=int, default=8098, help="HTTP server port")
    parser.add_argument("--mjpeg-port", type=int,
                        default=int(os.environ.get("YOULONG_MJPEG_PORT", "8090")),
                        help="vision.py MJPEG stream port")
    parser.add_argument("--launch-log", type=Path, default=None,
                        help="Optional ros2 launch stdout/stderr log file to tail")
    parser.add_argument("--runs-dir", type=Path, default=DEFAULT_RUNS_ROOT,
                        help="Directory containing saved runs (default: youlong/runs)")
    parser.add_argument("--record-dir", type=Path, default=None,
                        help="Auto-start recording into this directory on launch")
    parser.add_argument("--rosbag", action="store_true",
                        help="Also record a rosbag2 alongside session.jsonl")
    parser.add_argument("--tasks-config", type=Path, default=DEFAULT_TASKS_CONFIG,
                        help="Task list JSON shown in the workbench")
    parser.add_argument("--replay", default="",
                        help="Start in Replay Mode with this run ID/path (or 'latest')")
    parser.add_argument("--demo", action="store_true",
                        help="Run offline demo simulation without ROS 2")
    args = parser.parse_args(argv)

    scene = parse_scene(args.scene)
    hub = WorkbenchHub(
        scene,
        scene_path=args.scene,
        mjpeg_port=args.mjpeg_port,
        tasks_config=args.tasks_config,
        launch_log=args.launch_log,
        runs_root=args.runs_dir,
        record_dir=args.record_dir,
        record_rosbag=args.rosbag,
        initial_replay=args.replay,
    )

    ros_node = None
    executor = None

    if args.replay:
        mode = "replay"
    elif args.demo or not ROS_AVAILABLE:
        if not args.demo and not ROS_AVAILABLE:
            print("[workbench] ROS 2 not sourced; falling back to --demo mode.",
                  file=sys.stderr)
        hub.start_demo()
        mode = "demo"
    else:
        rclpy.init(args=None)
        ros_node = WorkbenchRosNode(hub)
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(ros_node)
        threading.Thread(target=executor.spin, daemon=True).start()
        mode = "ros"

    server = create_server(hub, host=args.host, port=args.port)
    url = f"http://{args.host}:{args.port}/"
    print(f"[workbench] Listening on {url} (scene={args.scene.name}, mode={mode})",
          flush=True)

    import signal

    def _fast_shutdown(_signum, _frame):
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, _fast_shutdown)
    signal.signal(signal.SIGTERM, _fast_shutdown)

    try:
        server.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()
        hub.stop()
        if executor is not None:
            try:
                executor.shutdown(timeout_sec=0.3)
            except TypeError:
                executor.shutdown()
        if ros_node is not None:
            try:
                ros_node.destroy_node()
            except Exception:  # noqa: BLE001
                pass
        if ROS_AVAILABLE and rclpy.ok():
            try:
                rclpy.shutdown()
            except Exception:  # noqa: BLE001
                pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
