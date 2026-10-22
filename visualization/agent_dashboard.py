#!/usr/bin/env python3
"""游龙 Agent 可视化面板（ROS 2 + 浏览器，无第三方 Web 依赖）。

展示内容
--------
* 场景俯视图：从 Stonefish ``.scn`` 解析出的泳池边界、导航门、橙色/彩色 flare、
  鼓、target mat、起点区；AUV 实时位姿/朝向/轨迹、当前运动目标、感知目标。
* Agent 提示词（mission prompt，来自 ``/agent/status`` 或 episode meta.json）。
* Agent 最新输出：thought / skill / params / 结果 / 延迟 / 图像帧号。
* 工具调用时间线：读取最新 episode 的 ``decisions.jsonl``，实时增量刷新。
* 运行状态：backend/model、mission 状态、阶段、deadline、使能门、心跳。

架构
----
一个 rclpy 节点（订阅 PoseInfo/AgentStatus/Objects/Heartbeat）+ 一个 episode
日志 tailer + 标准库 ``ThreadingHTTPServer``。浏览器每 250 ms 轮询
``/api/state``，所以不需要 websocket/rosbridge。

启动::

    source /opt/ros/jazzy/setup.bash
    source workspace_auv/install/setup.bash
    python3 visualization/agent_dashboard.py \
        --scene workspace_sim/src/stonefish_ros2/Data/sauvc_2026_finals.scn \
        --port 8099
    # 浏览器打开 http://127.0.0.1:8099
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Optional

HERE = Path(__file__).resolve().parent
REPO = HERE.parent

DEFAULT_SCENE = (REPO / "workspace_sim" / "src" / "stonefish_ros2" / "Data"
                 / "sauvc_2026_finals.scn")
DEFAULT_EPISODES = REPO / "youlong" / "episodes"

try:  # imported lazily enough to let --demo run without ROS sourced
    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String, UInt32
    from uv_msgs.msg import ObjectPositionArray, PoseInfo
    ROS_AVAILABLE = True
except Exception:  # noqa: BLE001 - optional dependency at runtime
    rclpy = None  # type: ignore
    Node = object  # type: ignore
    ROS_AVAILABLE = False

from scene_parser import odom_to_map, parse_scene, summarize_scene  # noqa: E402


# ---------------------------------------------------------------------------
# shared state
# ---------------------------------------------------------------------------
class Hub:
    def __init__(self, scene: dict, episodes_root: Path):
        self.scene = scene
        self.episodes_root = Path(episodes_root)
        self.lock = threading.Lock()
        self.started = time.time()
        self.pose: Optional[dict] = None
        self.agent_status: dict = {}
        self.indicator_status: dict = {}
        self.indicator_at = None
        self.heartbeat_at: Optional[float] = None
        self.objects: list[dict] = []
        self.episode: str = ""
        self.mission_prompt: str = ""
        self.meta: dict = {}
        self.decisions: list[dict] = []
        self.decisions_total = 0
        self._episode_watch = EpisodeWatcher(self)
        self._demo_thread: Optional[threading.Thread] = None

    # ---- serialization ---------------------------------------------------
    def snapshot(self) -> dict:
        now = time.monotonic()
        now_wall = time.time()
        with self.lock:
            pose = dict(self.pose) if self.pose else None
            status = dict(self.agent_status or {})
            objects = list(self.objects)
            decisions = list(self.decisions[-200:])
            mission_prompt = self.mission_prompt
            meta = dict(self.meta)
            episode = self.episode
            heartbeat_age = (None if self.heartbeat_at is None
                             else round(now - self.heartbeat_at, 2))
            total = self.decisions_total
            indicator=dict(self.indicator_status)
            indicator_age=None if self.indicator_at is None else max(0.,now-self.indicator_at)
            indicator.update(age_s=indicator_age,connected=indicator_age is not None and indicator_age<=1.5)

        pose_out: dict = {}
        if pose:
            origin = pose.get("origin") or [0.0, 0.0, 0.0, 0.0]
            robot = pose.get("robot") or [0.0, 0.0, 0.0, 0.0]
            target = pose.get("target") or [0.0, 0.0, 0.0, 0.0]
            try:
                map_pose = list(odom_to_map(robot, origin))
                map_target = list(odom_to_map(target, origin))
            except Exception:  # noqa: BLE001
                map_pose, map_target = [], []
            pose_out = {
                "odom": [round(float(v), 3) for v in robot[:4]],
                "origin": [round(float(v), 3) for v in origin[:4]],
                "map": [round(v, 3) for v in map_pose],
                "target_map": [round(v, 3) for v in map_target],
                "age_s": round(now - pose["recv"], 2) if "recv" in pose else None,
                "stamp": pose.get("stamp"),
            }

        return {
            "now": round(now_wall, 3),
            "scene": {"arena": self.scene.get("arena"),
                      "counts": summarize_scene(self.scene)},
            "episode": episode,
            "mission_prompt": mission_prompt,
            "meta": meta,
            "backend": meta.get("backend") or status.get("backend") or {},
            "status": status,
            "heartbeat_age_s": heartbeat_age,
            "indicator":indicator,
            "actuation_enabled": status.get("actuation_enabled"),
            "pose": pose_out,
            "objects": objects,
            "decisions": decisions,
            "decisions_total": total,
            "source": "demo" if self._demo_thread is not None else "ros",
        }

    def demo(self) -> None:
        """No ROS: animate a plausible AUV path so the UI can be checked."""
        self._demo_thread = threading.Thread(target=self._demo_loop, daemon=True)
        self._demo_thread.start()

    def _demo_loop(self) -> None:
        t0 = time.monotonic()
        origin = (0.7, 0.0, 0.04, 0.0)
        x = 0.0
        trail = []
        while True:
            t = time.monotonic() - t0
            x = min(20.0, 0.9 * t)
            y = -1.0 * (1.0 - min(1.0, x / 14.0))
            z = 0.8 * min(1.0, t / 8.0)
            trail.append((x, y))
            with self.lock:
                self.pose = {"origin": list(origin),
                             "robot": [x, y, z, 0.0],
                             "target": [min(20.0, x + 2.0), y, z, 0.0],
                             "recv": time.monotonic()}
                self.agent_status = {
                    "mission": {"status": "demo", "running": True,
                                "step": int(t // 4), "phase": "acting",
                                "goal": "demo"},
                    "backend": "demo", "actuation_enabled": True,
                    "last_skill": {"name": "travel_body", "ok": True},
                }
                self.heartbeat_at = time.monotonic()
            time.sleep(0.25)


# ---------------------------------------------------------------------------
# episode log tailer
# ---------------------------------------------------------------------------
def _compact(rec: dict) -> dict:
    digest = rec.get("observation_digest") or {}
    parsed = rec.get("parsed_action") or {}
    call = rec.get("skill_call") or {}
    result = rec.get("skill_result") or {}
    data = result.get("data") or {}
    backend = rec.get("backend") or {}
    thought = (rec.get("thought") or parsed.get("thought")
               or (parsed.get("final") or {}).get("report") or "")
    return {
        "seq": rec.get("seq", rec.get("mission_step")),
        "ts": rec.get("ts"),
        "thought": str(thought)[:600],
        "skill": call.get("skill") or parsed.get("skill") or (
            "final" if "final" in parsed else ""),
        "params": call.get("params") or parsed.get("params") or {},
        "final": parsed.get("final"),
        "ok": bool(result.get("success", False)),
        "message": str(result.get("message") or ""),
        "code": data.get("code") if isinstance(data, dict) else None,
        "latency_ms": backend.get("latency_ms"),
        "model": backend.get("model") or backend.get("kind"),
        "pose": digest.get("pose"),
        "origin": digest.get("origin"),
        "objects": digest.get("objects"),
        "front_image": digest.get("front_image"),
        "kind": rec.get("kind"),
        "validation": rec.get("validation"),
        "guard_override": str(rec.get("guard_override") or ""),
        "proposed_decision": rec.get("proposed_decision"),
        "mission_phase": ((rec.get("observation") or {}).get("mission_guard") or {}).get("phase"),
        "llm_output": str(rec.get("llm_output") or "")[:2000],
    }


class EpisodeWatcher:
    """Find the newest episode and stream decisions.jsonl incrementally."""

    def __init__(self, hub: Hub, poll_s: float = 0.3):
        self.hub = hub
        self.poll_s = poll_s
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._stop = threading.Event()
        self._episode: Optional[Path] = None
        self._offset = 0
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()

    def _latest_episode(self) -> Optional[Path]:
        root = self.hub.episodes_root
        if not root.is_dir():
            return None
        candidates = [p for p in root.iterdir()
                      if p.is_dir() and (p / "meta.json").is_file()]
        if not candidates:
            return None
        return max(candidates, key=lambda p: (p.stat().st_mtime, p.name))

    def _load_meta(self, episode: Path) -> dict:
        try:
            return json.loads((episode / "meta.json").read_text(
                encoding="utf-8"))
        except Exception:  # noqa: BLE001
            return {}

    def _select_episode(self, episode: Path) -> None:
        meta = self._load_meta(episode)
        mission = meta.get("mission") or {}
        prompt = mission.get("goal") or ""
        with self.hub.lock:
            self.hub.episode = episode.name
            self.hub.meta = meta
            self.hub.mission_prompt = prompt if isinstance(prompt, str) else ""
            self.hub.decisions = []
            self.hub.decisions_total = 0
        self._episode = episode
        self._offset = 0

    def _loop(self) -> None:
        while not self._stop.is_set():
            try:
                episode = self._latest_episode()
                if episode is not None and episode != self._episode:
                    self._select_episode(episode)
                if self._episode is not None:
                    self._read_growth()
            except Exception as exc:  # noqa: BLE001 - keep the dashboard alive
                print(f"[dashboard] episode watcher: {exc}", file=sys.stderr)
            time.sleep(self.poll_s)

    def _read_growth(self) -> None:
        path = self._episode / "decisions.jsonl"
        if not path.is_file():
            return
        size = path.stat().st_size
        if size < self._offset:      # truncated / new writer
            self._offset = 0
            with self.hub.lock:
                self.hub.decisions = []
                self.hub.decisions_total = 0
        if size == self._offset:
            return
        with path.open("r", encoding="utf-8") as fh:
            fh.seek(self._offset)
            chunk = fh.read()
            self._offset = fh.tell()
        for line in chunk.splitlines():
            line = line.strip()
            if not line:
                continue
            try:
                record = json.loads(line)
            except Exception:  # noqa: BLE001
                continue
            compact = _compact(record)
            with self.hub.lock:
                self.hub.decisions.append(compact)
                self.hub.decisions_total += 1
                if len(self.hub.decisions) > 500:
                    self.hub.decisions = self.hub.decisions[-500:]


# ---------------------------------------------------------------------------
# ROS node
# ---------------------------------------------------------------------------
if ROS_AVAILABLE:
    class DashboardNode(Node):  # type: ignore[misc,valid-type]
        def __init__(self, hub: Hub):
            super().__init__("agent_dashboard")
            self.hub = hub
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            latched = QoSProfile(depth=1,
                                 reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.create_subscription(PoseInfo, "/basic_motion/pose_info",
                                     self._pose_cb, 10)
            self.create_subscription(String,"/hw/indicator_status",self._indicator_cb,10)
            self.create_subscription(String, "/agent/status",
                                     self._status_cb, 10)
            self.create_subscription(ObjectPositionArray, "/perception/objects",
                                     self._objects_cb, 10)
            self.create_subscription(UInt32, "/agent/heartbeat",
                                     self._heartbeat_cb, 10)
            self.create_subscription(String, "/supervisor/status",
                                     self._supervisor_cb, 10)
            self.get_logger().info(
                f"agent_dashboard ready: scene={hub.scene.get('source')}")

        def _indicator_cb(self,msg):
            try:
                value=json.loads(msg.data)
                if not isinstance(value,dict):return
            except (ValueError,TypeError):return
            with self.hub.lock:
                self.hub.indicator_status=value
                self.hub.indicator_at=time.monotonic()

        def _pose_cb(self, msg: PoseInfo):
            with self.hub.lock:
                self.hub.pose = {
                    "origin": [float(msg.origin_x), float(msg.origin_y),
                               float(msg.origin_z), float(msg.origin_yaw)],
                    "robot": [float(msg.robot_x), float(msg.robot_y),
                              float(msg.robot_z), float(msg.robot_yaw)],
                    "target": [float(msg.target_x), float(msg.target_y),
                               float(msg.target_z), float(msg.target_yaw)],
                    "recv": time.monotonic(),
                    "stamp": round(float(msg.stamp.sec)
                                   + float(msg.stamp.nanosec) * 1e-9, 3),
                }

        def _status_cb(self, msg: String):
            try:
                payload = json.loads(msg.data) if msg.data else {}
            except Exception:  # noqa: BLE001
                payload = {"raw": str(msg.data)[:500]}
            with self.hub.lock:
                self.hub.agent_status = payload if isinstance(payload, dict) else {}
                if not self.hub.mission_prompt:
                    goal = ((payload.get("mission") or {}).get("goal")
                            if isinstance(payload, dict) else "")
                    if goal:
                        self.hub.mission_prompt = str(goal)

        def _objects_cb(self, msg: ObjectPositionArray):
            objs = []
            for obj in msg.objects:
                objs.append({
                    "class": str(obj.class_name),
                    "class_id": int(obj.class_id),
                    "instance": int(obj.instance_id),
                    "x": float(obj.world_x), "y": float(obj.world_y),
                    "z": float(obj.world_z),
                    "confidence": float(obj.confidence),
                    "num_obs": int(obj.num_observations),
                    "localization": {
                        key: getattr(obj, key, None) for key in (
                            "localization_quality", "baseline_m", "effective_baseline_m",
                            "parallax_deg", "independent_views", "observation_frames",
                            "ray_residual_m", "support_ratio")
                    },
                    "last_observed": (
                        float(obj.last_observed.sec) + float(obj.last_observed.nanosec)*1e-9
                        if hasattr(obj, "last_observed") else None),
                })
            with self.hub.lock:
                self.hub.objects = objs

        def _heartbeat_cb(self, _msg: UInt32):
            with self.hub.lock:
                self.hub.heartbeat_at = time.monotonic()

        def _supervisor_cb(self, msg: String):
            try:
                payload = json.loads(msg.data) if msg.data else {}
            except Exception:  # noqa: BLE001
                return
            with self.hub.lock:
                status = dict(self.hub.agent_status or {})
                status["supervisor"] = payload
                self.hub.agent_status = status


# ---------------------------------------------------------------------------
# HTTP
# ---------------------------------------------------------------------------
def make_handler(hub: Hub):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, _fmt, *args):  # quiet
            return

        def _send(self, body: bytes, content_type: str,
                  status: int = 200) -> None:
            self.send_response(status)
            self.send_header("Content-Type", content_type)
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):  # noqa: N802 - stdlib API
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                try:
                    html = (HERE / "dashboard.html").read_bytes()
                except OSError as exc:
                    self._send(f"dashboard.html missing: {exc}".encode(),
                               "text/plain; charset=utf-8", 500)
                    return
                self._send(html, "text/html; charset=utf-8")
            elif path == "/api/state":
                try:
                    body = json.dumps(hub.snapshot(), ensure_ascii=False,
                                      allow_nan=False)
                except Exception as exc:  # noqa: BLE001
                    self._send(json.dumps({"error": str(exc)}).encode(),
                               "application/json", 500)
                    return
                self._send(body.encode(), "application/json; charset=utf-8")
            elif path == "/api/scene":
                body = json.dumps(hub.scene, ensure_ascii=False)
                self._send(body.encode(), "application/json; charset=utf-8")
            elif path == "/healthz":
                self._send(b"ok", "text/plain")
            elif path == "/favicon.ico":
                self._send(b"", "image/x-icon", 204)
            else:
                self._send(b"not found", "text/plain", 404)

    return Handler


# ---------------------------------------------------------------------------
# main
# ---------------------------------------------------------------------------
def main(argv: Optional[list[str]] = None) -> int:
    parser = argparse.ArgumentParser(
        description="YouLong AUV agent dashboard (ROS 2 + browser)")
    parser.add_argument("--scene", default=str(DEFAULT_SCENE),
                        help="Stonefish .scn for the top-down map")
    parser.add_argument("--episodes-root", default=str(DEFAULT_EPISODES))
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8099)
    parser.add_argument("--domain-id", default=os.environ.get("ROS_DOMAIN_ID"),
                        help="set ROS_DOMAIN_ID before rclpy.init")
    parser.add_argument("--demo", action="store_true",
                        help="no ROS: animate a fake AUV (UI check only)")
    args = parser.parse_args(argv)

    scene_path = Path(args.scene)
    if not scene_path.is_file():
        print(f"[dashboard] scene not found: {scene_path}", file=sys.stderr)
        return 2
    scene = parse_scene(scene_path)
    hub = Hub(scene, Path(args.episodes_root))
    print(f"[dashboard] scene: {scene_path} "
          f"({len(scene['objects'])} objects, {summarize_scene(scene)})")

    node = None
    executor_thread = None
    use_ros = not args.demo
    if use_ros and not ROS_AVAILABLE:
        print("[dashboard] rclpy/uv_msgs not importable; falling back to --demo. "
              "Source /opt/ros/jazzy/setup.bash and workspace install first.",
              file=sys.stderr)
        use_ros = False

    if args.domain_id:
        os.environ["ROS_DOMAIN_ID"] = str(args.domain_id)

    if use_ros:
        rclpy.init()
        node = DashboardNode(hub)
        executor = rclpy.executors.MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)

        def _spin():
            try:
                executor.spin()
            finally:
                executor.shutdown()

        executor_thread = threading.Thread(target=_spin, daemon=True)
        executor_thread.start()
    else:
        hub.demo()

    server = ThreadingHTTPServer((args.host, args.port), make_handler(hub))
    print(f"[dashboard] listening on http://{args.host}:{args.port} "
          f"(ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '<unset>')})")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        if node is not None:
            node.destroy_node()
            if rclpy.ok():
                rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
