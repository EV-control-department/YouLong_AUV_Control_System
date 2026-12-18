"""Agent node (MVP): mission loop that calls an OpenAI-compatible LLM backend.

The node is intentionally *not* in the control loop: it builds an observation,
asks the configured backend for one JSON decision, validates it through
``uv_agent.policy``, and executes it through the ``/skill/execute`` action
server.  All motion/safety enforcement lives in ``skill_server`` and
``basic_motion``.

No API key is required to run the plumbing: ``backend:=mock`` + ``mock_script``
exercises the exact same decision/execution path as the online model.  For the
real online model:

    export AGENT_LLM_BASE_URL=https://api.siliconflow.cn/v1
    export AGENT_LLM_MODEL=Qwen/Qwen3.5-9B
    export AGENT_LLM_API_KEY=...
    ros2 launch uv_agent agent_launch.py backend:=online mission:="..."

The local llama.cpp backend is the same code with ``backend:=local`` and
``AGENT_LLM_BASE_URL=http://127.0.0.1:8080/v1`` (interface preserved for AGX).
Model choice (2026-10-20): local AGX runs Qwen3.5-9B Q4_K_M + mmproj-F16; the
online sim stand-in is the *same checkpoint*, so online never outsmarts the
vehicle (see ``docs/agent/research/deployment.md`` §0).
"""

from __future__ import annotations

import json
import math
import os
from collections import deque
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from typing import Optional

import rclpy
import yaml
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float32MultiArray, Int32MultiArray, String, UInt32
from std_srvs.srv import Trigger

from uv_msgs.action import ExecuteSkill
from uv_msgs.msg import (DetectionArray, LineState, ObjectPositionArray,
                         PoseInfo, TaskStatus)
from zit6_interfaces.msg import ZitStatus

from uv_agent.backend import NullBackend, make_backend
from uv_agent.gate_review import classify_gate, review_backend
from uv_agent.visual_assessment import bind_assessment
from uv_agent.blue_review import classify_blue, review_backend as blue_review_backend
from uv_agent.alignment_gate import make_permit
from uv_agent.flare_sequence import FlareSequence
from uv_agent.blue_drum_cycle import BlueDrumCycle
from uv_agent.camera import make_camera, resize_jpeg
from uv_agent.episode_log import EpisodeLogger, build_meta, image_digest
from uv_agent.observation import (ObservationConfig, build_observation,
                                  detections_from_detection_array,
                                  line_state_from_line_state,
                                  mcu_state_from_zit_status,
                                  observation_digest, objects_from_object_array,
                                  pose_state_from_pose_info,
                                  task_state_from_task_status, track_object_updates)
from uv_agent.policy import PolicyConfig, decide, decision_to_record
from uv_agent.phase_execution import PhaseExecution, CATALOG as PHASE_CATALOG, PHASES as LOCAL_PHASES, eligible as phase_eligible
from uv_agent.prompts import PROMPT_VERSION
from uv_agent.mission_guard import GUARDED_SKILLS, MissionGuard, motion_policy, map_pose
from uv_agent.runtime_data import iso_now, resolve_writable_data_root
from uv_agent.skills import SafetyLimits, build_catalog


def compute_skill_budget(limits, timeout_s: float = 0.0,
                        timeout_override: float = 0.0,
                        remaining_s: Optional[float] = None) -> float:
    """Effective ``/skill/execute`` budget for one step (round-2 finding 5).

    * explicit override > explicit timeout > remaining mission budget >
      ``limits.max_goal_timeout_s``;
    * clamped to ``[1, max_goal_timeout_s]`` and, when a mission deadline is
      known, to the remaining budget (never send a goal whose timeout outlives
      the mission).
    """
    requested = float(timeout_override or timeout_s or 0.0)
    if not math.isfinite(requested) or requested <= 0:
        requested = (remaining_s if remaining_s is not None
                     else float(limits.max_goal_timeout_s))
    if not math.isfinite(float(requested)):
        requested = float(limits.max_goal_timeout_s)
    budget = min(max(requested, 1.0), float(limits.max_goal_timeout_s))
    if remaining_s is not None:
        budget = min(budget, max(1.0, float(remaining_s)))
    return float(budget)


class AgentNode(Node):
    def __init__(self):
        super().__init__('agent')

        # ---- parameters --------------------------------------------------
        self.declare_parameter('backend', 'auto')
        self.declare_parameter('mode', 'llm_driven')
        self.declare_parameter('mission', '')
        self.declare_parameter('mission_profile', '')
        self.declare_parameter('auto_start', False)
        self.declare_parameter('actuation_enabled', False)
        self.declare_parameter('image_source', 'none')
        self.declare_parameter('mjpeg_front_url', 'http://127.0.0.1:8090/front')
        self.declare_parameter('mjpeg_down_url', 'http://127.0.0.1:8090/down')
        self.declare_parameter('online_base_url', '')
        self.declare_parameter('online_model', '')
        self.declare_parameter('local_base_url', '')
        self.declare_parameter('local_model', '')
        self.declare_parameter('online_api_key_env', 'AGENT_LLM_API_KEY')
        self.declare_parameter('online_timeout_s', 20.0)
        self.declare_parameter('backend_config', '')
        self.declare_parameter('safety_config', '')
        self.declare_parameter('macro_dir', '')
        self.declare_parameter('youlong_root', '')
        self.declare_parameter('store_images', False)
        self.declare_parameter('debug_llm_raw', False)
        self.declare_parameter('max_steps', 40)
        self.declare_parameter('mission_timeout_s', 300.0)
        self.declare_parameter('startup_timeout_s', 30.0)
        self.declare_parameter('loop_period_s', 0.2)
        self.declare_parameter('mock_script', '')
        self.declare_parameter('mock_script_file', '')

        self._actuation = bool(
            self.get_parameter('actuation_enabled').get_parameter_value().bool_value)
        self._lock = threading.Lock()
        self._state = {}
        self._front_pose_history=deque(maxlen=240)
        self._last_images = {}
        self._mission_thread = None
        self._mission_running = False
        self._mission_result = {'status': 'idle', 'report': ''}
        self._heartbeat_seq = 0
        self._step = 0
        self._last_skill = {}
        profile_path = str(self.get_parameter('mission_profile').value or '')
        self._mission_profile = (yaml.safe_load(Path(profile_path).read_text())
                                 if profile_path else None)
        self._guard = None
        self._class_names = {int(k): str(v) for k, v in
                             (self._mission_profile or {}).get('class_names', {}).items()}
        self._object_seen = {}

        self._safety = self._load_yaml(self.get_parameter('safety_config').value) or {}
        self._limits = SafetyLimits.from_mapping(self._safety)
        # Round-2 finding 4/5: the mission loop, the watchdog and the skill
        # client must share one hard deadline; the YAML values are ceilings.
        self._max_steps = min(int(self.get_parameter('max_steps').value),
                              int(self._limits.max_mission_steps))
        self._mission_timeout_s = min(
            float(self.get_parameter('mission_timeout_s').value),
            float(self._limits.mission_timeout_s))
        self._observation_cfg = ObservationConfig.from_mapping(self._safety)
        self._backend_cfg = self._load_yaml(self.get_parameter('backend_config').value) or {}

        # Mission lifecycle / watchdog state (round-2 findings 3/4/5).
        self._abort = threading.Event()
        self._active_skill_handle = None
        self._active_skill_name = ''
        self._skill_deadline = 0.0
        self._mission_deadline = 0.0
        self._loop_phase = 'idle'
        self._loop_phase_started = time.monotonic()
        self._watchdog_thread = None
        self._abort_reason = ''

        # ---- pubs / subs -------------------------------------------------
        qos_latched = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_heartbeat = self.create_publisher(UInt32, '/agent/heartbeat', 10)
        self.pub_status = self.create_publisher(String, '/agent/status', 10)
        self.pub_actuation = self.create_publisher(Bool, '/agent/actuation_enabled',
                                                  qos_latched)
        self.create_timer(0.5, self._heartbeat_cb)
        self.create_timer(1.0, self._status_cb)

        self.create_subscription(PoseInfo, '/basic_motion/pose_info', self._pose_cb, 10)
        self.create_subscription(Float32MultiArray, '/zit6/state/vel', self._vel_cb, 20)
        self.create_subscription(ZitStatus, '/zit6/state/status', self._status_msg_cb, 10)
        self.create_subscription(TaskStatus, '/task/status', self._task_cb, 10)
        self.create_subscription(ObjectPositionArray, '/perception/objects',
                                 self._objects_cb, 10)
        self.create_subscription(String, '/perception/gate_evidence',
                                 self._gate_evidence_cb, 10)
        for cam in ('front_left', 'front_right', 'down_left', 'down_right'):
            self.create_subscription(
                DetectionArray, f'/perception/detection/{cam}',
                lambda msg, c=cam: self._det_cb(c, msg), 10)
        for cam in ('down_left', 'down_right'):
            self.create_subscription(
                LineState, f'/perception/line/{cam}',
                lambda msg, c=cam: self._line_cb(c, msg), 10)
        self.create_subscription(Int32MultiArray, '/perception/aruco/ids',
                                 self._aruco_cb, 10)

        # ---- services ----------------------------------------------------
        self.create_service(Trigger, '/agent/enable', self._enable_cb)
        self.create_service(Trigger, '/agent/disable', self._disable_cb)
        self.create_service(Trigger, '/agent/start', self._start_cb)

        # ---- backend / camera / skill client -----------------------------
        self._backend = self._make_backend()
        self._gate_review_backend = (review_backend(self._backend, (self._mission_profile or {}).get("gate_review"))
            if ((self._mission_profile or {}).get('gate_review') or {}).get('enabled') else None)
        self._blue_review_backend = (blue_review_backend(self._backend)
            if ((self._mission_profile or {}).get('blue_review') or {}).get('enabled') else None)
        self._camera = self._make_camera()
        self.pub_flare_permit=self.create_publisher(String,'/agent/flare_permit',10)
        self.create_subscription(String,'/sim/flare_contacts',self._flare_contacts_cb,10)
        self.pub_alignment_permit=self.create_publisher(String,'/agent/alignment_permit',10)
        self._catalog = build_catalog(available_only=True)
        if self._mission_profile:
            self._catalog = [s for s in self._catalog if s["name"] in GUARDED_SKILLS]
        self._fast_execution = bool((self._mission_profile or {}).get('execution', {}).get('phase_skills'))
        if self._fast_execution:
            self._catalog.append(PHASE_CATALOG)
        self._policy_cfg = PolicyConfig.from_mapping(self._backend_cfg.get("policy", {}))
        self._skill_client = ActionClient(self, ExecuteSkill, 'skill/execute')
        # Direct safety clients: used by /agent/disable and the mission
        # watchdog (round-2 findings 3/4).  They only ever call the *safe*
        # latch services; normal motion stays on /skill/execute.
        self._hold_client = self.create_client(Trigger, '/basic_motion/hold')
        self._estop_client = self.create_client(Trigger, '/basic_motion/estop')
        self._skill_disable_client = self.create_client(Trigger, '/skill/disable')
        self._task_stop_client = self.create_client(Trigger, '/task/stop')

        root, writable = resolve_writable_data_root(
            self.get_parameter('youlong_root').value or None)
        self._data_root = str(root)
        self._memory_path = Path(self._data_root) / 'memory' / 'agent_memory.json'
        self._memory = self._load_memory()
        self.get_logger().info(f'youlong data root: {root} (writable={writable})')
        self.get_logger().info(
            f'agent ready backend={self._backend_name()} '
            f'image_source={self.get_parameter("image_source").value} '
            f'actuation={self._actuation}')

        if bool(self.get_parameter('auto_start').get_parameter_value().bool_value):
            self._start_mission()

    # ------------------------------------------------------------------ utils
    def _backend_name(self) -> str:
        return str(getattr(self._backend, 'name', None)
                   or getattr(self._backend, 'kind', 'unknown'))

    def _backend_model(self) -> str:
        try:
            return str(getattr(self._backend, 'model', '') or '')
        except Exception:
            return ''

    @staticmethod
    def _load_yaml(path: str):
        if not path or not os.path.isfile(path):
            return {}
        try:
            with open(path, 'r', encoding='utf-8') as fh:
                data = yaml.safe_load(fh) or {}
            return data if isinstance(data, dict) else {}
        except Exception:  # noqa: BLE001
            return {}

    def _make_backend(self):
        cfg = dict(self._backend_cfg)
        name = str(self.get_parameter('backend').value).strip().lower()
        for section, base_key, model_key in (
                ('online', 'online_base_url', 'online_model'),
                ('local', 'local_base_url', 'local_model')):
            sec = dict(cfg.get(section) or {})
            if self.get_parameter(base_key).value:
                sec['base_url'] = self.get_parameter(base_key).value
            if self.get_parameter(model_key).value:
                sec['model'] = self.get_parameter(model_key).value
            sec.setdefault('api_key_env', self.get_parameter('online_api_key_env').value)
            sec.setdefault('timeout_s', float(self.get_parameter('online_timeout_s').value))
            cfg[section] = sec
        script = self._mock_script()
        if script:
            cfg['script'] = script
        if name == 'auto' and not self._online_key_present(cfg) and not script:
            self.get_logger().warning(
                'auto backend: no API key and no mock script; falling back to local '
                'llama.cpp at %s' % cfg.get('local', {}).get('base_url'))
        try:
            backend = make_backend(name, cfg)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'cannot build backend {name}: {exc}')
            backend = NullBackend()
        try:
            healthy = backend.health(timeout_s=2.0)
        except Exception:
            healthy = False
        if not healthy:
            # Safety: never silently fall back to an acting mock on a real boat.
            # Only an explicit mock script may be used as a fallback; otherwise
            # the agent has no decisions and policy will SAFE_HOLD.
            if script:
                self.get_logger().warning(
                    'backend unhealthy -> explicit mock script fallback')
                backend = make_backend('mock', cfg)
            else:
                # A transient /models timeout must not permanently discard a
                # configured backend. Actual chat has bounded retries and can
                # only dispatch a parsed, validated decision; failures hold.
                self.get_logger().warning(
                    f'backend {name!r} startup probe failed; retaining the '
                    f'configured backend for bounded chat retries: '
                    f'{getattr(backend, "last_error", "health check failed")}')
        return backend

    def _online_key_present(self, cfg) -> bool:
        sec = cfg.get('online') or {}
        env_name = sec.get('api_key_env') or 'AGENT_LLM_API_KEY'
        return bool(os.environ.get(env_name) or sec.get('api_key'))

    def _mock_script(self):
        raw = str(self.get_parameter('mock_script').value or '').strip()
        path = str(self.get_parameter('mock_script_file').value or '').strip()
        if not raw and path and os.path.isfile(path):
            with open(path, 'r', encoding='utf-8') as fh:
                raw = fh.read().strip()
        if not raw:
            return []
        try:
            data = json.loads(raw)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'bad mock_script JSON: {exc}')
            return []
        return data if isinstance(data, list) else []

    def _make_camera(self):
        source = str(self.get_parameter('image_source').value or 'none')
        cfg = {}
        if source == 'mjpeg':
            cfg = {'mjpeg': {'url': self.get_parameter('mjpeg_front_url').value,
                             'timeout_s': 2.0}}
        elif source == 'mock':
            cfg = {'mock': {'synthetic': True}}
        elif source == 'ros':
            # Do NOT hand the agent node to RosImageSource: its snapshot()
            # calls rclpy.spin_once(node), and adding a node that is already
            # owned by the agent's MultiThreadedExecutor to the global executor
            # stalls the agent's timers (observed: /agent/heartbeat gap > 1.5 s
            # -> supervisor FAILSAFE during the first camera grab).  Let the
            # source own and spin its own node instead.
            # SAUVC finals is a heavy GPU scene on this laptop (~0.6 Hz camera);
            # a 1 s snapshot timeout would drop most frames.  Keep the mission
            # thread bounded but give the renderer time to deliver one frame.
            cfg = {'ros': {'timeout_s': 4.0}}
        try:
            return make_camera(source, cfg)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'cannot build camera {source}: {exc}')
            return make_camera('none', {})

    # ------------------------------------------------------------ callbacks
    def _pose_cb(self, msg: PoseInfo):
        pose = pose_state_from_pose_info(msg)
        pose['recv_monotonic'] = time.monotonic()
        pose['recv_epoch'] = time.time()
        with self._lock:
            self._state['pose'] = pose
            if pose.get('stamp') is not None:self._front_pose_history.append(dict(pose))

    def _vel_cb(self, msg: Float32MultiArray):
        data = list(msg.data) + [0.0] * 4
        with self._lock:
            self._state['velocity'] = {
                'vx': float(data[0]), 'vy': float(data[1]), 'vz': float(data[2]),
                'vyaw': math.degrees(float(data[5])) if len(msg.data) >= 6 else 0.0,
            }

    def _status_msg_cb(self, msg: ZitStatus):
        state = mcu_state_from_zit_status(msg)
        state['recv_monotonic'] = time.monotonic()
        state['recv_epoch'] = time.time()
        with self._lock:
            self._state['mcu'] = state

    def _task_cb(self, msg: TaskStatus):
        with self._lock:
            self._state['task'] = task_state_from_task_status(msg)

    def _objects_cb(self, msg: ObjectPositionArray):
        """Keep measurement freshness separate from cached array broadcasts."""
        now_epoch, now_mono = time.time(), time.monotonic()
        entries = objects_from_object_array(msg, now=now_epoch)
        with self._lock:
            self._state['objects'] = track_object_updates(
                entries, self._object_seen, now_epoch, now_mono)

    def _flare_contacts_cb(self,msg):
        try:
            data=json.loads(msg.data)
            with self._lock:self._state['flare_contacts']=data
        except (ValueError,TypeError):return

    def _gate_evidence_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            camera = data['camera']
            if camera not in ('front_left', 'front_right'):
                return
            # Keep a successful image measurement through a brief dropout;
            # the observation builder still expires its original timestamp.
            if not data.get('evidence'):
                return
            with self._lock:
                evidence = dict(self._state.get('gate_evidence') or {})
                evidence[camera] = data
                self._state['gate_evidence'] = evidence
        except (ValueError, TypeError, KeyError):
            return

    def _det_cb(self, camera: str, msg: DetectionArray):
        parsed = detections_from_detection_array(msg, class_names=self._class_names)
        with self._lock:
            det = dict(self._state.get('detections') or {})
            det.update(parsed)
            self._state['detections'] = det

    def _line_cb(self, camera: str, msg: LineState):
        parsed = line_state_from_line_state(msg)
        with self._lock:
            line = dict(self._state.get('line') or {})
            line.update(parsed)
            self._state['line'] = line

    def _aruco_cb(self, msg: Int32MultiArray):
        with self._lock:
            self._state['aruco_ids'] = [int(v) for v in msg.data]

    def _heartbeat_cb(self):
        self._heartbeat_seq += 1
        self.pub_heartbeat.publish(UInt32(data=self._heartbeat_seq))

    def _status_cb(self):
        now = time.monotonic()
        with self._lock:
            result = dict(self._mission_result)
        mission = {
            **result,
            'goal': str(self.get_parameter('mission').value or ''),
            'running': bool(self._mission_running),
            'step': int(self._step),
            'phase': self._loop_phase,
            'phase_age_s': round(max(0.0, now - self._loop_phase_started), 3),
            'deadline_in_s': (round(self._mission_deadline - now, 3)
                              if self._mission_running and self._mission_deadline
                              else None),
            'active_skill': ({
                'name': self._active_skill_name,
                'deadline_in_s': round(self._skill_deadline - now, 3),
            } if self._active_skill_name and self._skill_deadline else None),
        }
        msg = String()
        msg.data = json.dumps({
            'mission': mission,
            'step': self._step,
            'remaining_steps': max(0, self._max_steps - self._step),
            'remaining_time_s': (max(0.0, self._mission_deadline - time.monotonic())
                                 if self._mission_deadline else None),
            'running': self._mission_running,
            'backend': self._backend_name(),
            'actuation_enabled': self._actuation,
            'last_skill': self._last_skill,
            'mission_guard': dict(self._guard.context) if self._guard else {},
            'memory': self._memory_snapshot(),
        }, ensure_ascii=False)
        self.pub_status.publish(msg)

    def _call_trigger(self, client, label: str, timeout_s: float = 2.0) -> bool:
        """Blocking Trigger helper usable from the mission/watchdog threads."""
        try:
            if client is None or not client.wait_for_service(timeout_sec=1.0):
                self.get_logger().error(f'{label}: service not available')
                return False
            future = client.call_async(Trigger.Request())
            deadline = time.monotonic() + timeout_s
            while not future.done() and time.monotonic() < deadline:
                if not rclpy.ok():
                    return False
                time.sleep(0.01)
            if not future.done():
                return False
            response = future.result()
            return bool(response is not None and response.success)
        except Exception as exc:  # noqa: BLE001 - safety path must not raise
            self.get_logger().error(f'{label}: {exc}')
            return False

    def _stop_motion_now(self, reason: str) -> None:
        """Cancel the active skill and latch hold; called from watchdog/services."""
        self.get_logger().error(f'safety stop: {reason}')
        handle = self._active_skill_handle
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception:  # noqa: BLE001
                pass
        held = self._call_trigger(self._hold_client, 'safety-hold')
        if not held:
            self.get_logger().error('safety-hold failed -> requesting estop')
            self._call_trigger(self._estop_client, 'safety-estop')
        self._call_trigger(self._task_stop_client, 'safety-task-stop', timeout_s=1.0)

    def _enable_cb(self, _req, resp):
        self._actuation = True
        self.pub_actuation.publish(Bool(data=True))
        resp.success = True
        resp.message = 'actuation enabled'
        self.get_logger().warning('/agent/enable: actuation enabled')
        return resp

    def _disable_cb(self, _req, resp):
        """/agent/disable: stop the mission, cancel the active skill, hold."""
        self._actuation = False
        self.pub_actuation.publish(Bool(data=False))
        self._abort_reason = 'disabled by /agent/disable'
        self._abort.set()
        # Ask the skill server to cancel + hold too (it owns the action goal).
        skill_ok = self._call_trigger(self._skill_disable_client,
                                      '/skill/disable', timeout_s=3.0)
        hold_ok = self._call_trigger(self._hold_client, '/basic_motion/hold',
                                     timeout_s=3.0)
        if not hold_ok:
            hold_ok = self._call_trigger(self._estop_client,
                                         '/basic_motion/estop', timeout_s=2.0)
            hold_text = 'estop (hold failed)'
        else:
            hold_text = 'hold latched'
        deadline = time.monotonic() + 3.0
        while self._mission_running and time.monotonic() < deadline:
            time.sleep(0.05)
        resp.success = bool(hold_ok)
        resp.message = ('actuation disabled; mission aborting; ' + hold_text
                        + '; /skill/disable=' + ('ok' if skill_ok else 'unavailable'))
        self.get_logger().warning(f'/agent/disable: {resp.message}')
        return resp

    def _task_is_busy(self) -> bool:
        with self._lock:
            task = dict(self._state.get('task') or {})
        status = task.get('status')
        return status in (TaskStatus.STATUS_RUNNING, TaskStatus.STATUS_PAUSED)

    def _start_cb(self, _req, resp):
        if not self._actuation:
            resp.success = False
            resp.message = 'actuation disabled: call /agent/enable first'
            return resp
        # Owner arbitration (round-2 finding 8): refuse to start the LLM
        # mission while task_runner owns the boat.
        if self._task_is_busy():
            resp.success = False
            resp.message = ('task_runner is running; call /task/stop before '
                            '/agent/start')
            return resp
        ok = self._start_mission()
        resp.success = bool(ok)
        resp.message = 'mission started' if ok else 'mission already running'
        return resp

    # -------------------------------------------------------------- mission
    def _start_mission(self):
        with self._lock:
            if self._mission_running:
                return False
            if not str(self.get_parameter('mission').value or '').strip():
                self.get_logger().warning('mission is empty; not starting')
                return False
            self._mission_running = True
            self._abort.clear()
            self._active_skill_name = ''
            self._skill_deadline = 0.0
            self._mission_deadline = 0.0
            self._loop_phase = 'preparing'
            self._loop_phase_started = time.monotonic()
        self._mission_thread = threading.Thread(
            target=self._mission_loop, name='agent-mission', daemon=True)
        self._mission_thread.start()
        self._watchdog_thread = threading.Thread(
            target=self._watchdog_loop, name='agent-watchdog', daemon=True)
        self._watchdog_thread.start()
        return True

    def _pose_age_s(self) -> Optional[float]:
        with self._lock:
            pose = dict(self._state.get('pose') or {})
        recv = pose.get('recv_monotonic')
        if recv is not None:
            return max(0.0, time.monotonic() - float(recv))
        stamp_age = pose.get('stamp_age_s')
        return None if stamp_age is None else float(stamp_age)

    def _wait_ready(self) -> bool:
        deadline = time.monotonic() + float(self.get_parameter('startup_timeout_s').value)
        while time.monotonic() < deadline and rclpy.ok():
            age = self._pose_age_s()
            fresh = age is not None and age <= 1.0
            if fresh and self._skill_client.wait_for_server(timeout_sec=0.5):
                # Action-server discovery can precede DDS subscription
                # discovery on the skill_server side.  Give it one more pose
                # period before declaring readiness, so the bootstrap START
                # does not race the server's first PoseInfo.
                time.sleep(0.3)
                again = self._pose_age_s()
                if again is not None and again <= 1.0:
                    return True
            time.sleep(0.2)
        self.get_logger().error('startup timeout: no fresh pose or skill_server')
        return False

    def _phase_limit_s(self, phase: str) -> Optional[float]:
        if phase == 'reviewing':
            return 135.0
        if phase == 'thinking':
            return float(self.get_parameter('online_timeout_s').value) + 15.0
        if phase == 'acting':
            return float(self._limits.max_goal_timeout_s) + 20.0
        if phase == 'preparing':
            return float(self.get_parameter('startup_timeout_s').value) + 5.0
        return None

    def _watchdog_loop(self) -> None:
        """Independent hard-deadline / stall watchdog (round-2 findings 4/5).

        Runs in its own thread so it keeps working while the mission thread is
        blocked inside an LLM call or an action wait.  On a violation it sets
        ``_abort``, cancels the active skill and latches hold/estop.
        """
        while rclpy.ok() and self._mission_running:
            if self._abort.is_set():
                return
            now = time.monotonic()
            if self._mission_deadline and now > self._mission_deadline:
                self._trip_watchdog('mission deadline exceeded')
                return
            if (self._active_skill_name and self._skill_deadline
                    and now > self._skill_deadline + 5.0):
                self._trip_watchdog(
                    f'active skill {self._active_skill_name} overran client deadline')
                return
            phase = self._loop_phase
            limit = self._phase_limit_s(phase)
            if limit is not None and now - self._loop_phase_started > limit:
                self._trip_watchdog(
                    f'agent phase {phase} stalled for '
                    f'{now - self._loop_phase_started:.1f}s > {limit:.1f}s')
                return
            time.sleep(0.1)

    def _trip_watchdog(self, reason: str) -> None:
        self.get_logger().error(f'agent watchdog: {reason}')
        self._abort_reason = f'watchdog: {reason}'
        self._abort.set()
        self._stop_motion_now(reason)

    def _set_phase(self, phase: str) -> None:
        self._loop_phase = phase
        self._loop_phase_started = time.monotonic()

    def _load_memory(self) -> dict:
        """Load the agent's note space (persisted across restarts)."""
        try:
            data = json.loads(self._memory_path.read_text(encoding='utf-8'))
        except Exception:  # noqa: BLE001 - missing/corrupt memory starts empty
            return {'notes': [], 'objects': {}}
        if not isinstance(data, dict):
            return {'notes': [], 'objects': {}}
        data.setdefault('notes', [])
        data.setdefault('objects', {})
        return data

    def _save_memory(self) -> None:
        try:
            self._memory_path.parent.mkdir(parents=True, exist_ok=True)
            self._memory_path.write_text(
                json.dumps(self._memory, ensure_ascii=False, indent=1),
                encoding='utf-8')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f'cannot persist agent memory: {exc}')

    def _remember(self, params: dict) -> dict:
        """Handle the local ``remember`` skill (never reaches skill_server)."""
        now = time.time()
        note = str(params.get('note') or '').strip()[:300]
        name = str(params.get('class') or '').strip()
        stored = {}
        if name:
            try:
                entry = {'x': float(params['x']), 'y': float(params['y']),
                         'z': float(params.get('z', 0.0)),
                         'confidence': float(params.get('confidence', 0.5) or 0.5),
                         't': round(now, 1)}
                self._memory.setdefault('objects', {})[name] = entry
                stored = entry
            except (KeyError, TypeError, ValueError):
                pass
        if note or name:
            text = note or f'{name} @ ({stored.get("x")}, {stored.get("y")})'
            self._memory.setdefault('notes', []).append(
                {'t': round(now, 1), 'text': text[:300]})
            self._memory['notes'] = self._memory['notes'][-50:]
        self._save_memory()
        return {'success': True, 'message': 'remembered',
                'data': {'memory': self._memory_snapshot()}}

    def _memory_snapshot(self) -> dict:
        return {'notes': list(self._memory.get('notes', []))[-20:],
                'objects': dict(self._memory.get('objects', {}))}

    def _snapshot_state(self) -> dict:
        with self._lock:
            state = dict(self._state)
            history=list(getattr(self,'_front_pose_history',[]))
        camera_poses={}
        for camera in ('front_left','front_right'):
            stamp=(state.get('detections',{}).get(camera) or {}).get('stamp')
            if stamp is not None and history:
                nearest=min(history,key=lambda p:abs(p['stamp']-stamp))
                if abs(nearest['stamp']-stamp)<=.1:
                    xyz=map_pose({'pose':nearest})
                    camera_poses[camera]=[*(round(v,3) for v in xyz[:3]),round(nearest.get('roll',0),2),round(nearest.get('pitch',0),2),round(xyz[3],2)]
        if camera_poses:state['camera_poses']=camera_poses
        state['mission'] = {
            'id': 'mvp',
            'goal': str(self.get_parameter('mission').value or ''),
            'step': self._step,
            'remaining_steps': max(0, self._max_steps - self._step),
            'remaining_time_s': (max(0.0, self._mission_deadline - time.monotonic())
                                 if self._mission_deadline else None),
        }
        state['last_skill'] = dict(self._last_skill)
        state['memory'] = self._memory_snapshot()
        state['safety'] = {
            'actuation_enabled': self._actuation,
            'estop': False,
            'limits': self._limits.to_dict(),
            'max_depth_m': self._limits.max_depth_m,
        }
        state['camera_ok'] = {
            'front': bool(self._camera is not None
                          and getattr(self._camera, 'name', 'none') != 'none'),
            'down': False,
        }
        sizes = getattr(getattr(self, '_camera', None), 'image_sizes', None)
        if callable(sizes):
            state['image_size'] = sizes()
        return state

    def _settle_for_blue_camera(self, deadline):
        """Let the position target settle before measuring; preserve successful targets."""
        if (not isinstance(self._guard,BlueDrumCycle) or self._guard.mode!='blue_hover'
                or self._guard.recovery_hold
                or self._last_skill.get('name') not in ('move_body','nudge_body','travel_world','turn_body','align_to_class')):
            return None
        initial=build_observation(self._snapshot_state(),now=time.time(),config=self._observation_cfg)
        if self._guard._clearance_pending(initial):return None
        self._set_phase('acting')
        started=time.monotonic()
        # A successful position action already holds its requested target.
        # STAY here would replace that target with an early, shallow pose.
        target_preserved=self._last_skill.get('ok') is True
        if not target_preserved:
            result=self._call_skill('hold',{},timeout_s=5.,deadline=deadline)
            if not result.get('success'):return dict(result,settled=False)
        previous=None;stable=0
        settle_limit=float(motion_policy(self._guard.cfg).get('camera_settle_max_s',1.5))
        while not self._abort.is_set() and time.monotonic()<min(deadline,started+settle_limit):
            current=build_observation(self._snapshot_state(),now=time.time(),config=self._observation_cfg)
            p=current.get('pose',{})
            try:
                point=tuple(float(p[k]) for k in ('x','y','z','yaw'))
                if p.get('valid') and (p.get('stamp_age_s') or 0)<=.5:
                    if previous and math.dist(point[:3],previous[:3])<=.025 and abs((point[3]-previous[3]+180)%360-180)<=.5:
                        stable+=1
                    else:stable=0
                    previous=point
                if stable>=2:break
            except (KeyError,TypeError,ValueError):stable=0
            time.sleep(.1)
        return {'success':True,'settled':stable>=2,'target_preserved':target_preserved,'elapsed_s':round(time.monotonic()-started,3)}

    def _grab_images(self):
        images = []
        if getattr(self._camera, 'name', 'none') == 'none':
            return None
        try:
            front = self._camera.snapshot('front_left' if getattr(self._camera, 'name', '') == 'ros' else 'front')
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(f'front camera snapshot failed: {exc}')
            front = None
        if front:
            max_side = 960
            data = resize_jpeg(front, max_side_px=max_side)
            images.append(data)
            self._last_images['seq'] = self._step
            self._last_images['front'] = front
        if front and (getattr(self._camera,'name','')=='ros' or isinstance(self._guard, BlueDrumCycle)):
            try:
                down = self._camera.snapshot('down_left' if getattr(self._camera, 'name', '') == 'ros' else 'down')
                if down:
                    images.append(resize_jpeg(down, max_side_px=960))
                    self._last_images['down'] = down
            except Exception as exc:
                self.get_logger().warning(f'down camera snapshot failed: {exc}')
        return images or None

    def _decide_with_blue_review(self,obs,history,images):
        """Overlap independent classifiers on the same immutable image packet."""
        guard=self._guard;reviewer=getattr(self,'_blue_review_backend',None)
        eligible=(reviewer and isinstance(guard,BlueDrumCycle)
                  and guard.mode=='blue_hover' and len(images or [])>1)
        likely=(eligible and (guard.blue_visible or any(
            d.get('class')=='blue_drump' and (d.get('conf') or 0)>=.55
            for camera,ds in obs.get('detections',{}).items() if camera.startswith('down') for d in ds)))
        parallel=bool(likely and motion_policy(guard.cfg).get('parallel_blue_review'))
        def review():
            try:
                result=classify_blue(reviewer,images[1],allow_clipped=not guard.cfg.get('require_full_drum_view',True))
            except Exception:
                result={'ok':False,'reason':'focused classifier request failed'}
            return dict(result,parallel=parallel)
        reviewed=None
        if parallel:
            with ThreadPoolExecutor(max_workers=1,thread_name_prefix='blue-review') as pool:
                future=pool.submit(review)
                proposed=decide(self._backend,obs,self._catalog,history,images=images,config=self._policy_cfg)
                reviewed=future.result()
        else:
            proposed=decide(self._backend,obs,self._catalog,history,images=images,config=self._policy_cfg)
        candidate=proposed.perception.get('blue_drum',{})
        if eligible and candidate.get('visible') is True and candidate.get('certainty') in ('high','medium'):
            return proposed,reviewed if reviewed is not None else review()
        return proposed,None

    def _call_skill(self, skill: str, params: dict, timeout_s: float = 0.0,
                    timeout_override: float = 0.0, deadline: Optional[float] = None):
        """Call /skill/execute and wait for its terminal state.

        Round-2 findings 4/5: the client wait is derived from the **passed
        deadline**, not a hard-coded 10 s.  ``goal.timeout`` carries the
        effective budget to the server, and every cancel/timeout path waits for
        the goal's terminal state before returning, then latches hold.
        """
        if self._abort.is_set():
            return {'success': False, 'message': 'aborted', 'data': {}}
        remaining = None
        if deadline is not None:
            remaining = deadline - time.monotonic()
            if remaining <= 1.0:
                return {'success': False, 'message': 'deadline exhausted', 'data': {}}
        budget = compute_skill_budget(self._limits, timeout_s, timeout_override,
                                      remaining)

        goal = ExecuteSkill.Goal()
        goal.skill_name = skill
        goal.params_json = json.dumps(params, ensure_ascii=False)
        goal.timeout = float(budget)
        send_future = self._skill_client.send_goal_async(goal)
        ok, why = self._wait(send_future, 5.0, abort=True)
        if not ok:
            return {'success': False, 'message': why, 'data': {}}
        handle = send_future.result()
        if handle is None or not handle.accepted:
            return {'success': False, 'message': 'rejected', 'data': {}}
        result_future = handle.get_result_async()

        wait_limit = float(budget) + 15.0
        if remaining is not None:
            # Motion is cancelled at the absolute deadline; terminal-state
            # cleanup has its own allowance AFTER cancellation.
            wait_limit = min(wait_limit, max(0., deadline - time.monotonic()))
        self._active_skill_handle = handle
        self._active_skill_name = skill
        self._skill_deadline = time.monotonic() + wait_limit
        try:
            ok, why = self._wait(result_future, wait_limit, abort=True)
        finally:
            self._skill_deadline = 0.0
        if not ok:
            # Cancelled or timed out: terminate the goal first, then hold.
            try:
                handle.cancel_goal_async()
            except Exception:  # noqa: BLE001
                pass
            self._wait(result_future, 5.0, abort=False)
            self._stop_motion_now(f'skill {skill}: {why}')
            self._active_skill_handle = None
            self._active_skill_name = ''
            return {'success': False, 'message': why, 'data': {}}
        self._active_skill_handle = None
        self._active_skill_name = ''
        wrapped = result_future.result()
        result = wrapped.result if wrapped is not None else None
        if result is None:
            return {'success': False, 'message': 'no result', 'data': {}}
        data = {}
        try:
            data = json.loads(result.data_json) if result.data_json else {}
        except Exception:  # noqa: BLE001
            data = {}
        if not result.success and str(result.message).startswith('safety:'):
            # The skill server aborted on its live monitor; make sure the boat
            # is not left cruising even if the server-side hold was lost.
            self._stop_motion_now(str(result.message))
        return {'success': bool(result.success), 'message': str(result.message),
                'data': data}

    def _wait(self, future, timeout_s: float, abort: bool = False):
        deadline = time.monotonic() + timeout_s
        while not future.done():
            if abort and self._abort.is_set():
                return False, 'aborted'
            if time.monotonic() > deadline:
                return False, 'timeout'
            if not rclpy.ok():
                return False, 'shutdown'
            time.sleep(0.01)
        return True, ''

    def _mission_loop(self):
        logger = None
        result = {'status': 'failed', 'report': 'not started'}
        try:
            self._step = 0
            guard_type = (FlareSequence if (self._mission_profile or {}).get('task') == 'blue_drum_flare_sequence'
                          else BlueDrumCycle if (self._mission_profile or {}).get('task') == 'blue_drum_cycle' else MissionGuard)
            self._guard = guard_type(self._mission_profile) if self._mission_profile else None
            self._set_phase('preparing')
            if not self._wait_ready():
                result = {'status': 'failed', 'report': 'startup timeout'}
                return
            mission = str(self.get_parameter('mission').value or '')
            root, _writable = resolve_writable_data_root(
                self.get_parameter('youlong_root').value or None)
            logger = EpisodeLogger(
                root, mission_slug='mission',
                store_images=bool(self.get_parameter('store_images').value),
                debug_llm_raw=bool(self.get_parameter('debug_llm_raw').value))
            logger.write_meta(build_meta(
                logger.episode_id,
                mission={'goal': mission, 'source': 'human'},
                backend={'kind': self._backend_name(),
                         'model': self._backend_model(),
                         'prompt_version': PROMPT_VERSION},
                flags={'actuation_enabled': self._actuation,
                       'image_source': self.get_parameter('image_source').value},
                environment={'ros_distro': os.environ.get('ROS_DISTRO', ''),
                             'data_root': str(root)}))
            # Framing/lifecycle: START is the framework's one-shot job, not a
            # model decision.  Without this, a real LLM sometimes calls
            # travel/move first (rejected: "call start first") and wastes a step.
            self._set_phase('acting')
            bootstrap = {}
            for attempt in range(1, 4):
                bootstrap = self._call_skill('start', {}, timeout_s=15.0)
                if bootstrap.get('success'):
                    break
                message = str(bootstrap.get('message', ''))
                # A freshly launched skill_server can briefly answer
                # "no fresh pose" while its PoseInfo subscription is still
                # being matched; retry instead of failing the whole mission.
                if 'not_ready' not in message or attempt == 3:
                    break
                self.get_logger().warning(
                    f'START bootstrap not ready (attempt {attempt}/3): '
                    f'{message}; retrying')
                time.sleep(1.0)
            if not bootstrap.get('success'):
                result = {'status': 'failed',
                          'report': f'start bootstrap failed: '
                                    f'{bootstrap.get("message", "")}'}
                return
            self._last_skill = {'name': 'start', 'ok': True, 'message': '',
                                'elapsed_s': 0.0}
            self.get_logger().info('mission bootstrap: start completed')
            history = []
            phase_execution = PhaseExecution()
            max_steps = self._max_steps
            deadline = time.monotonic() + float(self._mission_timeout_s)
            self._mission_deadline = deadline
            consecutive_fail = 0
            consecutive_invalid = 0
            invalid_limit = max(0,int((getattr(self,"_mission_profile",None) or {}).get("mission",{}).get("recovery",{}).get("invalid_output_retries",4)))
            final = None
            for step in range(max_steps):
                if self._abort.is_set():
                    result = {'status': 'aborted',
                              'report': self._abort_reason or 'aborted'}
                    break
                if time.monotonic() > deadline:
                    result = {'status': 'timeout', 'report': 'mission hard timeout'}
                    break
                observation_hold=self._settle_for_blue_camera(deadline)
                if observation_hold and not observation_hold.get('success'):
                    result={'status':'safe_hold','report':'could not hold for a reliable down-camera observation'}
                    break
                self._set_phase('thinking')
                images = self._grab_images()
                state = self._snapshot_state()
                sizes = getattr(self._camera, 'image_sizes', None)
                if callable(sizes):
                    state['image_size'] = sizes()
                obs = build_observation(state, now=time.time(),
                                        config=self._observation_cfg)
                # A configured camera source can still fail to return a frame.
                if getattr(self._camera, 'name', '') == 'ros':
                    obs['model_image_layout'] = 'single_left'
                obs['camera_ok']['front'] = bool(images)
                obs['camera_ok']['down'] = len(images or []) > 1
                if self._guard:
                    obs['primary_vision'] = True
                    # Contact events and completed retreats are available before inference.
                    # Gate/drum visual transitions still wait for the current image assessment.
                    obs['mission_guard'] = (self._guard.update(obs)
                        if ((isinstance(self._guard,FlareSequence) and self._guard.mode.startswith('flare_'))
                            or (self._fast_execution and self._guard.phase in LOCAL_PHASES))
                        else self._guard._context(obs))
                execution_cfg = (self._mission_profile or {}).get('execution', {})
                obs['compact_context'] = bool(execution_cfg.get('compact_context'))
                obs['phase_execution_available'] = bool(self._fast_execution and phase_eligible(obs))
                if obs['phase_execution_available']:
                    obs['mission_guard']['allowed_skills'] = list(obs['mission_guard'].get('allowed_skills', [])) + ['execute_phase']
                local_proposal = phase_execution.next(obs, self._guard) if phase_execution.remaining else None
                gate_review = None
                review_image = None
                if (self._guard and self._gate_review_backend
                        and self._guard.review_eligible(obs)
                        and deadline-time.monotonic() > self._gate_review_backend.config.timeout_s + 15):
                    self._set_phase('acting')
                    held = self._call_skill('hold', {}, timeout_s=8.)
                    if held.get('success') and not self._abort.is_set():
                        review_images = self._grab_images()
                        inspected = build_observation(self._snapshot_state(), now=time.time(),
                                                      config=self._observation_cfg)
                        if getattr(self._camera, 'name', '') == 'ros':
                            inspected['model_image_layout'] = 'single_left'
                        inspected['mission_guard'] = self._guard._context(inspected)
                        review_image = review_images[0] if review_images else None
                        self._set_phase('reviewing')
                        gate_review = classify_gate(self._gate_review_backend, inspected, review_image)
                        fresh_review = build_observation(self._snapshot_state(), now=time.time(),
                                                         config=self._observation_cfg)
                        if not self._abort.is_set() and time.monotonic() < deadline:
                            self._guard.apply_gate_review(gate_review, inspected, fresh_review)
                        gate_review = self._guard.last_gate_review or gate_review
                        self.get_logger().info(f'gate visual review: {json.dumps(gate_review)}')
                        images = self._grab_images()
                        obs = build_observation(self._snapshot_state(), now=time.time(),
                                                config=self._observation_cfg)
                        if getattr(self._camera, 'name', '') == 'ros':
                            obs['model_image_layout'] = 'single_left'
                        obs['primary_vision'] = True
                        obs['compact_context'] = bool(execution_cfg.get('compact_context'))
                        obs['phase_execution_available'] = False
                        obs['mission_guard'] = self._guard._context(obs)
                        self._set_phase('thinking')
                macro_choice = None
                if local_proposal is not None:
                    proposed, blue_review = local_proposal, None
                else:
                    proposed,blue_review = self._decide_with_blue_review(obs,history,images)
                inference_proposal = proposed
                if proposed.skill == 'execute_phase':
                    macro_choice = proposed.to_dict()
                    accepted = self._fast_execution and phase_execution.arm(proposed.params.get('phase'), obs)
                    from dataclasses import replace
                    replacement = phase_execution.next(obs, self._guard) if accepted else None
                    proposed = replace(proposed, skill=replacement.skill if replacement else 'hold',
                                       params=dict(replacement.params) if replacement else {},
                                       thought=proposed.thought)
                local_substep = bool(local_proposal is not None or (macro_choice and phase_execution.remaining))
                decision, guard_reason = proposed, ''
                schema_recovery = (proposed.kind == 'safe_hold' and
                                   proposed.reason.startswith('invalid_output:'))
                consecutive_invalid = consecutive_invalid + 1 if schema_recovery else 0
                use_guard = bool(self._guard and (proposed.kind != 'safe_hold'
                                 or (schema_recovery and consecutive_invalid <= invalid_limit)))
                if use_guard:
                    perception=proposed.perception
                    if blue_review is not None:
                        perception=dict(perception)
                        # An unavailable review supplies no positive evidence.
                        perception['blue_drum']=blue_review.get('perception',{})
                    # Check latest pose/detections after potentially slow inference.
                    fresh = self._snapshot_state()
                    if callable(sizes):
                        fresh['image_size'] = sizes()
                    fresh_obs = build_observation(fresh, now=time.time(),
                                                  config=self._observation_cfg)
                    fresh_obs['camera_ok']['front'] = bool(images)
                    fresh_obs['camera_ok']['down'] = len(images or []) > 1
                    fresh_obs['primary_vision'] = True
                    fresh_obs['visual_assessment'] = bind_assessment(
                        perception, images, obs, fresh_obs,
                        allow_clipped_overhead=bool(blue_review and blue_review.get('ok') and not self._guard.cfg.get('require_full_drum_view',True)))
                    if blue_review and fresh_obs['visual_assessment'].get('blue_drum'):
                        fresh_obs['visual_assessment']['blue_drum']['source']='focused_vlm'
                    obs['visual_assessment'] = fresh_obs['visual_assessment']
                    fresh_obs['mission_guard'] = self._guard.update(fresh_obs)
                    if local_substep and not phase_execution.valid(fresh_obs, self._guard):
                        from dataclasses import replace
                        phase_execution.clear()
                        decision = replace(proposed, kind='action', skill='hold', params={})
                        guard_reason = 'Phase authorization changed after the final fresh observation; hold and return to the model.'
                    else:
                        decision, guard_reason = self._guard.enforce(proposed, fresh_obs)
                    if schema_recovery:
                        from dataclasses import replace
                        decision=replace(proposed,kind='action',skill='hold',params={})
                        guard_reason=f'Invalid model JSON; hold and request a fresh decision ({consecutive_invalid}/{invalid_limit})'
                    if guard_reason:
                        self.get_logger().warning(
                            f'phase guard [{self._guard.phase}]: {guard_reason}; '
                            f'applied={decision.to_dict()}')
                self._set_phase('acting')
                record = decision_to_record(
                    decision, mission_step=step,
                    observation_digest=observation_digest(
                        obs, front_image=(f'step{step}_front' if images else None)),
                    extra={'observation': obs, 'prompt_version': PROMPT_VERSION,
                           'image_attached': bool(images),
                           'observation_hold':observation_hold,
                           'model_image_presentation_order':(['down','front'] if obs.get('mission_guard',{}).get('phase')=='blue_hover' and len(images or [])>1 else ['front','down'][:len(images or [])]),
                           'model_images': [dict(role=role, **image_digest(data))
                                            for role, data in zip(('front', 'down'), images or [])],
                           'proposed_decision': proposed.to_dict(),
                           'macro_choice': macro_choice, 'local_substep': local_substep,
                           'inference': {'called': local_proposal is None,
                                         'latency_ms': inference_proposal.latency_ms, 'usage': inference_proposal.usage,
                                         'model': inference_proposal.model, 'backend': inference_proposal.backend,
                                         'attempts': inference_proposal.attempts},
                           'guard_override': guard_reason,
                           'execution_observation': (fresh_obs if use_guard else obs)})
                if blue_review is not None:
                    record['blue_review'] = blue_review
                if gate_review is not None:
                    record['gate_review'] = gate_review
                if review_image and logger.store_images:
                    record.setdefault('images', {})['gate_review'] = logger.save_image(step, 'gate_review', review_image)
                if images and logger.store_images:
                    rel = logger.save_image(step, 'front', images[0])
                    record.setdefault('images', {})['front'] = rel
                    if len(images) > 1:
                        record['images']['down'] = logger.save_image(step, 'down', images[1])
                if decision.kind == 'final':
                    self._stop_motion_now('mission final')
                    final = decision
                    record['skill_result'] = {'success': True, 'message': 'final'}
                    logger.log_decision(record)
                    result = {'status': decision.status or 'success',
                              'report': decision.report}
                    break
                if decision.kind == 'safe_hold':
                    self.get_logger().error(f'SAFE_HOLD: {decision.reason}')
                    self._last_skill = {'name': decision.skill, 'ok': False,
                                        'message': decision.reason}
                    logger.log_decision(record)
                    hold = self._call_skill('hold', {}, timeout_s=10.0)
                    self.get_logger().warning(f'safe hold result: {hold}')
                    result = {'status': 'safe_hold', 'report': decision.reason}
                    break
                # Round-2 finding 4: re-check the deadline *after* inference and
                # before dispatching the skill -- a slow model call must not be
                # followed by a move that starts after the mission expired.
                if self._abort.is_set():
                    result = {'status': 'aborted',
                              'report': self._abort_reason or 'aborted'}
                    break
                if time.monotonic() > deadline:
                    result = {'status': 'timeout',
                              'report': 'mission hard timeout after inference'}
                    break
                self._step = step + 1
                skill_name = decision.skill
                params = decision.params
                if skill_name=='bump_flare' and isinstance(self._guard,FlareSequence):
                    permit=self._guard.make_flare_permit(decision,fresh_obs)
                    if permit:
                        self.pub_flare_permit.publish(String(data=json.dumps(permit)))
                        params={**params,'permit_id':permit['id']}
                if skill_name=='align_to_class':
                    permit=make_permit(fresh_obs,self._guard)
                    if permit:
                        self.pub_alignment_permit.publish(String(data=json.dumps(permit)))
                        params={**params,'permit_id':permit['id']}
                skill_call = {'skill': skill_name, 'params': params}
                record['skill_call'] = skill_call
                self.get_logger().info(
                    f'[{step+1}/{max_steps}] {skill_name} {params}')
                started = time.monotonic()
                if skill_name == 'remember':
                    res = self._remember(params)
                else:
                    action_deadline = min(deadline, phase_execution.deadline) if local_substep and phase_execution.remaining else deadline
                    res = self._call_skill(skill_name, params, deadline=action_deadline)
                    if local_substep and res.get('message') == 'deadline exhausted' and time.monotonic() < deadline:
                        res = dict(res, message='phase execution budget exhausted')
                self._last_skill = {
                    'name': skill_name, 'ok': bool(res.get('success')),
                    'message': str(res.get('message', '')),
                    'elapsed_s': round(time.monotonic() - started, 2),
                }
                record['skill_result'] = res
                if local_substep and phase_execution.remaining:
                    phase_execution.record_result(res)
                if self._guard:
                    self._guard.record_result(decision, res)
                logger.log_decision(record)
                history.append(record)
                history = (history[-self._policy_cfg.max_history:]
                           if self._policy_cfg.max_history > 0 else [])
                if res.get('success'):
                    consecutive_fail = 0
                else:
                    consecutive_fail += 1
                    if res.get('message') in ('aborted', 'deadline exhausted'):
                        result = {'status': 'aborted',
                                  'report': self._abort_reason or res.get('message')}
                        break
                    if consecutive_fail >= 3:
                        self.get_logger().warning(
                            'three consecutive failures -> safe hold')
                        self._call_trigger(self._hold_client, 'safe-hold')
                        result = {'status': 'safe_hold',
                                  'report': f'3 consecutive skill failures: '
                                            f'{res.get("message")}'}
                        break
                    if consecutive_fail == 2:
                        # Give the model one more decision to change strategy;
                        # aborting at two made every rejected exploratory action
                        # end the mission before it could recover.
                        self.get_logger().warning(
                            'two consecutive failures -> next action must differ')
                if (self._actuation is False
                        and skill_name not in ('hold', 'get_snapshot')):
                    result = {'status': 'failed',
                              'report': 'actuation disabled'}
                    break
            else:
                result = {'status': 'failed', 'report': f'max steps ({max_steps})'}
            if final is None:
                self._stop_motion_now('mission end without final')
        except Exception as exc:  # noqa: BLE001 - mission thread must not die silently
            self.get_logger().error(f'mission loop exception: {exc}')
            result = {'status': 'error', 'report': f'{type(exc).__name__}: {exc}'}
            try:
                self._stop_motion_now('mission exception')
            except Exception:  # noqa: BLE001
                pass
        finally:
            self._set_phase('idle')
            self._mission_deadline = 0.0
            self._active_skill_name = ''
            self._active_skill_handle = None
            self._skill_deadline = 0.0
            self._mission_result = result
            self._mission_running = False
            self._abort.clear()
            if logger is not None:
                logger.finalize(result=result)
            self.get_logger().info(f'mission finished: {result}')
            if self._gate_review_backend is not None:
                self._gate_review_backend.close()
            if getattr(self,'_blue_review_backend',None) is not None:
                self._blue_review_backend.close()
            shutdown = getattr(self._backend, 'close', None)
            if callable(shutdown):
                try:
                    shutdown()
                except Exception:
                    pass


def main(args=None):
    rclpy.init(args=args)
    node = AgentNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
