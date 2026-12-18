"""Skill server node: the single ROS entry point for agent skills (MVP).

Serves ``/skill/execute`` (uv_msgs/action/ExecuteSkill).  It owns the only new
BasicMotion ActionClient besides task_runner, and validates every request
(skill name, params, actuation gate, fresh pose, origin set) before moving.

Round-2 hardening (2026-10-20, review findings 1/3/7/8):
  * ``config/safety_limits.yaml`` is actually **loaded** and passed to the
    executor, which enforces single-step distance, relative/absolute depth,
    fence and pose freshness (static + live);
  * ``/skill/disable`` cancels the *active* goal, waits for it to reach a
    terminal state and then latches ``/basic_motion/hold`` before replying --
    disabling no longer leaves the boat driving;
  * ``start`` is idempotent per server process: a second call returns success
    without rewriting the odom origin (repeated START would move the datum of
    every already-known target);
  * motion (and ``start``) is refused while task_runner reports RUNNING/PAUSED
    on ``/task/status`` -- one owner at a time;
  * pose/object ages are recomputed on every read (never frozen at receive
    time).
"""

from __future__ import annotations

import json
import math
import threading
import time
from collections import deque
from uv_task.stereo_alignment import triangulate,single_eye_target

import rclpy
import yaml
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, UInt32, String
from sensor_msgs.msg import Image
from rclpy.qos import qos_profile_sensor_data
from std_srvs.srv import Trigger

from uv_msgs.action import ExecuteSkill
from uv_msgs.msg import ObjectPositionArray, PoseInfo, TaskStatus, DetectionArray
from uv_agent.alignment_gate import permit_valid,path_error
from zit6_interfaces.msg import ZitStatus

from uv_agent.observation import objects_from_object_array, track_object_updates
from uv_agent.skills import (SKILL_SPECS, SafetyLimits, SkillExecutor,
                             SkillResult, build_catalog)


class SkillServerNode(Node):
    def __init__(self):
        super().__init__('skill_server')

        # Load the safety YAML first: several parameter defaults come from it.
        self.declare_parameter('safety_config', '')
        self.declare_parameter('actuation_enabled', False)
        self.declare_parameter('max_goal_timeout_s', 180.0)
        self.declare_parameter('pose_max_age_s', 0.5)
        self.declare_parameter('macro_dir', '')
        self.declare_parameter('timeout_scale', 1.0)
        self.declare_parameter('mission_profile','')
        self._mission_profile=self._load_yaml(str(self.get_parameter('mission_profile').value))
        self._flare_permit=None;self._flare_events={}
        self._flare_lock=threading.Lock()
        self._alignment_lock=threading.Lock()
        self._alignment_permit=None
        self._alignment_detections={}
        self._pose_history=deque(maxlen=180)
        self._alignment_size=None
        self._alignment_center=None

        raw_cfg = self._load_yaml(self.get_parameter('safety_config').value)
        self._limits = SafetyLimits.from_mapping(raw_cfg)
        self._limits.max_goal_timeout_s = float(
            self.get_parameter('max_goal_timeout_s').value)
        self._limits.pose_max_age_s = float(
            self.get_parameter('pose_max_age_s').value)
        default_actuation = bool(raw_cfg.get('actuation_enabled_default', False))
        self._actuation = bool(
            self.get_parameter('actuation_enabled').get_parameter_value().bool_value
            or default_actuation)

        self._pose_lock = threading.Lock()
        self._pose = None       # dict: recv_monotonic, pose, origin
        self._objects_lock = threading.Lock()
        self._objects = []      # list of dicts with world/class/age_s
        self._object_seen = {}  # (class_id, instance) -> dict(last_seen, num_obs, world)
        self._origin_valid = False
        #: Monotonic time of the successful START; PoseInfo frames received
        #: before it still carry map coordinates and must not be used for
        #: safety checks / motion (they look ~12 m away from the new origin).
        self._origin_set_at = 0.0
        self._busy = False
        self._busy_lock = threading.Lock()
        self._cancel = threading.Event()
        self._active_handle = None
        self._task_busy = False
        self._task_name = ''

        qos_latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)

        self.create_subscription(PoseInfo, '/basic_motion/pose_info',
                                 self._pose_cb, 10)
        self.create_subscription(ObjectPositionArray, '/perception/objects',
                                 self._objects_cb, 10)
        self.create_subscription(ZitStatus, '/zit6/state/status',
                                 self._status_cb, 10)
        self.create_subscription(TaskStatus, '/task/status',
                                 self._task_cb, 10)
        self.create_subscription(Bool, '/agent/actuation_enabled',
                                 self._actuation_cb, qos_latched)

        self.create_subscription(String,'/agent/flare_permit',self._flare_permit_cb,10)
        self.create_subscription(String,'/sim/flare_contacts',self._flare_contacts_cb,10)
        self.create_subscription(String,'/agent/alignment_permit',self._alignment_permit_cb,10)
        self.create_subscription(DetectionArray,'/perception/detection/down_left',lambda m:self._alignment_detection_cb(m,'down_left'),10)
        self.create_subscription(DetectionArray,'/perception/detection/down_right',lambda m:self._alignment_detection_cb(m,'down_right'),10)
        self.create_subscription(Image,'/auv/down_cam/stitched',self._alignment_image_cb,qos_profile_sensor_data)
        self.pub_heartbeat = self.create_publisher(UInt32, '/skill/heartbeat', 10)
        self._hb_timer = self.create_timer(0.5, self._heartbeat_cb)

        # A Trigger to let the agent switch the gate explicitly (in addition to
        # the latched Bool topic; both are idempotent).
        self.create_service(Trigger, '/skill/enable', self._enable_cb)
        self.create_service(Trigger, '/skill/disable', self._disable_cb)

        self.executor_ = SkillExecutor(self, limits=self._limits)
        self.executor_.flare_permit_provider=self._take_flare_permit
        self.executor_.flare_contact_provider=self._flare_contact
        self.executor_.alignment_permit_provider=self._take_alignment_permit
        self.executor_.alignment_target_provider=self._alignment_target
        self.executor_.alignment_path_check=lambda a,b,p:path_error(a,b,self._origin_provider(),self._mission_profile,p)
        self._server = ActionServer(
            self,
            ExecuteSkill,
            'skill/execute',
            execute_callback=self._execute_cb,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=ReentrantCallbackGroup(),
        )
        self.get_logger().info(
            f'skill_server ready (actuation_enabled={self._actuation}, '
            f'limits=depth<={self._limits.max_depth_m}m '
            f'fence<={self._limits.fence_radius_m}m '
            f'step<={self._limits.max_step_m}m, '
            f'catalog={len(build_catalog())}/{len(SKILL_SPECS)})')

    # ---- config ------------------------------------------------------------
    @staticmethod
    def _load_yaml(path: str):
        if not path:
            return {}
        try:
            with open(path, 'r', encoding='utf-8') as fh:
                data = yaml.safe_load(fh) or {}
            return data if isinstance(data, dict) else {}
        except Exception as exc:  # noqa: BLE001
            return {}

    # ---- subscriptions -----------------------------------------------------
    def _now(self) -> float:
        return time.monotonic()

    def _pose_cb(self, msg: PoseInfo):
        recv = self._now()
        with self._pose_lock:
            stamp=msg.stamp.sec+msg.stamp.nanosec*1e-9
            self._pose_history.append((stamp or time.time(),(float(msg.robot_x),float(msg.robot_y),float(msg.robot_z),float(msg.robot_roll),float(msg.robot_pitch),float(msg.robot_yaw))))
            self._pose = {
                'recv': recv,
                'pose': (float(msg.robot_x), float(msg.robot_y),
                         float(msg.robot_z), float(msg.robot_yaw)),
                'origin': (float(msg.origin_x), float(msg.origin_y),
                           float(msg.origin_z), float(msg.origin_yaw)),
            }

    def _objects_cb(self, msg: ObjectPositionArray):
        recv, now_epoch = self._now(), time.time()
        entries = objects_from_object_array(msg, now=now_epoch)
        with self._objects_lock:
            self._objects = track_object_updates(
                entries, self._object_seen, now_epoch, recv)

    def _status_cb(self, _msg: ZitStatus):
        pass

    def _task_cb(self, msg: TaskStatus):
        with self._busy_lock:
            self._task_busy = msg.status in (TaskStatus.STATUS_RUNNING,
                                             TaskStatus.STATUS_PAUSED)
            self._task_name = str(msg.current_task_name or '')
            busy = self._task_busy
        if busy:
            self.get_logger().debug(f'task_runner busy: {self._task_name}')

    def _actuation_cb(self, msg: Bool):
        self._actuation = bool(msg.data)
        self.get_logger().info(f'actuation_enabled -> {self._actuation}')

    # ---- helpers -----------------------------------------------------------
    def _heartbeat_cb(self):
        self.pub_heartbeat.publish(UInt32(data=1))

    def _enable_cb(self, _req, resp):
        self._actuation = True
        resp.success = True
        resp.message = 'actuation enabled'
        self.get_logger().warning('actuation enabled by service')
        return resp

    def _disable_cb(self, _req, resp):
        """Disable + cancel the active skill + latch hold (review finding 3)."""
        self._actuation = False
        self._cancel.set()
        handle = self._active_handle
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warning(f'/skill/disable: cancel failed: {exc}')
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            with self._busy_lock:
                if not self._busy:
                    break
            time.sleep(0.05)
        hold_ok = self.executor_.hold_now()
        with self._busy_lock:
            still_busy = self._busy
        resp.success = bool(hold_ok)
        resp.message = ('actuation disabled; '
                        + ('active skill cancelled; ' if handle is not None else '')
                        + ('hold latched' if hold_ok else 'HOLD FAILED')
                        + (' (skill still finishing)' if still_busy else ''))
        self.get_logger().warning(f'/skill/disable: {resp.message}')
        return resp

    def _origin_provider(self):
        with self._pose_lock:
            pose = self._pose
        if pose is None:
            return None
        age = self._now() - pose['recv']
        if age > self._limits.pose_max_age_s:
            return None
        return pose['origin']

    def _pose_provider(self):
        with self._pose_lock:
            pose = self._pose
        if pose is None:
            return None
        age = self._now() - pose['recv']
        if age > self._limits.pose_max_age_s:
            return None
        if self._origin_valid and pose['recv'] < self._origin_set_at:
            return None
        return pose['pose']

    def _wait_pose(self, timeout_s: float = 3.0):
        """Wait briefly for a fresh, post-START odom PoseInfo."""
        deadline = self._now() + max(0.0, float(timeout_s))
        while self._now() <= deadline:
            pose = self._pose_provider()
            if pose is not None:
                return pose
            if not rclpy.ok():
                return None
            time.sleep(0.02)
        return None

    def _objects_provider(self):
        now = self._now()
        with self._objects_lock:
            entries = list(self._objects)
        out = []
        for entry in entries:
            item = dict(entry)
            item['age_s'] = max(0.0, now - float(item.pop('last_seen_monotonic')))
            out.append(item)
        return out

    def _flare_permit_cb(self,msg):
        try:
            data=json.loads(msg.data)
            with self._flare_lock:self._flare_permit=data
        except (ValueError,TypeError):return

    def _flare_contacts_cb(self,msg):
        try:
            data=json.loads(msg.data)
            with self._flare_lock:self._flare_events=data
        except (ValueError,TypeError):return

    def _take_flare_permit(self,params):
        from uv_agent.flare_sequence import permit_valid as valid
        with self._flare_lock:
            permit=self._flare_permit;self._flare_permit=None
        return permit if valid(permit,params,self._mission_profile,self._pose_provider(),self._origin_provider()) else None

    def _flare_contact(self,class_name,since):
        with self._flare_lock:events=json.loads(json.dumps(self._flare_events))
        if time.time()-events.get('stamp',0)>1.:return None
        return next((e for e in events.get('events',[]) if e.get('color')==class_name.replace('_stick','')
                     and e.get('t',0)>=since),None)

    def _alignment_permit_cb(self,msg):
        try:
            value=json.loads(msg.data)
            if not isinstance(value,dict):return
        except (ValueError,TypeError):return
        with self._alignment_lock:self._alignment_permit=value

    def _alignment_image_cb(self,msg):
        with self._alignment_lock:self._alignment_size=(msg.width//2,msg.height)

    def _alignment_detection_cb(self,msg,camera='down_left'):
        with self._alignment_lock:self._alignment_detections[camera]=(time.monotonic(),msg)

    def _take_alignment_permit(self,params):
        until=time.monotonic()+.4
        while time.monotonic()<until:
            with self._alignment_lock:
                permit=self._alignment_permit
                if permit_valid(permit,params,self._pose_provider()):
                    self._alignment_permit=None
                    self._alignment_center=list(permit['center'])
                    return permit
            time.sleep(.01)
        return None

    def _alignment_target(self,params,permit):
        with self._alignment_lock:
            entries=dict(self._alignment_detections);size=self._alignment_size
            anchor=list(self._alignment_center or permit['center'])
        if not size or min(size)<=0:return None
        class_ids=[int(k) for k,v in self._mission_profile.get('class_names',{}).items() if v==params['class']]
        now=time.monotonic();eyes={}
        for camera,entry in entries.items():
            received,msg=entry
            if now-received>.6:continue
            choices=[]
            for d in msg.detections:
                center=[float(d.pixel_x)/size[0],float(d.pixel_y)/size[1]]
                if d.class_id in class_ids and d.confidence>=.55 and all(0<=v<=1 for v in center):
                    distance=math.dist(center,anchor)
                    if distance<=.45:choices.append((distance,d,center))
            if not choices:continue
            _,d,center=min(choices,key=lambda row:row[0])
            stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
            with self._pose_lock:history=list(self._pose_history)
            if not history:continue
            frame_pose=min(history,key=lambda row:abs(row[0]-stamp))
            if stamp<=0 or abs(frame_pose[0]-stamp)>.35:continue
            eyes[camera]=(d,center,stamp,frame_pose[1],now-received)
        if not eyes:return None
        left=eyes.get('down_left');right=eyes.get('down_right');point=None
        cfg=self._mission_profile.get('mission',{}).get('alignment',{})
        if left and right and abs(left[2]-right[2])<=.15:
            point=triangulate((left[0].pixel_x,left[0].pixel_y),(right[0].pixel_x,right[0].pixel_y),
                              left[3],right[3],size,hfov_deg=float(cfg.get('hfov_deg',87.19)),
                              offset_z=float(cfg.get('camera_offset_z_m',.0645)))
        source='stereo'
        if point is None:
            source='single_eye';eye=left or right
            point=single_eye_target((eye[0].pixel_x,eye[0].pixel_y),eye[3],size)
        eye=left or right
        with self._alignment_lock:self._alignment_center=list(eye[1])
        return dict(target_xy=list(point[:2]),frame_id=tuple((k,v[2]) for k,v in eyes.items()),
                    age_s=max(v[4] for v in eyes.values()),source=source)

    def _camera_provider(self, camera: str):
        # The agent owns the camera; the skill server only reports availability.
        return None

    # ---- action server -----------------------------------------------------
    def _goal_cb(self, goal_request):
        with self._busy_lock:
            if self._busy:
                self.get_logger().warning('skill goal rejected: busy')
                return GoalResponse.REJECT
            self._busy = True
        self._cancel.clear()
        self._active_handle = None
        return GoalResponse.ACCEPT

    def _cancel_cb(self, _goal_handle):
        self.get_logger().warning('skill cancel requested')
        self._cancel.set()
        return CancelResponse.ACCEPT

    def _execute_cb(self, goal_handle):
        req = goal_handle.request
        name = str(req.skill_name)
        try:
            params = json.loads(req.params_json) if req.params_json.strip() else {}
        except Exception as exc:  # noqa: BLE001
            return self._finish(goal_handle, SkillResult(False, f'rejected: bad JSON: {exc}'))

        self._active_handle = goal_handle
        try:
            if goal_handle.is_cancel_requested:
                return self._finish(goal_handle, SkillResult(False, 'cancelled'))

            spec = SKILL_SPECS.get(name)
            if spec is None:
                return self._finish(goal_handle,
                                    SkillResult(False, f'rejected: unknown skill {name}'))

            # Owner arbitration (review finding 8): task_runner's list and the
            # agent must not drive the boat at the same time.
            with self._busy_lock:
                task_busy = self._task_busy
                task_name = self._task_name
            if task_busy and (spec.motion or name == 'start'):
                return self._finish(goal_handle, SkillResult(
                    False, f'not_ready: task_runner busy ({task_name or "task"}); '
                           f'call /task/stop first'))

            # START is a one-shot lifecycle event (review finding 7).
            if name == 'start':
                have_pose = self._wait_pose() is not None
                if not have_pose:
                    return self._finish(goal_handle,
                                        SkillResult(False, 'not_ready: no fresh pose'))
                if self._origin_valid:
                    return self._finish(goal_handle, SkillResult(
                        True, 'origin already initialized (idempotent)',
                        {'idempotent': True}))
            elif spec.motion:
                if not self._actuation:
                    return self._finish(goal_handle,
                                        SkillResult(False, 'rejected: actuation disabled'))
                if not self._origin_valid:
                    return self._finish(goal_handle,
                                        SkillResult(False, 'not_ready: call start first'))
                if self._wait_pose() is None:
                    return self._finish(goal_handle,
                                        SkillResult(False, 'not_ready: no fresh pose'))

            timeout = float(req.timeout or 0.0)
            max_timeout = float(self._limits.max_goal_timeout_s)
            if timeout <= 0:
                timeout = spec.timeout_s
            timeout = min(max(timeout, 1.0), max_timeout)
            try:
                self._publish_feedback(goal_handle, 0.1, 'planning', name)
                result = self.executor_.execute(
                    name, params, timeout, cancel=self._cancel,
                    pose_provider=self._pose_provider,
                    objects_provider=self._objects_provider,
                    camera_provider=self._camera_provider,
                    origin_provider=self._origin_provider)
                if name == 'start' and result.success:
                    self._origin_valid = True
                    self._origin_set_at = self._now()
                    self.get_logger().info('origin_valid set by start skill')
                return self._finish(goal_handle, result)
            finally:
                with self._busy_lock:
                    self._busy = False
                self._active_handle = None
        finally:
            with self._busy_lock:
                self._busy = False
            self._active_handle = None

    def _publish_feedback(self, goal_handle, progress, state, detail=''):
        fb = ExecuteSkill.Feedback()
        fb.progress = float(progress)
        fb.state = str(state)
        fb.detail_json = json.dumps({'detail': detail}) if detail else ''
        try:
            goal_handle.publish_feedback(fb)
        except Exception:
            pass

    def _finish(self, goal_handle, result: SkillResult):
        # Release the busy latch on *every* finish path (including early
        # parameter errors, which never enter the try/finally below).
        with self._busy_lock:
            self._busy = False
        res = ExecuteSkill.Result()
        res.success = bool(result.success)
        res.message = str(result.message or '')
        try:
            res.data_json = json.dumps(result.data or {})
        except Exception:
            res.data_json = ''
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
        elif result.success:
            goal_handle.succeed()
        else:
            goal_handle.abort()
        return res


def main(args=None):
    rclpy.init(args=args)
    node = SkillServerNode()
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
