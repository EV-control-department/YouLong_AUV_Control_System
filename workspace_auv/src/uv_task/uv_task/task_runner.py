"""Task runner node: loads task list from JSON, executes tasks sequentially.

Each task calls basic_motion via the BasicMotion action server.
The task runner is the single source of truth for commanded position,
tracked locally (not from external topics).
"""

from __future__ import annotations

import bisect
import json
import math
import os
import select
import signal
import sys
import threading
import time
import traceback
from collections import deque

import rclpy
import rclpy.signals
from ament_index_python.packages import get_package_share_directory
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray, String, UInt8
from sensor_msgs.msg import Image
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from uv_task.alignment import align_down
from uv_task.stereo_alignment import triangulate,single_eye_target
from std_srvs.srv import Trigger

from zit6_interfaces.msg import ZitPushrod, ZitStatus, ZitServo, ZitServoState

from uv_msgs.action import BasicMotion, ExecuteSkill
from uv_msgs.msg import DetectionArray, ObjectPositionArray, PoseInfo, TaskStatus
from uv_msgs.srv import ExecTask, RunTask

from uv_task.arrow_surfacer import ArrowSurfacer
from uv_task.apriltag_order_reader import AprilTagOrderReader
from uv_task.ball_reacquirer import BallReacquirer
from uv_task.drum_approacher import DrumApproacher
from uv_task.flare_bumper import FlareBumper
from uv_task.qualification_gate import QualificationGatePasser
from uv_task.surfacing_zone import SurfacingZone
from uv_task.gate_passer import GatePasser
from uv_task.line_follower import LineFollower, _apply_body_delta
from uv_task.orange_flare_avoider import OrangeFlareAvoider
from uv_task.field_navigator import FieldNavigator
from uv_task.time_sync_calibrator import TimeSyncCalibrator


def _cmd_type_names() -> dict:
    """``cmd_type`` 值 -> 名字，**从 action 定义自动反查**。

    Same helper as ``uv_control.basic_motion.cmd_type_names`` (kept local because
    ``uv_task`` does not depend on ``uv_control`` -- they are sibling packages,
    see ``docs/architecture/node_dependency.md``).  Both derive the mapping from
    the generated ``BasicMotion.Goal`` constants, so adding a command to
    ``BasicMotion.action`` needs no edit here; a hand-written map in this file
    used to be a second place to forget (logs said ``UNKNOWN(7)``).
    """
    return {
        value: name
        for name in dir(BasicMotion.Goal)
        if name.isupper() and isinstance((value := getattr(BasicMotion.Goal, name)), int)
    }


# ═════════════════════════════════════════════════════════════════════════════
# 状态指示灯（规范：docs/interfaces/indicator_light.md）
# ═════════════════════════════════════════════════════════════════════════════
#
# 这一版只做**基础设施**：状态机 + 20 Hz 灯语定时器。**没有任何任务实装它** ——
# 每个任务开头会先把状态置为 OCCUPIED（灯交给任务自己管），所以现有行为一字未变。
#
# 为什么默认是 OCCUPIED：不这样就必须一次性把所有任务处理器改完，否则会出现
# 「状态机在闪 + 任务也在闪」的双写者。有了它，迁移可以停在任何中间点。

#: 任务占用（**默认态**）：状态机不碰灯，任务处理器经 `set_light()` 直通点灯。
INDICATOR_OCCUPIED = 'occupied'
#: 未运行/已跑完/已停止 —— 状态机主动点「灭」。
INDICATOR_OFF = 'off'
#: 发车前的人员安全提示（灯语由 `_start_sequence` 自己跑，状态机不驱动）。
INDICATOR_PRESTART = 'prestart'
#: 正在转移到下一个任务地点。
INDICATOR_TRANSIT = 'transit'
#: 已在任务点，正在寻找目标。
INDICATOR_SEARCHING = 'searching'
#: 已找到目标，正在对准。
INDICATOR_ALIGNING = 'aligning'
#: 正在作业。
INDICATOR_WORKING = 'working'
#: 该任务超时/失败被跳过（红快闪 SKIPPED_DURATION 秒）。
INDICATOR_SKIPPED = 'skipped'

#: 定时器周期 [s]：20 Hz。快闪半周期 100 ms，即每个相位有 2 个采样点。
INDICATOR_TICK = 0.05
#: 慢闪半周期 [s]：500 ms 亮 / 500 ms 灭（1 Hz）。
SLOW_HALF = 0.5
#: 快闪半周期 [s]：100 ms 亮 / 100 ms 灭（5 Hz）。
FAST_HALF = 0.1
#: `SKIPPED` 红快闪持续时长 [s]（规范 §4.2）。
SKIPPED_DURATION = 3.0
#: “转移途中识别到目标”绿快闪的默认持续时长 [s]。
DETECT_DURATION = 2.0


def indicator_pattern(state: str, elapsed: float, detect_active: bool = False):
    """给定状态与相位，返回该显示的颜色名；``None`` = **定时器不驱动这个状态**。

    纯函数（无 ROS、无状态），因此灯语表可以直接离线测。返回颜色名而不是字节，
    是为了让「灯语」与「协议取值」两件事分开：字节映射只在 `_COLOR_BYTE` 一处。

    Args:
        state: ``INDICATOR_*`` 之一。
        elapsed: 进入该状态以来经过的秒数。
        detect_active: ``TRANSIT`` 中「识别到目标物体」是否生效（规范 §4.3 子事件）。

    Returns:
        ``'off'`` / ``'red'`` / ``'green'`` / ``'yellow'``，或 ``None`` 表示
        「此状态下灯归任务处理器管，状态机不要发」(``OCCUPIED`` / ``PRESTART``)。
    """
    if state == INDICATOR_TRANSIT:
        if detect_active:
            return 'green' if int(elapsed / FAST_HALF) % 2 == 0 else 'off'
        # 黄绿交替慢闪：两个颜色各占一个半周期，中间不留灭的间隔
        return 'yellow' if int(elapsed / SLOW_HALF) % 2 == 0 else 'green'
    if state == INDICATOR_SEARCHING:
        return 'yellow' if int(elapsed / SLOW_HALF) % 2 == 0 else 'off'
    if state == INDICATOR_ALIGNING:
        return 'green' if int(elapsed / SLOW_HALF) % 2 == 0 else 'off'
    if state == INDICATOR_WORKING:
        return 'green'
    if state == INDICATOR_SKIPPED:
        return 'red' if int(elapsed / FAST_HALF) % 2 == 0 else 'off'
    if state == INDICATOR_OFF:
        return 'off'
    # OCCUPIED / PRESTART / 未知：不驱动
    return None


#: Tasks that the **automated** ``/task/execute`` entry (used by the LLM agent)
#: must not expose.  ``/task/exec`` (human debug) still allows all of them.
#: Rationale: the agent prompt promises "no direct thrust/velocity", and
#: irreversible manipulator/competition handlers are not part of the v1 motion
#: envelope.  See docs/agent/review_response_round2.md (finding 2).
AGENT_DENIED_TASKS = frozenset({
    'start',
    'bforce', 'wforce', 'bvelocity', 'wvelocity',
    'follow_line', 'arrow_surface', 'drop_beacon', 'reacquire_ball', 'take_water_sample',
    'get_sample', 'release_sampler',
    'avoid_orange_flare', 'field_navigate', 'pass_gate', 'approach_blue_drum', 'bump_flare',
    'dive_calibrate',
    'pass_qualification_gate',
    'surface_in_square',
})

# ── drop_beacon 下视兜底搜桶与投球防吹走默认参数（均可在 tasks.json 中覆盖）────
_DROP_DOWN_SEARCH_ENABLED = True     # 下视对准 TARGET_LOST 时，是否执行小半径兜底搜桶
_DROP_DOWN_SEARCH_RADIUS = 1.5       # 下视兜底搜桶最大半径 (m)
_DROP_DOWN_SEARCH_STEP = 0.75        # 下视兜底搜桶每圈扩展步长 (m)
_DROP_DOWN_SEARCH_DEPTH = None       # 兜底搜桶可选深度 (m)；None 表示沿用当前/对准深度
_DROP_DOWN_SEARCH_MIN_HITS = 2       # 兜底搜桶期间确认看到目标的最少连续命中次数
_DROP_DOWN_SEARCH_TIMEOUT = 45.0     # 下视兜底搜桶总超时 (s)
_DROP_DOWN_SEARCH_ARRIVE_TOL = 0.25  # 到达每个搜桶航点的容差 (m)
_DROP_DOWN_SEARCH_HOLD_S = 0.4       # 到达每个搜桶航点后的短暂悬停观察时长 (s)
_DROP_POST_OPEN_WAIT_S = 3.0         # 打开撒放器后原地悬停等待球落稳的时长 (s)，防止走太快把球吹跑


class TaskRunnerNode(Node):
    """Task runner: JSON task loader and sequential executor."""

    # ── 灯光常量 (/zit6/cmd/light) ─────────────────────────────────
    # 值定义见 docs/interfaces/indicator_light.md §2：0 灭 / 1 红 / 2 绿 / 3 黄。
    # ⚠️ 2=绿、3=黄（2026-10-13 实机确认；`mcu_sim` 与 `topic_contract.md` 曾把这两者写反）。
    LIGHT_OFF = 0
    LIGHT_YELLOW = 3
    LIGHT_GREEN = 2
    LIGHT_RED = 1

    #: 颜色名 → 字节。`indicator_pattern()`（纯函数）只说颜色名，只有这一处翻成协议字节。
    _COLOR_BYTE = {
        'off': LIGHT_OFF,
        'red': LIGHT_RED,
        'green': LIGHT_GREEN,
        'yellow': LIGHT_YELLOW,
    }

    # ── 舵机角度 (/zit6/cmd/servo, rad) ────────────────────────────
    ANGLE_DROP_BEACON = math.pi / 2       #   投信标
    ANGLE_SAMPLE_WATER = 0.0               # 采水样
    ANGLE_RELEASE_SAMPLER = 0   #   释放取水器
    ANGLE_INIT = 0.0

    class _MuxSubHandle:
        """Lightweight token handle returned by TaskRunnerNode's subscription mux."""

        __slots__ = ('_key', '_token')

        def __init__(self, key: tuple, token: int) -> None:
            self._key = key
            self._token = token

    @staticmethod
    def _qos_rel_key(qos_profile) -> str:
        rel = getattr(qos_profile, 'reliability', None)
        if rel == ReliabilityPolicy.BEST_EFFORT:
            return 'best_effort'
        return 'reliable'

    def _mux_dispatch(self, key: tuple, msg) -> None:
        with self._sub_mux_lock:
            entry = self._sub_mux.get(key)
            cbs = tuple(entry['listeners'].values()) if entry is not None else ()
        for cb in cbs:
            cb(msg)

    def create_subscription(
        self, msg_type, topic, callback, qos_profile, *, callback_group=None, **kwargs
    ):
        # Foxy MultiThreadedExecutor races with mid-flight create/destroy_subscription from worker
        # threads (021128 SIGABRT: pthread_mutex_lock ESRCH). Multiplex on permanent subscriptions.
        if not getattr(self, '_sub_mux_active', False) or callback_group is not None or kwargs:
            return super().create_subscription(
                msg_type, topic, callback, qos_profile,
                callback_group=callback_group, **kwargs
            )
        key = (msg_type, str(topic), self._qos_rel_key(qos_profile))
        with self._sub_mux_lock:
            entry = self._sub_mux.get(key)
            if entry is not None:
                self._sub_mux_seq += 1
                token = self._sub_mux_seq
                entry['listeners'][token] = callback
                return self._MuxSubHandle(key, token)
        real_sub = super().create_subscription(
            msg_type,
            topic,
            lambda msg, k=key: self._mux_dispatch(k, msg),
            qos_profile,
        )
        with self._sub_mux_lock:
            entry = self._sub_mux.get(key)
            if entry is None:
                entry = {'sub': real_sub, 'listeners': {}}
                self._sub_mux[key] = entry
            self._sub_mux_seq += 1
            token = self._sub_mux_seq
            entry['listeners'][token] = callback
            return self._MuxSubHandle(key, token)

    def destroy_subscription(self, subscription) -> bool:
        if isinstance(subscription, self._MuxSubHandle):
            with self._sub_mux_lock:
                entry = self._sub_mux.get(subscription._key)
                if entry is not None and subscription._token in entry['listeners']:
                    entry['listeners'].pop(subscription._token, None)
                    return True
            return False
        return super().destroy_subscription(subscription)

    def __init__(self):
        super().__init__('task_runner')
        self._sub_mux_lock = threading.Lock()
        self._sub_mux_seq = 0
        self._sub_mux: dict[tuple, dict] = {}
        self._sub_mux_active = False

        # Commanded position tracker (updated after every motion command).
        # Starts at (0,0,0,0) after START, which matches basic_motion's odom origin.
        # Used by single-axis SET tasks to fill non-targeted axes.
        self._cmd_x = 0.0
        self._cmd_y = 0.0
        self._cmd_z = 0.0
        self._cmd_yaw = 0.0

        # ── 下视感知（release_sampler 对齐用）──
        self._perception_lock = threading.RLock()
        self._down_detections = {}   # camera_name → (monotonic, DetectionArray)
        self._robot_pose = None      # (x, y, z, roll_deg, pitch_deg, yaw_deg)

        # Pose 历史缓冲 — 按帧时间戳对齐位姿，消除视觉链路延迟误差
        # 每条: (stamp_sec, x, y, z, roll_deg, pitch_deg, yaw_deg)
        self._pose_buffer = deque()
        self._pose_buffer_duration = 2.0   # 保留 2 秒历史
        self._pose_buffer_max = 150        # 30Hz 输入上限

        self.tasks = []
        self.current_index = 0
        self.running = False
        self.stopped = False
        self._active_goal_handle = None

        # Debug mode
        self.declare_parameter('debug_mode', False)
        self._debug_mode = self.get_parameter('debug_mode').get_parameter_value().bool_value
        self._debug_task_name = None
        self._debug_executing = False
        self._debug_timeout = -1.0

        # ── /task/execute action（uv_msgs/ExecuteSkill）────────────
        # 与 /task/exec 互斥：两条路径都会写 `self.running`/`self.stopped` 和
        # `_cmd_*`，并发跑会互相踩。`_action_executing` 在 **goal_callback**
        # 里就置位（不是 execute_callback），因为两次回调之间隔着一次 DDS
        # 往返 —— 不提前占位的话两个并发 goal 都能通过忙碌检查。
        self._action_executing = False
        self._action_task_name = None
        #: 本次 action goal 的 cancel 是否已到达（cancel 可能比 execute 先到；
        #: 只靠 `goal_handle.is_cancel_requested` 不够，因为 rclpy 在
        #: cancel_callback 返回**之后**才把状态置为 CANCELING）。
        self._execute_cancel_requested = False
        #: /task/execute 的任务级 timeout 覆盖（>0 生效；-1 = 不覆盖）。
        self._task_timeout_override = -1.0
        #: /task/execute（Agent）执行期间置位：BasicMotion goal 超时必须收尾为
        #: 原地保持，不能让 MCU 继续追最后目标（round-2 finding 6）。
        self._task_hold_on_timeout = False
        self._last_action_code = 0
        self._last_action_final_pose = []
        self._execute_lock = threading.Lock()
        #: 退出收尾已开始：execute_callback 不得再把 stopped 复位。
        self._shutdown_requested = False

        # Camera parameters (used by LineFollower sub-task via get_parameter)
        self.declare_parameter('down_image_width', 1280.0)
        self.declare_parameter('down_image_height', 960.0)

        # _align_to_class 对准的 EMA 平滑系数 (1.0=无滤波, 0.1=强平滑)
        self.declare_parameter('align_ema_alpha', 0.08)
        self.declare_parameter('align_camera_offset_z',0.185)
        self.declare_parameter('camera_time_offset_s', 0.0)
        self._camera_time_offset_s = float(
            self.get_parameter('camera_time_offset_s').value)

        # Task map (shared by _execute_task and _exec_task_cb)
        self.task_map = {
            'start': self._task_start,
            'setx': self._task_setx,
            'sety': self._task_sety,
            'setz': self._task_setz,
            'setrz': self._task_setrz,
            'setxy': self._task_setxy,
            'setxyz': self._task_setxyz,
            'setxyzrz': self._task_setxyzrz,
            'setxyrz': self._task_setxyrz,
            'bmovex': self._task_bmovex,
            'bmovey': self._task_bmovey,
            'bmovez': self._task_bmovez,
            'bmoverz': self._task_bmoverz,
            'bmovexy': self._task_bmovexy,
            'bmovexyz': self._task_bmovexyz,
            'wmovex': self._task_wmovex,
            'wmovey': self._task_wmovey,
            'wmovez': self._task_wmovez,
            'wmoverz': self._task_wmoverz,
            'wmovexy': self._task_wmovexy,
            'wmovexyz': self._task_wmovexyz,
            'wtravelx': self._task_wtravelx,
            'wtravely': self._task_wtravely,
            'wtravelz': self._task_wtravelz,
            'wtravelxy': self._task_wtravelxy,
            'wtravelxyz': self._task_wtravelxyz,
            'btravelx': self._task_btravelx,
            'btravely': self._task_btravely,
            'btravelz': self._task_btravelz,
            'btravelxy': self._task_btravelxy,
            'btravelxyz': self._task_btravelxyz,
            # 速度 / 推力 / STAY（2026-10-12）。这些命令既不阻塞到某一点，也不
            # 更新 `_cmd_*` 位置跟踪（见各自的 docstring）。
            'bvelocity': self._task_bvelocity,
            'wvelocity': self._task_wvelocity,
            'bforce': self._task_bforce,
            'wforce': self._task_wforce,
            'stay': self._task_stay,
            'navigate': self._task_navigate,
            'wait': self._task_wait,
            'follow_line': self._task_follow_line,
            'arrow_surface': self._task_arrow_surface,
            'drop_beacon': self._task_drop_beacon,
            'take_water_sample': self._task_take_water_sample,
            'get_sample': self._task_get_sample,
            'release_sampler': self._task_release_sampler,
            'avoid_orange_flare': self._task_avoid_orange_flare,
            'field_navigate': self._task_field_navigate,
            'dive_calibrate': self._task_dive_calibrate,
            'pass_gate': self._task_pass_gate,
            'read_apriltag_order': self._task_read_apriltag_order,
            'approach_blue_drum': self._task_approach_blue_drum,
            'bump_flare': self._task_bump_flare,
            'reacquire_ball': self._task_reacquire_ball,
            'pass_qualification_gate': self._task_pass_qualification_gate,
            'surface_in_square': self._task_surface_in_square,
        }

        # Action client placed in its own ReentrantCallbackGroup so subscription/timer
        # callbacks or dynamic subscription teardown can never starve goal/result replies.
        self._action_client_cb_group = ReentrantCallbackGroup()
        self._action_client = ActionClient(
            self, BasicMotion, 'basic_motion', callback_group=self._action_client_cb_group
        )
        if not self._action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('BasicMotion action server not available!')

        # Subscribers (pre-registered on the fan-out mux before MultiThreadedExecutor spins so
        # sub-tasks like FlareBumper/FieldNavigator never create/destroy DDS handles mid-flight)
        self._sub_mux_active = True
        for cam in ('down_left', 'down_right'):
            self.create_subscription(
                DetectionArray, f'/perception/detection/{cam}',
                lambda msg, c=cam: self._det_cb(c, msg), 10)
        for cam in ('front_left', 'front_right'):
            self.create_subscription(
                DetectionArray, f'/perception/detection/{cam}',
                lambda _msg: None, 10)
        self.create_subscription(
            PoseInfo, '/basic_motion/pose_info', self._pose_cb, 50)
        self._tracked_objects_lock = threading.Lock()
        self._tracked_objects: tuple[float, list] | None = None
        self.create_subscription(
            ObjectPositionArray, '/perception/objects', self._objects_cb, 10)
        self._apriltag_lock = threading.Lock()
        self._apriltag_seq = 0
        self._apriltag_ids: list[int] = []
        self.create_subscription(
            Int32MultiArray, '/perception/apriltag/ids', self._apriltag_cb, 10)
        self.create_subscription(
            Int32MultiArray, '/perception/aruco/ids', self._apriltag_cb, 10)

        self._alignment_image_size=None
        self.create_subscription(Image,'/auv/down_cam/stitched',self._alignment_image_cb,qos_profile_sensor_data)

        # ZIT6 MCU 状态 (status check 用)
        self._mcu_status = ZitStatus()
        self._mcu_status_rcvd = False
        self.create_subscription(
            ZitStatus, '/zit6/state/status', self._mcu_status_cb, 10)

        # Publishers
        self.pub_status = self.create_publisher(TaskStatus, '/task/status', 10)
        self.pub_light = self.create_publisher(UInt8, '/indicator/task_light', 10)
        priors_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.pub_class_priors = self.create_publisher(
            String, '/perception/class_priors', priors_qos)
        self.pub_mission_state = self.create_publisher(
            String, '/task/state', priors_qos)
        self._mission_state_lock = threading.Lock()
        self._task_orange_prior_odom: list[float] | None = None
        self.mission_state: dict = self._empty_mission_state()
        self.pub_servo = self.create_publisher(ZitServo, '/zit6/cmd/servo', 10)
        self.servo_targets = None
        self.create_subscription(ZitServoState, '/zit6/state/servo',
                                 lambda msg: setattr(self, 'servo_targets', msg), 10)
        self.pub_pushrod = self.create_publisher(ZitPushrod, '/zit6/cmd/pushrod', 10)

        # Services
        self.create_service(RunTask, '/task/run', self._run_task_cb)
        self.create_service(Trigger, '/task/stop', self._stop_task_cb)
        self.create_service(ExecTask, '/task/exec', self._exec_task_cb)

        # ── Action server: /task/execute（阻塞执行 + 结果回传）────────
        # `execute_callback` 里同步跑完 task_map 的一个任务并在执行期间轮询
        # BasicMotion 的 future；这只有在 MultiThreadedExecutor（见 `main`）
        # 下才安全：另一条执行器线程继续处理订阅/服务，否则 future 永远不
        # 完成、任务会卡死。
        self._execute_server = ActionServer(
            self, ExecuteSkill, '/task/execute',
            execute_callback=self._execute_skill_cb,
            goal_callback=self._execute_goal_cb,
            cancel_callback=self._execute_cancel_cb,
        )

        # Status timer
        self.create_timer(0.5, self._publish_status)

        # ── 状态指示灯 ────────────────────────────────────────────
        # 默认 OCCUPIED：状态机不发灯，任务经 set_light() 直通 —— 与改造前完全一致。
        # 详见 docs/interfaces/indicator_light.md
        self._indicator_lock = threading.Lock()
        self._indicator_state = INDICATOR_OCCUPIED
        self._indicator_since = time.monotonic()
        self._indicator_detect_until = 0.0
        self._indicator_last_byte = None       # 上次真正发出的字节（变化才发）
        self._indicator_legacy_warned = set()  # 非 OCCUPIED 下被丢弃的 set_light 调用点
        self.create_timer(INDICATOR_TICK, self._indicator_tick)

        self.get_logger().info('TaskRunner node started')
        self.get_logger().info(f'Debug mode: {self._debug_mode}')
        self.get_logger().info(f'指示灯状态机初始: {self._indicator_state}')

    def _det_cb(self, camera_name: str, msg: DetectionArray):
        with self._perception_lock:
            self._down_detections[camera_name] = (time.monotonic(), msg)

    def _pose_cb(self, msg: PoseInfo):
        with self._perception_lock:
            t = msg.stamp.sec + msg.stamp.nanosec * 1e-9
            entry = (t, msg.robot_x, msg.robot_y, msg.robot_z,
                     msg.robot_roll, msg.robot_pitch, msg.robot_yaw)
            self._pose_buffer.append(entry)
            self._pose_origin = (
                float(msg.origin_x),
                float(msg.origin_y),
                float(msg.origin_z),
                float(msg.origin_yaw),
            )

            # 修剪过期条目（按时间衰减，不按 monotonic）
            cutoff = t - self._pose_buffer_duration
            while self._pose_buffer and self._pose_buffer[0][0] < cutoff:
                self._pose_buffer.popleft()
            while len(self._pose_buffer) > self._pose_buffer_max:
                self._pose_buffer.popleft()

            # 最新位姿（兼容旧逻辑 / fallback）
            self._robot_pose = entry[1:]

    def map_to_odom(self, mx: float, my: float, mz: float = 0.0) -> tuple[float, float, float]:
        """将 /perception/objects 的 map 坐标转换回任务执行使用的 odom 坐标系。"""
        with self._perception_lock:
            origin = getattr(self, '_pose_origin', None)
        if origin is None:
            return float(mx), float(my), float(mz)
        ox, oy, oz, oyaw_deg = origin
        rad = math.radians(oyaw_deg)
        cy, sy = math.cos(rad), math.sin(rad)
        dx = float(mx) - ox
        dy = float(my) - oy
        return (
            cy * dx + sy * dy,
            -sy * dx + cy * dy,
            float(mz) - oz,
        )

    @staticmethod
    def _lerp_angle_deg(a0: float, a1: float, frac: float) -> float:
        diff = (a1 - a0 + 180.0) % 360.0 - 180.0
        return (a0 + frac * diff + 180.0) % 360.0 - 180.0

    def _lookup_pose(self, t_target: float) -> tuple:
        """按检测帧时间戳 + camera_time_offset_s 线性插值查位姿，消除视觉链路延迟误差。

        Args:
            t_target: 检测帧的 header.stamp 秒数（epoch 秒）。

        Returns:
            (x, y, z, roll_deg, pitch_deg, yaw_deg) — 时间对齐的插值位姿；
            buffer 为空或 t_target<=0（无效时间戳）时返回最新位姿。
        """
        with self._perception_lock:
            buffer = list(self._pose_buffer)
        if not buffer or t_target <= 0:
            return self._robot_pose
        t_query = float(t_target) + float(getattr(self, '_camera_time_offset_s', 0.0))
        if len(buffer) == 1 or t_query <= buffer[0][0]:
            return buffer[0][1:]
        if t_query >= buffer[-1][0]:
            return buffer[-1][1:]

        timestamps = [e[0] for e in buffer]
        idx = bisect.bisect_left(timestamps, t_query)
        e0 = buffer[idx - 1]
        e1 = buffer[idx]
        dt = e1[0] - e0[0]
        if dt <= 1e-9:
            return e0[1:]
        frac = (t_query - e0[0]) / dt
        return (
            e0[1] + frac * (e1[1] - e0[1]),
            e0[2] + frac * (e1[2] - e0[2]),
            e0[3] + frac * (e1[3] - e0[3]),
            self._lerp_angle_deg(e0[4], e1[4], frac),
            self._lerp_angle_deg(e0[5], e1[5], frac),
            self._lerp_angle_deg(e0[6], e1[6], frac),
        )

    def _sync_cmd_from_pose(self, max_age: float = 0.5) -> bool:
        """用**最新一帧 PoseInfo** 覆盖本地命令位姿跟踪 ``_cmd_*``。

        ``_cmd_*`` 是 task_runner 自己的"最后命令位置"估计（步进/SET 成功时
        累加），在单次 `/task/exec` 里够用；但 Agent 走 `/task/execute` 连续
        执行多个技能时，两条命令之间的实际位置 ≈ 上一条的结果，单靠累加会
        漂。每帧 PoseInfo 的 ``robot_*`` 已经是 **odom 系**（basic_motion 在
        ``_pos_cb`` 里用 START 原点把 map 位姿转过去），与 ``_cmd_*`` 同系，
        所以可以直接覆盖。

        新鲜度按 ROS 时刻比较（``stamp`` 是 basic_motion 收到
        ``/zit6/state/odom`` 的时刻，30 Hz）：与节点时钟差 > ``max_age`` 时
        返回 False，调用方必须据此返回 ``not_ready`` 而不是拿过期位姿当
        当前位置 —— 后者会让下一个相对/单轴任务的起点错到几米外。
        """
        with self._perception_lock:
            if not self._pose_buffer:
                return False
            stamp, x, y, z, _roll, _pitch, yaw = self._pose_buffer[-1]

        age = self.get_clock().now().nanoseconds * 1e-9 - stamp
        if abs(age) > max_age:
            return False

        self._cmd_x, self._cmd_y, self._cmd_z, self._cmd_yaw = (
            float(x), float(y), float(z), float(yaw))
        self.get_logger().info(
            f'状态同步: cmd_pose=({self._cmd_x:.2f}, {self._cmd_y:.2f}, '
            f'{self._cmd_z:.2f}, {self._cmd_yaw:.1f}°) '
            f'(PoseInfo age={age * 1000.0:+.0f}ms)')
        return True

    def _mcu_status_cb(self, msg: ZitStatus):
        self._mcu_status = msg
        self._mcu_status_rcvd = True

    # ── 状态指示灯状态机 ───────────────────────────────────────────
    # 规范：docs/interfaces/indicator_light.md
    #
    # 两个互斥的发射路径（§6.2）：OCCUPIED 下由任务处理器经 set_light() 直通；
    # 其它状态下**只有** 20 Hz 定时器发，任务侧的 set_light() 被丢弃并首次告警。
    # 任一时刻只有一个发射方，所以「单一写者」纪律没有被破坏 —— 它只是把
    # 「谁能发」从代码位置改成了显式模式。

    def set_indicator(self, state: str) -> None:
        """切换指示灯状态（幂等：重复设置同一状态不重启动画相位）。

        `OCCUPIED` 表示把灯交还给当前任务处理器（默认态，见规范 §3）。
        """
        with self._indicator_lock:
            if state == self._indicator_state:
                return
            previous = self._indicator_state
            self._indicator_state = state
            self._indicator_since = time.monotonic()
            self._indicator_detect_until = 0.0
            # 交接后第一拍必须发一次，否则可能停在上一模式留下的颜色上
            self._indicator_last_byte = None
        self.get_logger().info(f'指示灯: {previous} → {state}')

    def indicate_detect(self, duration: float = DETECT_DURATION) -> bool:
        """`TRANSIT` 途中「识别到目标物体」→ 绿快闪 duration 秒。

        规范 §4.3：只在 `TRANSIT` 内生效（其它状态返回 False 并被忽略）。
        """
        with self._indicator_lock:
            if self._indicator_state != INDICATOR_TRANSIT:
                return False
            self._indicator_detect_until = time.monotonic() + duration
        return True

    def _indicator_tick(self) -> None:
        """20 Hz 灯语定时器。`OCCUPIED` / `PRESTART` 下不发任何东西。"""
        now = time.monotonic()
        with self._indicator_lock:
            state = self._indicator_state
            elapsed = now - self._indicator_since
            detect_active = now < self._indicator_detect_until

            # SKIPPED 到时：交还给 OCCUPIED（规范 §5）。现在没有任何任务会自己设
            # 状态，所以 OCCUPIED 是唯一诚实的落点；将来任务迁移后会立刻覆盖它。
            if state == INDICATOR_SKIPPED and elapsed >= SKIPPED_DURATION:
                self._indicator_state = INDICATOR_OCCUPIED
                self._indicator_since = now
                self._indicator_last_byte = None
                self.get_logger().info('指示灯: skipped → occupied（3 s 红快闪结束）')
                return

            color = indicator_pattern(state, elapsed, detect_active)
            if color is None:
                return          # 灯归任务管，定时器让开
            byte = self._COLOR_BYTE[color]
            if byte == self._indicator_last_byte:
                return          # 只在颜色变化时发布：静态灯语（常亮/灭）只发一次
            self._indicator_last_byte = byte
        self.pub_light.publish(UInt8(data=int(byte)))

    # ── 灯光 / 舵机控制 ────────────────────────────────────────────

    def set_light(self, color: int, label: str):
        """旧接口：直通点灯。**只在 `OCCUPIED` 模式下生效**（规范 §6.2）。

        Kept for compatibility: 未迁移的任务处理器继续这么用，行为与改造前一致。
        一旦某任务迁到显式状态，这里的调用会被**丢弃并按调用点首次告警一次**
        （只告警一次 —— 20 Hz 的闪烁会把日志刷爆）。
        """
        self._publish_legacy_light(int(color), label, f'LIGHT ON: {label} (value={color})')

    def light_off(self):
        self._publish_legacy_light(0, 'light_off', 'LIGHT OFF')

    def _publish_legacy_light(self, color: int, label: str, log: str) -> None:
        with self._indicator_lock:
            state = self._indicator_state
            if state != INDICATOR_OCCUPIED:
                first = label not in self._indicator_legacy_warned
                self._indicator_legacy_warned.add(label)
        if state != INDICATOR_OCCUPIED:
            if first:
                self.get_logger().warn(
                    f'set_light("{label}") 被忽略：当前指示灯状态为 {state}，'
                    f'灯由状态机接管。该调用点应迁移到 set_indicator()；'
                    f'若这个任务确实要自己管灯，先 set_indicator(OCCUPIED)')
            return
        self.pub_light.publish(UInt8(data=int(color)))
        self.get_logger().info(f'💡 {log}')

    def set_servo(self, angle_rad: float, label: str, servo_id: int = 1):
        if servo_id not in (1, 2) or not math.isfinite(angle_rad):
            raise ValueError('servo_id must be 1 or 2 and angle_rad must be finite')
        msg = ZitServo(servo_id=servo_id, angle=float(angle_rad))
        self.pub_servo.publish(msg)
        self.get_logger().info(
            f'⚙️  SERVO: {label} (angle={angle_rad:.2f} rad)')

    def _send_pushrod(self, speed: float, duration_ms: int, label: str):
        """发推杆命令 (ZitPushrod): speed 归一化(-1..1), duration_ms 持续时间。"""
        msg = ZitPushrod()
        msg.speed = float(speed)
        msg.duration_ms = int(duration_ms)
        self.pub_pushrod.publish(msg)
        self.get_logger().info(
            f'🚀 PUSHROD: {label} (speed={speed:+.1f}, duration={duration_ms}ms)')

    # ── 下视对齐工具 ───────────────────────────────────────────────

    _SEARCH_DIRS = [
        (1.0, 0.0), (1.0, 1.0), (0.0, 1.0), (-1.0, 1.0),
        (-1.0, 0.0), (-1.0, -1.0), (0.0, -1.0), (1.0, -1.0),
    ]

    def _best_down_detection(self, class_id: int, min_confidence: float = 0.35):
        max_age = 0.60; now = time.monotonic(); candidates = []
        with self._perception_lock:
            arrays = list(self._down_detections.items())
        for _n, (t, a) in arrays:
            if now - t > max_age: continue
            for d in a.detections:
                if d.class_id == class_id and d.confidence >= min_confidence:
                    candidates.append(d)
        return max(candidates, key=lambda d: d.confidence) if candidates else None

    def _stereo_pair(self, class_id: int, max_age: float = 1.50, min_confidence: float = 0.35):
        """返回 (left_stamp_sec, left_det, right_stamp_sec, right_det) 或 None。

        左右目各自帧的 header.stamp 用于时间戳对齐位姿。
        """
        now = time.monotonic()
        with self._perception_lock:
            le = self._down_detections.get('down_left')
            re = self._down_detections.get('down_right')
        if le is None or re is None: return None
        lt, lm = le; rt, rm = re
        if now - lt > max_age or now - rt > max_age: return None
        bl = max((d for d in lm.detections if d.class_id == class_id and d.confidence >= min_confidence),
                 key=lambda d: d.confidence, default=None)
        br = max((d for d in rm.detections if d.class_id == class_id and d.confidence >= min_confidence),
                 key=lambda d: d.confidence, default=None)
        if not (bl and br): return None
        lt_sec = lm.header.stamp.sec + lm.header.stamp.nanosec * 1e-9
        rt_sec = rm.header.stamp.sec + rm.header.stamp.nanosec * 1e-9
        return (lt_sec, bl, rt_sec, br)

    def _triangulate(self, class_id: int):
        """双目三角测量 — 左右目各自用帧时刻的位姿建射线，消除视觉延迟。

        帧时间戳 vs 位姿历史时间对齐后，即使 AUV 在运动中，
        像素也配拍摄时刻的姿态，而非当前最新姿态。
        只有单目看到时，回退为机器人位置 + 视野方位偏置（0.1m）。
        """
        pair = self._stereo_pair(class_id)
        if pair is None:
            return self._single_eye_estimate(class_id)
        lt_sec, ld, rt_sec, rd = pair

        lpose = self._lookup_pose(lt_sec)
        rpose = self._lookup_pose(rt_sec)
        if lpose is None or rpose is None:
            return None

        pt = triangulate((ld.pixel_x,ld.pixel_y),(rd.pixel_x,rd.pixel_y),lpose,rpose,
                         self._alignment_image_size or (1920,1080),
                         offset_z=float(self.get_parameter('align_camera_offset_z').value))
        if pt is None:
            # 强焦散/散射下双目视差偶发退化时，回退至高置信度单目方位估计，防止无故丢帧
            return self._single_eye_estimate(class_id, allow_both=True)
        return pt

    def _single_eye_estimate(
        self,
        class_id: int,
        max_age: float = 1.50,
        allow_both: bool = False,
        min_confidence: float = 0.35,
    ):
        """单目兜底：只有单眼看到（或双目三角化退化且 allow_both=True）时，返回机器人位置 + 视野方位偏置（0.1m）。

        物体在视野左 → body y-0.1；左上 → body x+0.1, y-0.1（上=前，左=左）。
        都看不到或机器人位姿未知时返回 None。
        """
        now = time.monotonic()
        with self._perception_lock:
            le = self._down_detections.get('down_left')
            re = self._down_detections.get('down_right')

        def _best(entry):
            if entry is None:
                return None
            t, arr = entry
            if now - t > max_age:
                return None
            return max((d for d in arr.detections if d.class_id == class_id and d.confidence >= min_confidence),
                       key=lambda d: d.confidence, default=None)

        bl = _best(le)
        br = _best(re)
        if bl is not None and br is None:
            det = bl
        elif br is not None and bl is None:
            det = br
        elif allow_both and bl is not None and br is not None:
            det = bl if bl.confidence >= br.confidence else br
        else:
            return None  # 都看不到（双目都看到时默认走三角化）

        robot = self._robot_pose
        if robot is None:
            return None
        return single_eye_target((det.pixel_x,det.pixel_y),robot,
                                 self._alignment_image_size or (1920,1080))

    def _search_for_class(self, class_id: int, label: str) -> bool:
        sd = 0; ss = 0.08; sm = 3.0; sp = 0.30; mi = 0.01
        while ss <= sm:
            if self.stopped: return False
            if self._best_down_detection(class_id):
                self.get_logger().info(f'Search [{label}]: found'); return True
            dx, dy = self._SEARCH_DIRS[sd]
            td, tu = ss * dx, ss * dy
            dist = math.sqrt(td**2 + tu**2); n = max(1, int(dist / mi))
            sx, sy = td / n, tu / n
            for _ in range(n):
                if self.stopped: return False
                tx = self._cmd_x + sx; ty = self._cmd_y + sy
                self._send_action_goal(BasicMotion.Goal.SET,
                    [tx, ty, self._cmd_z, self._cmd_yaw],
                    'xy', timeout=0.01, quiet=True)
                self._cmd_x = tx; self._cmd_y = ty
                if self._best_down_detection(class_id):
                    self.get_logger().info(f'Search [{label}]: found!'); return True
            sd = (sd + 1) % 8
            if sd == 0: ss += sp
        return False

    def _alignment_image_cb(self,msg):
        # vision.py scales published Detection coords to canonical (1920, 1080)
        # for the down camera, so ignore downscaled sim streams (e.g. 640x360) here.
        eye_w, eye_h = msg.width // 2, msg.height
        if eye_w >= 1280 and eye_h >= 720:
            self._alignment_image_size = (eye_w, eye_h)

    def _align_to_class(self, class_id: int, label: str) -> bool:
        """Track stereo target estimates with 200 continuous SET target updates."""
        def pose():
            with self._perception_lock:
                if not self._pose_buffer or time.time()-self._pose_buffer[-1][0]>.5:return None
                p=self._pose_buffer[-1]
                return (p[1],p[2],p[3],p[6])
        def target():
            point=self._triangulate(class_id)
            if point is None:return None
            now=time.monotonic()
            with self._perception_lock:
                entries=[(camera,t,msg) for camera,(t,msg) in self._down_detections.items() if now-t<=1.5]
            if not entries:return None
            return dict(target_xy=list(point[:2]),
                        frame_id=tuple((camera,msg.header.stamp.sec,msg.header.stamp.nanosec) for camera,t,msg in entries),
                        age_s=max(now-t for _,t,_ in entries))
        def move(point,remaining):
            ok,_=self._send_action_goal(BasicMotion.Goal.SET,list(point),'xyzrz',
                                        timeout=min(remaining,2.),quiet=True,update_only=True)
            if ok:self._cmd_x,self._cmd_y,self._cmd_z,self._cmd_yaw=point
            return ok
        def hold():
            ok,_=self._send_action_goal(BasicMotion.Goal.STAY,[0.0,0.0,0.0,0.0],timeout=2.0)
            return ok
        previous=self._indicator_state
        self._last_align_target_xy=None
        self._last_align_frames=0
        self.set_indicator(INDICATOR_ALIGNING)
        try:
            result=align_down(target,pose,move,hold,cancelled=lambda:self.stopped,
                              timeout_s=60.,updates=200,depth=self._cmd_z,
                              max_age_s=1.5,max_missing_s=4.5,
                              early_converge_frames=35,min_converged_frames=12,
                              converge_std_m=0.16,converge_xy_tol_m=0.25,
                              alpha=float(self.get_parameter('align_ema_alpha').value))
            ft=result.get('filtered_target_xy')
            if ft and len(ft)==2:
                self._last_align_target_xy=(float(ft[0]),float(ft[1]))
            self._last_align_frames=int(result.get('measurement_frames',0) or 0)
            self.get_logger().info(f'Align [{label}]: {result}')
            return result['success']
        finally:self.set_indicator(previous)

    # ========================================================================
    # Task loading
    # ========================================================================

    def validate_tasks(self, tasks, source: str) -> list:
        """Check a loaded task list; return a list of human-readable problems.

        Called at startup and before every `/task/run`, so a typo'd task name is
        caught **on the bench** rather than mid-run.  Why it matters: an unknown
        ``name`` used to be a single ``warn`` at execution time and then the list
        kept going (a failed task does not abort the list -- that is deliberate,
        see ``run_task_list``), so the AUV would silently skip a step and every
        later command would run from a stale ``_cmd_*`` estimate.

        Only the cheap, unambiguous checks live here.  Per-task required params
        are *not* checked: each handler reads its own keys and a missing one is
        already caught by ``run_task_list``'s ``except`` (logged as an exception
        and the list continues).
        """
        problems = []
        if not isinstance(tasks, list):
            problems.append(f'{source}: "tasks" 必须是数组，实际是 {type(tasks).__name__}')
            return problems

        for i, task in enumerate(tasks):
            where = f'{source}: tasks[{i}]'
            if not isinstance(task, dict):
                problems.append(f'{where} 不是对象（{type(task).__name__}）')
                continue
            name = task.get('name')
            if not isinstance(name, str) or not name:
                problems.append(f'{where} 缺少非空字符串 "name"')
                continue
            if name not in self.task_map:
                valid = ', '.join(sorted(self.task_map))
                problems.append(
                    f'{where}: 未知任务 "{name}"。可用: {valid}')
            params = task.get('params', {})
            if params is not None and not isinstance(params, dict):
                problems.append(
                    f'{where} ("{name}") 的 "params" 必须是对象，'
                    f'实际是 {type(params).__name__}')
        return problems

    def load_tasks(self, path: str) -> list:
        """Load and **validate** a task list. Never raises; returns [] on any problem.

        Returning ``[]`` instead of raising is deliberate: this is called from
        ``main()`` and from the ``/task/run`` service callback, and an exception
        in a service callback means the client never gets a response (it hangs
        until its own timeout) with no useful error.  A malformed file now
        produces an actionable log line and ``success=False`` with the reason.
        """
        try:
            with open(path, 'r') as f:
                data = json.load(f)
        except FileNotFoundError:
            self.get_logger().error(f'Task file not found: {path}')
            return []
        except json.JSONDecodeError as e:
            self.get_logger().error(
                f'Task file is not valid JSON: {path}\n'
                f'  {e.msg} (line {e.lineno}, column {e.colno})')
            return []
        except OSError as e:
            self.get_logger().error(f'Cannot read task file {path}: {e}')
            return []

        if not isinstance(data, dict):
            self.get_logger().error(
                f'Task file {path}: 根节点必须是对象 {{"tasks": [...]}}，'
                f'实际是 {type(data).__name__}')
            return []
        if 'tasks' not in data:
            self.get_logger().error(f'Task file {path}: 缺少 "tasks" 键')
            return []

        tasks = data['tasks']
        problems = self.validate_tasks(tasks, path)
        if problems:
            self.get_logger().error(
                f'Task file {path} 校验未通过（{len(problems)} 处），拒绝加载：')
            for p in problems:
                self.get_logger().error(f'  · {p}')
            return []

        self.get_logger().info(f'Loaded {len(tasks)} tasks from {path} (validated)')
        self._publish_class_priors(tasks)
        return tasks

    def _publish_class_priors(self, tasks: list[dict]) -> None:
        """Broadcast odom-frame spatial priors from tasks.json to position.py."""
        priors: dict[str, dict[str, float]] = {}
        orange_prior: list[float] | None = None
        for t in tasks:
            name = t.get('name', '')
            p = t.get('params', {}) or {}
            if name == 'approach_blue_drum':
                tx = p.get('target_x')
                ty = p.get('target_y')
                if tx is not None and ty is not None:
                    cid = int(p.get('drum_class_id', 0))
                    priors[str(cid)] = {
                        'odom_x': float(tx),
                        'odom_y': float(ty),
                        'sigma_m': float(p.get('prior_sigma_m', 3.5)),
                    }
                    # Red drums share the same 8×2m target line as the blue drum.
                    priors['4'] = {
                        'odom_x': float(tx),
                        'odom_y': float(ty),
                        'sigma_m': float(p.get('red_drum_prior_sigma_m', 6.5)),
                    }
            elif name == 'bump_flare':
                tx = p.get('target_x')
                ty = p.get('target_y')
                cid = p.get('flare_class_id')
                if tx is not None and ty is not None and cid is not None:
                    priors[str(int(cid))] = {
                        'odom_x': float(tx),
                        'odom_y': float(ty),
                        'sigma_m': float(p.get('prior_sigma_m', 3.5)),
                    }
            elif name == 'avoid_orange_flare':
                ox = p.get('obstacle_x')
                oy = p.get('obstacle_y')
                if ox is not None and oy is not None:
                    priors['6'] = {
                        'odom_x': float(ox),
                        'odom_y': float(oy),
                        'sigma_m': 3.0,
                    }
                    orange_prior = [float(ox), float(oy), float(p.get('orange_prior_radius_m', 2.25))]
            elif name == 'field_navigate':
                for item in (p.get('prior_obstacles') or ()):
                    if isinstance(item, dict) and int(item.get('class_id', -1)) == 6:
                        try:
                            ox = float(item['x'])
                            oy = float(item['y'])
                            orad = float(item.get('radius', 2.25))
                        except (KeyError, TypeError, ValueError):
                            continue
                        priors['6'] = {
                            'odom_x': ox,
                            'odom_y': oy,
                            'sigma_m': 3.0,
                        }
                        orange_prior = [ox, oy, orad]
                        break
            elif name == 'read_apriltag_order':
                ox = p.get('orange_flag_x')
                oy = p.get('orange_flag_y')
                if ox is not None and oy is not None and orange_prior is None:
                    orad = float(p.get('orange_prior_radius_m', 2.25))
                    priors['6'] = {
                        'odom_x': float(ox),
                        'odom_y': float(oy),
                        'sigma_m': 3.0,
                    }
                    orange_prior = [float(ox), float(oy), orad]
        if orange_prior is not None:
            self._task_orange_prior_odom = list(orange_prior)
            with self._mission_state_lock:
                self.mission_state['orange_obstacle_prior_odom'] = list(orange_prior)
        if not priors:
            return
        msg = String()
        msg.data = json.dumps(priors)
        self.pub_class_priors.publish(msg)
        self.get_logger().info(
            f'Published {len(priors)} class priors to /perception/class_priors: '
            f'{sorted(int(k) for k in priors)}'
        )

    # ========================================================================
    # Task execution
    # ========================================================================

    @staticmethod
    def _empty_mission_state() -> dict:
        return {
            'gate_passed': False,
            'apriltag_id': None,
            'flare_order': None,
            'bumped_flare_cids': [],
            'dropped_ball_odom': None,
            'dropped_drum_odom': None,
            'dropped_drum_color': None,
            'ball_reacquired': False,
            'orange_obstacle_prior_odom': None,
            'orange_obstacle_visual_odom': None,
        }

    def reset_mission_state(self) -> None:
        with self._mission_state_lock:
            self.mission_state = self._empty_mission_state()
            if self._task_orange_prior_odom is not None:
                self.mission_state['orange_obstacle_prior_odom'] = list(self._task_orange_prior_odom)
        self._publish_mission_state()

    def update_mission_state(self, **kwargs) -> dict:
        with self._mission_state_lock:
            self.mission_state.update(kwargs)
            snapshot = dict(self.mission_state)
        self.get_logger().info(f'[BLACKBOARD] updated {kwargs} -> {snapshot}')
        self._publish_mission_state(snapshot)
        return snapshot

    def _publish_mission_state(self, snapshot: dict | None = None) -> None:
        if snapshot is None:
            with self._mission_state_lock:
                snapshot = dict(self.mission_state)
        msg = String()
        msg.data = json.dumps(snapshot, ensure_ascii=False)
        self.pub_mission_state.publish(msg)

    def _apriltag_cb(self, msg: Int32MultiArray) -> None:
        with self._apriltag_lock:
            self._apriltag_seq += 1
            self._apriltag_ids = [int(v) for v in msg.data]

    def get_latest_apriltag(self) -> tuple[int, list[int]]:
        with self._apriltag_lock:
            return self._apriltag_seq, list(self._apriltag_ids)

    def run_task_list(self):
        """Execute all tasks sequentially."""
        self.running = True
        self.stopped = False
        self.current_index = 0
        self.reset_mission_state()
        total = len(self.tasks)
        self.get_logger().info(f'=== Task list started ({total} tasks) ===')

        while self.current_index < total and not self.stopped:
            task = self.tasks[self.current_index]
            name = task.get('name', 'unknown')
            params = task.get('params', {})

            self.get_logger().info(
                f'[{self.current_index + 1}/{total}] {name} {params} '
                f'| cmd_pose=({self._cmd_x:.2f}, {self._cmd_y:.2f}, '
                f'{self._cmd_z:.2f}, {self._cmd_yaw:.1f}°)')

            try:
                success = self._execute_task(name, params)
                if not success:
                    self.get_logger().warn(
                        f'[{self.current_index + 1}/{total}] {name} FAILED')
            except Exception as e:
                self.get_logger().error(
                    f'[{self.current_index + 1}/{total}] {name} exception: {e}')

            self.current_index += 1

        self.running = False
        if self.stopped:
            self.get_logger().warn(f'=== Task list stopped at {self.current_index}/{total} ===')
        else:
            self.get_logger().info(f'=== Task list completed ({total}/{total}) ===')

    def _execute_task(self, name: str, params: dict) -> bool:
        """Execute a single task by name."""
        handler = self.task_map.get(name)
        if handler is None:
            self.get_logger().warn(f'Unknown task: {name}')
            return False

        # 每个任务都从 OCCUPIED 开始：把灯交还给本任务处理器。
        # 这样**未迁移的任务行为与改造前完全一致**，而且任务可以假设"灯是我的"，
        # 不受上一个任务或调试时手动设置的状态影响（规范 §3 的默认态）。
        # 这是目前唯一一处状态机接入点 —— 任务内部一律还没实装。
        self.set_indicator(INDICATOR_OCCUPIED)

        return handler(params)

    # ========================================================================
    # Action helper
    # ========================================================================

    def _cancel_goal(self, goal_handle, why: str) -> bool:
        """取消一个 action goal；返回是否真的发出了取消请求。

        **取消只能在 goal handle 上做**。rclpy Jazzy 的 `ActionClient` 既没有
        `async_cancel_goal` 也没有 `cancel_goal_async` —— 客户端侧根本没有取消 API
        （见 `_stop_task_cb` 的注释与 B23）。所以统一走这里，避免再有人写出
        `self._action_client.<something>` 那种永远不会生效的调用。

        未接受的 goal 不需要取消（服务端没有它）。重复取消是安全的：服务端会
        回一个空的取消列表，不是错误。
        """
        if goal_handle is None:
            return False
        if not getattr(goal_handle, 'accepted', True):
            return False
        try:
            goal_handle.cancel_goal_async()
            self.get_logger().info(f'已请求取消 action goal（{why}）')
            return True
        except Exception as exc:
            self.get_logger().error(f'取消 action goal 失败（{why}）: {exc}')
            return False

    def _send_action_goal(self, cmd_type, target, axes='', timeout=60.0,
                          quiet=False, duration=0.0, update_only=False,
                          tolerance=None):
        """Send a BasicMotion action goal and wait for completion (blocking).

        Polls the future in a loop since this runs in a daemon thread while
        the main thread's SingleThreadedExecutor processes DDS events.

        Args:
            cmd_type: BasicMotion.Goal.{START,SET,WMOVE,BMOVE,WTRAVEL,BTRAVEL,
                WVELOCITY,BVELOCITY,WFORCE,BFORCE,STAY}
            target: list of 4 floats [x, y, z, yaw] (yaw in degrees; for the
                velocity commands it is **deg/s** and for force it is ``Mz``)
            axes: which axes to move (empty = all)
            timeout: max time in seconds (0 = server default 60s)
            quiet: if True, suppress per-goal INFO logs (errors still logged)
            duration: seconds to hold a velocity/force command before the server
                settles back to a position hold (0 = fall back to ``timeout``,
                then to the server's DEFAULT_DURATION).  Ignored elsewhere.

        Returns:
            (success: bool, message: str)
        """
        type_name = _cmd_type_names().get(cmd_type, f'UNKNOWN({cmd_type})')

        # Debug mode timeout override
        effective_timeout = timeout
        if self._debug_timeout > 0:
            effective_timeout = self._debug_timeout
        # /task/execute 的任务级覆盖：规范要求 goal.timeout 覆盖该任务内**所有**
        # goal 的 timeout（包括 wtravelxy 的 120 s、速度任务的 duration 回退等）。
        # 与 `_debug_timeout` 互斥（两条入口互相拒绝），所以谁最后生效都一样；
        # 放在后面是为了让语义"任务级 > 单条命令 > server 默认"读起来一致。
        if self._task_timeout_override > 0:
            effective_timeout = self._task_timeout_override

        if not quiet:
            t = [f'{v:.2f}' for v in target]
            extra = f' duration={duration:.1f}s' if duration > 0 else ''
            self.get_logger().info(
                f'Send goal: {type_name} target=[{", ".join(t)}] '
                f'timeout={effective_timeout:.0f}s{extra}')

        if not self._action_client.wait_for_server(timeout_sec=2.0):
            self.get_logger().error('Action server not available')
            return False, 'Action server not available'

        goal = BasicMotion.Goal()
        goal.cmd_type = cmd_type
        goal.axes = axes
        goal.target = [float(v) for v in target]
        goal.timeout = float(effective_timeout)
        goal.duration = float(duration)
        goal.update_only=bool(update_only)
        if tolerance is not None:
            try:
                goal.tolerance = [float(v) for v in tolerance]
            except AttributeError:
                pass
        if getattr(self, '_task_hold_on_timeout', False):
            try:
                goal.hold_on_timeout = True
            except AttributeError:
                pass

        send_future = self._action_client.send_goal_async(goal)
        send_deadline = time.monotonic() + 5.0
        while rclpy.ok() and not self.stopped and not send_future.done() and time.monotonic() < send_deadline:
            time.sleep(0.01)

        # ── R4：从这里开始，**任何**提前 return 都必须先取消已经发出去的 goal ──
        # 原实现在 `stopped` 分支直接 return，而此时 `send_goal_async` 已经调用过、
        # goal 可能已被服务端接受，`_active_goal_handle` 却还是 None（句柄要等
        # response 回来才有）—— 于是 `/task/stop` 找不到它、谁都不会取消，
        # 船继续走到目标。实测：`/task/stop` 之后 basic_motion 的 `等待到达`
        # 一路继续了十几秒。
        if not send_future.done() and self.stopped:
            # stop/退出先到了：给 send 一个短宽限期把响应对回来，好拿到句柄去取消。
            # 正常情况下 `done()` 早就在第一次循环时就为真，这里不会真的等。
            grace = time.monotonic() + 1.0
            while not send_future.done() and time.monotonic() < grace:
                time.sleep(0.01)

        goal_handle = send_future.result() if send_future.done() else None
        if goal_handle is not None:
            self._active_goal_handle = goal_handle

        if not rclpy.ok() or self.stopped:
            self._cancel_goal(goal_handle, '发送期间收到 stop/退出')
            self._active_goal_handle = None
            if not quiet:
                self.get_logger().warn(f'Goal interrupted (stopped={self.stopped})')
            return False, 'Stopped'

        if goal_handle is None:
            self.get_logger().error('Goal send timeout (5.0s, DDS reply lost)')
            return False, 'Goal send timeout'

        if not goal_handle.accepted:
            self._active_goal_handle = None
            self.get_logger().error(f'Goal rejected by server')
            return False, 'Goal rejected by server'

        if not quiet:
            self.get_logger().info(f'Goal accepted, waiting for result...')

        result_future = goal_handle.get_result_async()
        # 客户端兜底超时：防止 DDS 丢 result 回包导致整个任务线程永久卡死
        result_wait_s = (
            max(5.0, float(effective_timeout) + 8.0)
            if effective_timeout > 0
            else 75.0
        )
        result_deadline = time.monotonic() + result_wait_s
        while rclpy.ok() and not self.stopped and not result_future.done() and time.monotonic() < result_deadline:
            time.sleep(0.01)
        self._active_goal_handle = None
        if not rclpy.ok() or self.stopped:
            # 同一个道理：goal 还在跑，必须取消（`_stop_task_cb` 通常已经取消过一次，
            # 重复取消在服务端是安全的）。
            self._cancel_goal(goal_handle, '等待结果期间收到 stop/退出')
            if not quiet:
                self.get_logger().warn(f'Goal result interrupted (stopped={self.stopped})')
            return False, 'Stopped'
        if not result_future.done():
            self._cancel_goal(goal_handle, f'客户端结果等待超时 ({result_wait_s:.1f}s)')
            self.get_logger().error(f'Result timeout ({result_wait_s:.1f}s, DDS reply lost)')
            return False, 'Result timeout'

        result = result_future.result().result
        try:
            self._last_action_code = int(getattr(result, 'code', 0))
            self._last_action_final_pose = [float(v) for v in
                                            (getattr(result, 'final_pose', []) or [])]
        except Exception:
            self._last_action_code = 0
            self._last_action_final_pose = []
        if not result.success:
            if (
                not update_only
                and cmd_type != BasicMotion.Goal.START
                and 'waiting for valid odom' in str(result.message).lower()
                and not self.stopped
                and getattr(self, '_arm_retry_depth', 0) < 3
            ):
                self._arm_retry_depth = getattr(self, '_arm_retry_depth', 0) + 1
                self.get_logger().warn(
                    f'{type_name} transient ARM/odom wait ({self._arm_retry_depth}/3), '
                    f'retrying in 1.2s...')
                try:
                    time.sleep(1.2)
                    if not self.stopped:
                        return self._send_action_goal(
                            cmd_type, target, axes=axes, timeout=timeout,
                            quiet=quiet, duration=duration, update_only=update_only)
                finally:
                    self._arm_retry_depth = max(0, self._arm_retry_depth - 1)
            t_str = ', '.join(f'{v:.2f}' for v in target)
            self.get_logger().error(
                f'{type_name} FAILED: {result.message} '
                f'target=[{t_str}]')
        elif not quiet:
            self.get_logger().info(f'Goal result: SUCCESS')
        return result.success, result.message

    # ========================================================================
    # Task implementations
    # ========================================================================

    # --- START ---

    # ── 启动前状态检查 ──────────────────────────────────────────────

    def _sleep_or_skip(self, seconds: float, skip: threading.Event) -> bool:
        """Sleep, but return True early if skip is triggered by Enter press."""
        deadline = time.time() + seconds
        while time.time() < deadline and not skip.is_set():
            time.sleep(min(0.1, deadline - time.time()))
        return skip.is_set()

    def _listen_skip(self, skip: threading.Event, done: threading.Event) -> None:
        """后台监听 stdin 的 Enter，用来跳过启动前准备。

        **为什么不用 `input()`**：`input()` 在一个永不返回的守护线程里会一直
        持有 stdout/stdin 的 `BufferedReader` 锁，解释器退出时 CPython 拿不到
        那把锁，直接
        ``Fatal Python error: _enter_buffered_busy: could not acquire lock for
        <_io.BufferedReader name='<stdin>'> at interpreter shutdown``
        → **SIGABRT（exit code -6）**。2026-10-12 实测：只要跑过一次 `start`
        任务，之后任何一次 Ctrl+C 都是崩溃退出而不是干净退出。
        改用 `select` + `os.read`：不碰缓冲对象、可超时轮询、`done` 置位即返回。
        """
        try:
            fd = sys.stdin.fileno()
        except (AttributeError, ValueError, OSError):
            return          # 没有可用的 stdin（例如 launch 里 stdin 被关闭）
        while not done.is_set() and not skip.is_set():
            try:
                ready, _, _ = select.select([fd], [], [], 0.2)
            except (OSError, ValueError):
                return
            if not ready:
                continue
            try:
                data = os.read(fd, 1024)
            except OSError:
                return
            if not data:
                return      # stdin 到 EOF
            if b'\n' in data or b'\r' in data:
                skip.set()
                return

    def _task_start(self, p: dict) -> bool:
        # ── 后台监听 Enter 键跳过准备 ──
        skip = threading.Event()
        done = threading.Event()

        listener = threading.Thread(
            target=self._listen_skip, args=(skip, done), daemon=True)
        self.get_logger().info('按 回车 跳过检查和准备，直接发车')
        listener.start()
        try:
            result = self._start_sequence(skip)
            if skip.is_set():
                self.get_logger().warn('⚠ 跳过准备，直接发车!')
            return result
        finally:
            done.set()      # 让监听线程尽快退出（否则它会一直等到进程结束）

    def _start_sequence(self, skip: threading.Event) -> bool:
        """灯光/等待序列；`skip` 被置位时立刻发车。"""
        self.get_logger().info('YouLong_AUV_Control_System 准备启动，请做好拔缆准备')
        self.set_light(3, 'LED')
        if self._sleep_or_skip(1, skip):
            return self._do_start()
        self.light_off()
        self.get_logger().info(f'AUV 即将发动，请把缆或发布把缆命令')

        for i in range(1):
            if self._sleep_or_skip(0.5, skip):
                return self._do_start()
            self.set_light(1, 'LED')
            if self._sleep_or_skip(0.5, skip):
                return self._do_start()
            self.light_off()

        self.get_logger().info(f'AUV 将在6秒后启动，已经可以拔缆了')

        for i in range(7):
            if self._sleep_or_skip(0.25, skip):
                return self._do_start()
            self.set_light(2, 'LED')
            if self._sleep_or_skip(0.25, skip):
                return self._do_start()
            self.light_off()

        self.get_logger().info(f'AUV 将在两秒后启动，如果你能看到这一条信息，说明已经有点晚了')

        if self._sleep_or_skip(1, skip):
            return self._do_start()
        self.set_light(2, 'LED')
        if self._sleep_or_skip(1, skip):
            return self._do_start()
        self.light_off()

        return self._do_start()

    def _do_start(self) -> bool:
        """发送 START action goal，初始化 odom 原点（启动竞态自动重试，兼容波浪/GPU 慢启动）。"""
        self.light_off()
        max_attempts = 35
        msg = ''
        for attempt in range(1, max_attempts + 1):
            if self.stopped:
                return False
            success, msg = self._send_action_goal(
                BasicMotion.Goal.START, [0.0, 0.0, 0.0, 0.0], timeout=0)
            if success:
                self._cmd_x = self._cmd_y = self._cmd_z = self._cmd_yaw = 0.0
                return True
            if attempt < max_attempts and not self.stopped:
                self.get_logger().warn(
                    f'START attempt {attempt}/{max_attempts} failed ({msg}), retrying in 1.0s...')
                time.sleep(1.0)
        self.get_logger().error(f'START failed after retries: {msg}')
        return False

    # --- SET tasks (absolute positioning) ---

    def _task_setx(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.SET,
            [p['x'], self._cmd_y, self._cmd_z, self._cmd_yaw],
            "x")
        self.get_logger().info(f'setx: {msg}')
        if success:
            self._cmd_x = p['x']
        return success

    def _task_sety(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.SET,
            [self._cmd_x, p['y'], self._cmd_z, self._cmd_yaw],
            "y")
        self.get_logger().info(f'sety: {msg}')
        if success:
            self._cmd_y = p['y']
        return success

    def _task_setz(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.SET,
            [self._cmd_x, self._cmd_y, p['z'], self._cmd_yaw],
            "z")
        self.get_logger().info(f'setz: {msg}')
        if success:
            self._cmd_z = p['z']
        return success

    def _task_setrz(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.SET,
            [self._cmd_x, self._cmd_y, self._cmd_z, p['rz']],
            "rz")
        self.get_logger().info(f'setrz: {msg}')
        if success:
            self._cmd_yaw = p['rz']
        return success

    def _task_setxy(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.SET,
            [p['x'], p['y'], self._cmd_z, self._cmd_yaw],
            "xy")
        self.get_logger().info(f'setxy: {msg}')
        if success:
            self._cmd_x, self._cmd_y = p['x'], p['y']
        return success

    def _task_setxyz(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.SET,
            [p['x'], p['y'], p['z'], self._cmd_yaw],
            "xyz")
        self.get_logger().info(f'setxyz: {msg}')
        if success:
            self._cmd_x, self._cmd_y, self._cmd_z = p['x'], p['y'], p['z']
        return success

    def _task_setxyzrz(self, p: dict) -> bool:
        x, y, z, yaw = p['x'], p['y'], p['z'], p.get('rz', self._cmd_yaw)
        success, msg = self._send_action_goal(
            BasicMotion.Goal.SET, [x, y, z, yaw], "xyzrz")
        self.get_logger().info(f'setxyzrz: {msg}')
        if success:
            self._cmd_x, self._cmd_y, self._cmd_z = x, y, z
            self._cmd_yaw = yaw
        return success

    def _task_setxyrz(self, p: dict) -> bool:
        yaw = p.get('rz', self._cmd_yaw)
        success, msg = self._send_action_goal(
            BasicMotion.Goal.SET,
            [p['x'], p['y'], self._cmd_z, yaw],
            "xyrz")
        self.get_logger().info(f'setxyrz: {msg}')
        if success:
            self._cmd_x, self._cmd_y = p['x'], p['y']
            self._cmd_yaw = yaw
        return success

    # --- BMOVE tasks (body frame stepping) ---

    def _task_bmovex(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.BMOVE, [p['dx'], 0.0, 0.0, 0.0], "x")
        self.get_logger().info(f'bmovex: {msg}')
        if success:
            cy, sy = math.cos(math.radians(self._cmd_yaw)), math.sin(math.radians(self._cmd_yaw))
            self._cmd_x += cy * p['dx']
            self._cmd_y += sy * p['dx']
        return success

    def _task_bmovey(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.BMOVE, [0.0, p['dy'], 0.0, 0.0], "y")
        self.get_logger().info(f'bmovey: {msg}')
        if success:
            cy, sy = math.cos(math.radians(self._cmd_yaw)), math.sin(math.radians(self._cmd_yaw))
            self._cmd_x += -sy * p['dy']
            self._cmd_y += cy * p['dy']
        return success

    def _task_bmovez(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.BMOVE, [0.0, 0.0, p['dz'], 0.0], "z")
        self.get_logger().info(f'bmovez: {msg}')
        if success:
            self._cmd_z += p['dz']
        return success

    def _task_bmoverz(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.BMOVE, [0.0, 0.0, 0.0, p['drz']], "rz")
        self.get_logger().info(f'bmoverz: {msg}')
        if success:
            self._cmd_yaw += p['drz']
        return success

    def _task_bmovexy(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.BMOVE, [p['dx'], p['dy'], 0.0, 0.0], "xy")
        self.get_logger().info(f'bmovexy: {msg}')
        if success:
            cy, sy = math.cos(math.radians(self._cmd_yaw)), math.sin(math.radians(self._cmd_yaw))
            self._cmd_x += cy * p['dx'] - sy * p['dy']
            self._cmd_y += sy * p['dx'] + cy * p['dy']
        return success

    def _task_bmovexyz(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.BMOVE, [p['dx'], p['dy'], p['dz'], 0.0], "xyz")
        self.get_logger().info(f'bmovexyz: {msg}')
        if success:
            cy, sy = math.cos(math.radians(self._cmd_yaw)), math.sin(math.radians(self._cmd_yaw))
            self._cmd_x += cy * p['dx'] - sy * p['dy']
            self._cmd_y += sy * p['dx'] + cy * p['dy']
            self._cmd_z += p['dz']
        return success

    # --- WMOVE tasks (世界系步进：参数为绝对世界坐标，内部计算偏移) ---

    def _task_wmovex(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.WMOVE, [p['x'], 0.0, 0.0, 0.0], "x")
        self.get_logger().info(f'wmovex: {msg}')
        if success:
            self._cmd_x = p['x']
        return success

    def _task_wmovey(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.WMOVE, [0.0, p['y'], 0.0, 0.0], "y")
        self.get_logger().info(f'wmovey: {msg}')
        if success:
            self._cmd_y = p['y']
        return success

    def _task_wmovez(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.WMOVE, [0.0, 0.0, p['z'], 0.0], "z")
        self.get_logger().info(f'wmovez: {msg}')
        if success:
            self._cmd_z = p['z']
        return success

    def _task_wmoverz(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.WMOVE, [0.0, 0.0, 0.0, p['rz']], "rz")
        self.get_logger().info(f'wmoverz: {msg}')
        if success:
            self._cmd_yaw = p['rz']
        return success

    def _task_wmovexy(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.WMOVE, [p['x'], p['y'], 0.0, 0.0], "xy")
        self.get_logger().info(f'wmovexy: {msg}')
        if success:
            self._cmd_x, self._cmd_y = p['x'], p['y']
        return success

    def _task_wmovexyz(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.WMOVE, [p['x'], p['y'], p['z'], 0.0], "xyz")
        self.get_logger().info(f'wmovexyz: {msg}')
        if success:
            self._cmd_x, self._cmd_y, self._cmd_z = p['x'], p['y'], p['z']
        return success

    # --- WTRAVEL tasks (世界系直线：参数为绝对世界坐标) ---

    def _task_wtravelx(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.WTRAVEL, [p['x'], 0.0, 0.0, 0.0], "x")
        self.get_logger().info(f'wtravelx: {msg}')
        if success:
            self._cmd_x = p['x']
        return success

    def _task_wtravely(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.WTRAVEL, [0.0, p['y'], 0.0, 0.0], "y")
        self.get_logger().info(f'wtravely: {msg}')
        if success:
            self._cmd_y = p['y']
        return success

    def _task_wtravelz(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.WTRAVEL, [0.0, 0.0, p['z'], 0.0], "z")
        self.get_logger().info(f'wtravelz: {msg}')
        if success:
            self._cmd_z = p['z']
        return success

    def _task_wtravelxy(self, p: dict) -> bool:
        timeout = float(p.get('timeout', p.get('time_out', 120.0)))
        success, msg = self._send_action_goal(
            BasicMotion.Goal.WTRAVEL, [p['x'], p['y'], 0.0, 0.0], "xy",
            timeout=timeout)
        self.get_logger().info(f'wtravelxy: {msg}')
        if success:
            self._cmd_x, self._cmd_y = p['x'], p['y']
        return success

    def _task_wtravelxyz(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.WTRAVEL, [p['x'], p['y'], p['z'], 0.0], "xyz")
        self.get_logger().info(f'wtravelxyz: {msg}')
        if success:
            self._cmd_x, self._cmd_y, self._cmd_z = p['x'], p['y'], p['z']
        return success

    # --- BTRAVEL tasks (body frame linear travel: body→world + turn + go) ---

    def _task_btravelx(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.BTRAVEL, [p['dx'], 0.0, 0.0, 0.0], "x")
        self.get_logger().info(f'btravelx: {msg}')
        if success:
            cy, sy = math.cos(math.radians(self._cmd_yaw)), math.sin(math.radians(self._cmd_yaw))
            self._cmd_x += cy * p['dx']
            self._cmd_y += sy * p['dx']
        return success

    def _task_btravely(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.BTRAVEL, [0.0, p['dy'], 0.0, 0.0], "y")
        self.get_logger().info(f'btravely: {msg}')
        if success:
            cy, sy = math.cos(math.radians(self._cmd_yaw)), math.sin(math.radians(self._cmd_yaw))
            self._cmd_x += -sy * p['dy']
            self._cmd_y += cy * p['dy']
        return success

    def _task_btravelz(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.BTRAVEL, [0.0, 0.0, p['dz'], 0.0], "z")
        self.get_logger().info(f'btravelz: {msg}')
        if success:
            self._cmd_z += p['dz']
        return success

    def _task_btravelxy(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.BTRAVEL, [p['dx'], p['dy'], 0.0, 0.0], "xy")
        self.get_logger().info(f'btravelxy: {msg}')
        if success:
            cy, sy = math.cos(math.radians(self._cmd_yaw)), math.sin(math.radians(self._cmd_yaw))
            self._cmd_x += cy * p['dx'] - sy * p['dy']
            self._cmd_y += sy * p['dx'] + cy * p['dy']
        return success

    def _task_btravelxyz(self, p: dict) -> bool:
        success, msg = self._send_action_goal(
            BasicMotion.Goal.BTRAVEL, [p['dx'], p['dy'], p['dz'], 0.0], "xyz")
        self.get_logger().info(f'btravelxyz: {msg}')
        if success:
            cy, sy = math.cos(math.radians(self._cmd_yaw)), math.sin(math.radians(self._cmd_yaw))
            self._cmd_x += cy * p['dx'] - sy * p['dy']
            self._cmd_y += sy * p['dx'] + cy * p['dy']
            self._cmd_z += p['dz']
        return success

    # --- 速度 / 推力 / STAY tasks (2026-10-12) ---
    #
    # 这几种命令**不更新 `_cmd_x/_cmd_y/_cmd_z/_cmd_yaw`**：task_runner 的位置
    # 跟踪是"按命令累加"而不是按里程计，而速度/推力命令产生的位移取决于实际
    # 持续时间与水流/姿态，累加不出来。**因此不要在一条任务列表里把速度命令和
    # 依赖 `_cmd_*` 的 BMOVE/BTRAVEL 混用** —— 混用会让后者用到过时的起点。
    # 位置跟踪是既有的有意设计（见 task_runner 顶部注释：实机不发布 AuvState）。

    def _continuous_goal(self, cmd_type, values, p, label):
        """速度/推力任务的共同外壳：duration 与 timeout 一起给，保证有界。"""
        duration = float(p.get('duration', p.get('time_out', 0.0)))
        success, msg = self._send_action_goal(
            cmd_type, values, p.get('axes', ''),
            timeout=duration if duration > 0 else 60.0, duration=duration)
        self.get_logger().info(f'{label}: {msg}')
        return success

    def _task_bvelocity(self, p: dict) -> bool:
        """机体系速度保持。params: vx, vy, vz, vyaw(度/秒), duration, axes?

        命令在 ``duration`` 秒后自动收尾为原地保持；被打断（抢占/cancel）也会
        立刻收尾。所以"前进 3 秒"就是一条任务，不需要拿 SET 微步去凑。
        """
        return self._continuous_goal(
            BasicMotion.Goal.BVELOCITY,
            [float(p.get('vx', 0.0)), float(p.get('vy', 0.0)),
             float(p.get('vz', 0.0)), float(p.get('vyaw', 0.0))],
            p, 'bvelocity')

    def _task_wvelocity(self, p: dict) -> bool:
        """世界系速度保持（同 ``bvelocity``，但方向不随艇头转）。"""
        return self._continuous_goal(
            BasicMotion.Goal.WVELOCITY,
            [float(p.get('vx', 0.0)), float(p.get('vy', 0.0)),
             float(p.get('vz', 0.0)), float(p.get('vyaw', 0.0))],
            p, 'wvelocity')

    def _task_bforce(self, p: dict) -> bool:
        """机体系推力保持。params: fx, fy, fz, mz, duration, axes?

        力/力矩均归一化为 [-1, 1]，量纲见 docs/interfaces/service_action_contract.md。
        """
        return self._continuous_goal(
            BasicMotion.Goal.BFORCE,
            [float(p.get('fx', 0.0)), float(p.get('fy', 0.0)),
             float(p.get('fz', 0.0)), float(p.get('mz', 0.0))],
            p, 'bforce')

    def _task_wforce(self, p: dict) -> bool:
        """世界系推力保持（参数同上）。"""
        return self._continuous_goal(
            BasicMotion.Goal.WFORCE,
            [float(p.get('fx', 0.0)), float(p.get('fy', 0.0)),
             float(p.get('fz', 0.0)), float(p.get('mz', 0.0))],
            p, 'wforce')

    def _task_stay(self, p: dict) -> bool:
        """原地保持：把目标设为当前位姿后立即返回（无 duration，纯 latch）。"""
        success, msg = self._send_action_goal(
            BasicMotion.Goal.STAY, [0.0, 0.0, 0.0, 0.0])
        self.get_logger().info(f'stay: {msg}')
        return success

    # --- Special tasks ---


    def _task_navigate(self, p: dict) -> bool:
        x = p.get('x', self._cmd_x)
        y = p.get('y', self._cmd_y)
        z = p.get('z', self._cmd_z)
        yaw = p.get('rz', self._cmd_yaw)
        success, msg = self._send_action_goal(
            BasicMotion.Goal.SET, [x, y, z, yaw], "xyzrz", timeout=120.0)
        self.get_logger().info(f'navigate: {msg}')
        if success:
            self._cmd_x, self._cmd_y, self._cmd_z, self._cmd_yaw = x, y, z, yaw
        return success

    def _task_wait(self, p: dict) -> bool:
        duration = p.get('duration', 1.0)
        time.sleep(duration)
        return True

    def _task_follow_line(self, p: dict) -> bool:
        """执行管道巡线任务 — 创建 LineFollower 子对象并运行。"""
        follower = LineFollower(self, p)
        try:
            return follower.execute()
        finally:
            follower.destroy()

    def _task_arrow_surface(self, p: dict) -> bool:
        """执行箭头对准+出水任务 — 创建 ArrowSurfacer 子对象并运行。"""
        surfacer = ArrowSurfacer(self, p)
        try:
            return surfacer.execute()
        finally:
            surfacer.destroy()

    def _task_avoid_orange_flare(self, p: dict) -> bool:
        """执行 SAUVC 躲避橙色障碍杆任务 — 创建 OrangeFlareAvoider 子对象并运行。"""
        avoider = OrangeFlareAvoider(self, p)
        try:
            return avoider.execute()
        finally:
            avoider.destroy()

    def _task_dive_calibrate(self, p: dict) -> bool:
        """执行出发下沉 + 微摆头时间戳自校准子任务（严格不超出 target_depth）。"""
        cal = TimeSyncCalibrator(self, p)
        try:
            return cal.execute()
        finally:
            cal.destroy()

    def _task_field_navigate(self, p: dict) -> bool:
        """执行调和势场法（HPF）滚动窗口避障导航任务 — 创建 FieldNavigator 并运行。"""
        nav = FieldNavigator(self, p)
        try:
            return nav.execute()
        finally:
            nav.destroy()

    def _task_pass_gate(self, p: dict) -> bool:
        """执行 SAUVC 找门+对准+穿门任务 — 创建 GatePasser 子对象并运行。"""
        passer = GatePasser(self, p)
        try:
            ok = passer.execute()
            if ok:
                self.update_mission_state(gate_passed=True)
            return ok
        finally:
            passer.destroy()

    def _task_read_apriltag_order(self, p: dict) -> bool:
        """执行 SAUVC 过门后回看出发框 AprilTag 36h11 读取撞杆顺序任务。"""
        reader = AprilTagOrderReader(self, p)
        return reader.execute()

    def _task_reacquire_ball(self, p: dict) -> bool:
        """执行 SAUVC 扔球后重捕获任务（简单对准 + 可选 servo2 接口）。"""
        reacquirer = BallReacquirer(self, p)
        return reacquirer.execute()

    def _task_approach_blue_drum(self, p: dict) -> bool:
        """执行 SAUVC 蓝桶接近+Yaw对准+防撞抬升任务 — 创建 DrumApproacher 子对象并运行。"""
        approacher = DrumApproacher(self, p)
        try:
            return approacher.execute()
        finally:
            approacher.destroy()

    def _task_bump_flare(self, p: dict) -> bool:
        """执行 SAUVC 单色立标撞击任务 — 若配置 order_index 则从黑板 flare_order 动态选色。"""
        eff = dict(p)
        order_idx = eff.get('order_index')
        if order_idx is not None:
            with self._mission_state_lock:
                order = self.mission_state.get('flare_order')
            if isinstance(order, (list, tuple)) and 0 <= int(order_idx) < len(order):
                color = str(order[int(order_idx)]).strip().lower()
                eff['flare_color'] = color
                targets = eff.get('flare_targets') or {}
                if color in targets and isinstance(targets[color], dict):
                    tinfo = targets[color]
                    if 'flare_class_id' in tinfo:
                        eff['flare_class_id'] = int(tinfo['flare_class_id'])
                    if 'target_x' in tinfo:
                        eff['target_x'] = float(tinfo['target_x'])
                    if 'target_y' in tinfo:
                        eff['target_y'] = float(tinfo['target_y'])
                self.get_logger().info(
                    f'[BLACKBOARD] bump_flare order_index={order_idx} -> color={color} '
                    f'(cid={eff.get("flare_class_id")}, preset=({eff.get("target_x")}, {eff.get("target_y")}))'
                )
        bumper = FlareBumper(self, eff)
        try:
            ok = bumper.execute()
            if ok:
                bumped_cid = int(getattr(bumper, '_flare_cid', eff.get('flare_class_id', -1)))
                if bumped_cid >= 0:
                    with self._mission_state_lock:
                        prev = list(self.mission_state.get('bumped_flare_cids') or [])
                    if bumped_cid not in prev:
                        prev.append(bumped_cid)
                        self.update_mission_state(bumped_flare_cids=prev)
            return ok
        finally:
            bumper.destroy()

    def _task_pass_qualification_gate(self, p: dict) -> bool:
        """执行 SAUVC 资格赛正向穿门 -> 180° 掉头 -> 反向穿门任务。"""
        qual = QualificationGatePasser(self, p)
        try:
            return qual.execute()
        finally:
            qual.destroy()

    def _task_surface_in_square(self, p: dict) -> bool:
        """执行 SAUVC 上浮区航渡与垂直上浮任务 — 创建 SurfacingZone 子对象并运行。"""
        surf = SurfacingZone(self, p)
        try:
            return surf.execute()
        finally:
            surf.destroy()

    # ── 投信标 / 采水 / 释放取水器 ─────────────────────────────────

    def _downward_fallback_search(
        self,
        class_id: int,
        label: str,
        *,
        radius: float = _DROP_DOWN_SEARCH_RADIUS,
        step: float = _DROP_DOWN_SEARCH_STEP,
        search_depth: float | None = _DROP_DOWN_SEARCH_DEPTH,
        min_hits: int = _DROP_DOWN_SEARCH_MIN_HITS,
        timeout_s: float = _DROP_DOWN_SEARCH_TIMEOUT,
        arrive_tol: float = _DROP_DOWN_SEARCH_ARRIVE_TOL,
        hold_s: float = _DROP_DOWN_SEARCH_HOLD_S,
    ) -> bool:
        """下视对准失败 (TARGET_LOST) 时的可调深小半径方阵兜底搜索。"""
        if search_depth is not None:
            sz = float(search_depth)
            if abs(sz - self._cmd_z) > 0.03:
                self.get_logger().info(
                    f'🔍 Fallback search [{label}]: setting search_depth -> z={sz:.2f}m'
                )
                ok, msg = self._send_action_goal(
                    BasicMotion.Goal.SET,
                    [self._cmd_x, self._cmd_y, sz, self._cmd_yaw],
                    'z',
                    timeout=25.0,
                )
                if ok:
                    self._cmd_z = sz
                else:
                    self.get_logger().warn(
                        f'Fallback search [{label}]: search_depth SET failed: {msg}'
                    )

        pose = self._robot_pose
        if pose is not None:
            ox, oy, oyaw = float(pose[0]), float(pose[1]), float(pose[5])
        else:
            ox, oy, oyaw = float(self._cmd_x), float(self._cmd_y), float(self._cmd_yaw)

        radius = max(0.3, float(radius))
        step = max(0.3, min(radius, float(step)))
        # 生成平滑切向阿基米德螺旋：r(θ) = b * θ，每圈半径增量为 step，
        # 按等弧长 (~0.55m) 采样航点，全程车头朝向切线方向正向推进，彻底避免慢速横移。
        b = step / (2.0 * math.pi)
        theta_max = radius / b
        arc_step = 0.55
        waypoints: list[tuple[float, float]] = []
        theta = 0.5  # 从小半径起步
        while theta <= theta_max:
            r = b * theta
            wx_c, wy_c = self._clamp_xy_inside_pool(
                ox + r * math.cos(theta), oy + r * math.sin(theta), margin=0.85
            )
            waypoints.append((wx_c, wy_c))
            # ds = sqrt(r^2 + b^2) dtheta
            dtheta = arc_step / max(0.25, math.hypot(r, b))
            theta += min(0.75, dtheta)
        if not waypoints or math.hypot(waypoints[-1][0] - ox, waypoints[-1][1] - oy) < radius - 0.15:
            wx_c, wy_c = self._clamp_xy_inside_pool(
                ox + radius * math.cos(theta_max), oy + radius * math.sin(theta_max), margin=0.85
            )
            waypoints.append((wx_c, wy_c))

        self.get_logger().info(
            f'🔍 Fallback search [{label}]: tangent-yaw Archimedes spiral '
            f'origin=({ox:.2f}, {oy:.2f}, z={self._cmd_z:.2f}m), '
            f'radius={radius:.2f}m, pitch={step:.2f}m, waypoints={len(waypoints)}'
        )

        deadline = time.monotonic() + max(1.0, float(timeout_s))
        hits = 0
        min_hits = max(1, int(min_hits))

        def _check_found() -> bool:
            nonlocal hits
            if self._best_down_detection(class_id) is not None:
                hits += 1
                if hits >= min_hits:
                    self._send_action_goal(
                        BasicMotion.Goal.STAY, [0.0, 0.0, 0.0, 0.0], '', timeout=2.0, quiet=True
                    )
                    self.get_logger().info(
                        f'🔍 Fallback search [{label}]: reacquired target (hits={hits})'
                    )
                    return True
            else:
                hits = 0
            return False

        for wx, wy in waypoints:
            if self.stopped or time.monotonic() >= deadline:
                return False
            arrived_at: float | None = None
            while not self.stopped and time.monotonic() < deadline:
                if _check_found():
                    return True
                cur = self._robot_pose
                if cur is not None:
                    dx = wx - float(cur[0])
                    dy = wy - float(cur[1])
                    dist = math.hypot(dx, dy)
                    cmd_yaw = (
                        (math.degrees(math.atan2(dy, dx)) + 180.0) % 360.0 - 180.0
                        if dist > 0.15 else oyaw
                    )
                else:
                    dist = 0.0
                    cmd_yaw = oyaw
                ok, _ = self._send_action_goal(
                    BasicMotion.Goal.SET,
                    [wx, wy, self._cmd_z, cmd_yaw],
                    'xyzrz',
                    timeout=2.0,
                    quiet=True,
                    update_only=True,
                )
                if ok:
                    self._cmd_x, self._cmd_y, self._cmd_yaw = wx, wy, cmd_yaw
                    oyaw = cmd_yaw
                if cur is not None:
                    if dist <= arrive_tol:
                        if hold_s <= 0.0:
                            break
                        if arrived_at is None:
                            arrived_at = time.monotonic()
                        elif (time.monotonic() - arrived_at) >= hold_s:
                            break
                else:
                    break
                time.sleep(0.10)

        self.get_logger().warn(f'🔍 Fallback search [{label}]: target not found within {radius:.2f}m')
        return False

    def _objects_cb(self, msg: ObjectPositionArray):
        with self._tracked_objects_lock:
            self._tracked_objects = (time.monotonic(), list(msg.objects))

    def _best_tracked_object_odom(
        self,
        class_id: int,
        *,
        min_quality: float = 0.35,
        max_age_s: float = 60.0,
    ) -> tuple[float, float, float, float] | None:
        """返回 /perception/objects 中指定类别质量最高的目标 odom 坐标 (x, y, z, quality)。"""
        with self._tracked_objects_lock:
            snap = self._tracked_objects
        if snap is None:
            return None
        ts, objs = snap
        if max_age_s > 0.0 and (time.monotonic() - ts) > max_age_s:
            return None
        best = None
        best_q = -1.0
        for obj in objs:
            if int(getattr(obj, 'class_id', -1)) != int(class_id):
                continue
            q = float(getattr(obj, 'localization_quality', 0.0))
            if q < min_quality:
                continue
            if q > best_q:
                best_q = q
                best = obj
        if best is None:
            return None
        ox, oy, oz = self.map_to_odom(
            float(best.world_x), float(best.world_y), float(best.world_z)
        )
        return (ox, oy, oz, best_q)

    def _clamp_xy_inside_pool(self, x: float, y: float, margin: float = 0.85) -> tuple:
        """Clamp an odom-frame (x, y) point inside the 50m x 25m pool walls with safety margin."""
        corners = (
            self.map_to_odom(0.0, -12.5)[:2],
            self.map_to_odom(50.0, -12.5)[:2],
            self.map_to_odom(0.0, 12.5)[:2],
            self.map_to_odom(50.0, 12.5)[:2],
        )
        xs_c = [c[0] for c in corners]
        ys_c = [c[1] for c in corners]
        if min(xs_c) + margin < max(xs_c) - margin and min(ys_c) + margin < max(ys_c) - margin:
            cx = max(min(xs_c) + margin, min(max(xs_c) - margin, float(x)))
            cy = max(min(ys_c) + margin, min(max(ys_c) - margin, float(y)))
            return (cx, cy)
        return (float(x), float(y))

    def _drum_line_y_scan(
        self,
        *,
        target_cid: int,
        ref_cid: int = 4,
        min_quality: float = 0.30,
        span_m: float = 7.0,
        search_depth: float | None = 0.5,
        min_hits: int = 2,
        timeout_s: float = 55.0,
    ) -> bool:
        """SAUVC 规则利用：蓝桶与 3 个红桶共线（odom 系 x 相同，仅 y 不同）。

        若下视当前看到红桶或 /perception/objects 有高置信度红桶定位，
        先对准该红桶并锁定其 x 坐标，仅移动 y 坐标沿桶列直线扫找蓝桶。
        """
        if ref_cid < 0 or ref_cid == target_cid:
            return False
        # 优先使用已定位的红桶作为桶列锚点；若当前下视正对着红桶则直接用当前位姿
        anchor = self._best_tracked_object_odom(
            ref_cid, min_quality=min_quality, max_age_s=120.0
        )
        cur = self._robot_pose
        if cur is None:
            return False
        cx, cy = float(cur[0]), float(cur[1])
        down_red = self._best_down_detection(ref_cid) is not None
        if anchor is None and not down_red:
            return False

        sz = float(search_depth) if search_depth is not None else float(self._cmd_z)
        if abs(sz - self._cmd_z) > 0.03:
            ok_z, _ = self._send_action_goal(
                BasicMotion.Goal.SET,
                [self._cmd_x, self._cmd_y, sz, self._cmd_yaw],
                'z',
                timeout=25.0,
            )
            if ok_z:
                self._cmd_z = sz

        if anchor is not None:
            ax, ay, _, aq = anchor
            ax, ay = self._clamp_xy_inside_pool(ax, ay, margin=0.85)
            self.get_logger().info(
                f'🎯 Drum-line scan: SET xyz to red drum anchor '
                f'odom=({ax:.2f}, {ay:.2f}, q={aq:.2f}) at z={self._cmd_z:.2f}m'
            )
            ok_a, _ = self._send_action_goal(
                BasicMotion.Goal.SET,
                [ax, ay, self._cmd_z, self._cmd_yaw],
                'xyz',
                timeout=25.0,
                tolerance=(0.35, 0.35, 0.15, 15.0),
            )
            if ok_a:
                self._cmd_x, self._cmd_y = ax, ay
        else:
            ax, ay = cx, cy

        # 若下视正看到红桶，先精细对中到红桶正上方以锁定最准的桶列 x 坐标
        red_anchor_y: float | None = None
        if self._best_down_detection(ref_cid) is not None:
            if self._align_to_class(ref_cid, f'drum-line red anchor (cid={ref_cid})'):
                ft_red = getattr(self, '_last_align_target_xy', None)
                if ft_red is not None:
                    red_anchor_y = float(ft_red[1])
            cur2 = self._robot_pose
            if cur2 is not None:
                ax, ay = float(cur2[0]), float(cur2[1])
                if red_anchor_y is None:
                    red_anchor_y = ay

        # 决定先往哪个 y 方向扫：优先朝蓝桶预测坐标所在一侧
        blue_ref = self._best_tracked_object_odom(target_cid, min_quality=0.05, max_age_s=180.0)
        if blue_ref is not None:
            first_sign = -1.0 if blue_ref[1] < ay else 1.0
        else:
            first_sign = -1.0

        raw_ty0 = ay + first_sign * span_m
        raw_ty1 = ay - first_sign * span_m
        _, ty0 = self._clamp_xy_inside_pool(ax, raw_ty0, margin=0.85)
        _, ty1 = self._clamp_xy_inside_pool(ax, raw_ty1, margin=0.85)
        targets_y = [ty0, ty1]
        deadline = time.monotonic() + max(5.0, float(timeout_s))
        hits = 0
        min_hits = max(1, int(min_hits))
        self.get_logger().info(
            f'🔍 Drum-line Y-scan: holding x={ax:.2f}m, z={self._cmd_z:.2f}m, '
            f'y: {ay:.2f} -> {targets_y[0]:.2f} -> {targets_y[1]:.2f}'
        )

        for ty in targets_y:
            if self.stopped or time.monotonic() >= deadline:
                return False
            scan_yaw = 90.0 if ty > ay else -90.0
            while not self.stopped and time.monotonic() < deadline:
                p = self._robot_pose
                if p is None:
                    break
                cur_y = float(p[1])
                # SAUVC 桶间距 2.0 m：距离已确认红桶中心 < 1.1 m 处不可能是蓝桶，过滤红桶边缘/蓝瓷砖误检
                clear_of_red = (red_anchor_y is None) or (abs(cur_y - red_anchor_y) >= 1.1)
                if clear_of_red and self._best_down_detection(target_cid, min_confidence=0.40) is not None:
                    hits += 1
                    if hits >= min_hits:
                        self._send_action_goal(
                            BasicMotion.Goal.STAY, [0.0, 0.0, 0.0, 0.0], '', timeout=2.0, quiet=True
                        )
                        self.get_logger().info(
                            f'🎯 Drum-line Y-scan: blue drum spotted at y={cur_y:.2f}m (hits={hits})!'
                        )
                        return True
                else:
                    hits = 0
                if abs(ty - cur_y) <= 0.35:
                    break
                # 仅沿 y 轴前进，车头顺方向 (±90°) 以获得最大速度
                step_y = max(-1.1, min(1.1, ty - cur_y))
                cmd_y = cur_y + step_y
                ok, _ = self._send_action_goal(
                    BasicMotion.Goal.SET,
                    [ax, cmd_y, self._cmd_z, scan_yaw],
                    'xyzrz',
                    timeout=2.0,
                    quiet=True,
                    update_only=True,
                )
                if ok:
                    self._cmd_x, self._cmd_y, self._cmd_yaw = ax, cmd_y, scan_yaw
                time.sleep(0.10)
        return False

    def _task_drop_beacon(self, p: dict) -> bool:
        """可选下视对准（含失锁兜底搜桶与深度调节）+ 机体系偏置微调 + 下潜至投球深度 + 稳态 + 舵机开仓 + 投后悬停防吹跑。

        不传 ``align_class_id`` / ``drop_offset_*`` 时保持原有纯舵机触发行为。
        """
        align_cid = int(p.get('align_class_id', -1))
        self._last_align_target_xy = None
        align_depth = p.get('align_depth', None)
        drop_depth = p.get('drop_depth', None)
        drop_offset_x = float(p.get('drop_offset_x', 0.0))
        drop_offset_y = float(p.get('drop_offset_y', 0.0))
        drop_settle_s = max(0.0, float(p.get('drop_settle_s', 0.0)))
        post_open_wait_s = max(0.0, float(p.get('drop_post_open_wait_s', _DROP_POST_OPEN_WAIT_S)))
        down_search_enabled = bool(p.get('down_search_enabled', _DROP_DOWN_SEARCH_ENABLED))
        down_search_radius = float(p.get('down_search_radius', _DROP_DOWN_SEARCH_RADIUS))
        down_search_step = float(p.get('down_search_step', _DROP_DOWN_SEARCH_STEP))
        down_search_depth = p.get('down_search_depth', _DROP_DOWN_SEARCH_DEPTH)
        down_search_min_hits = int(p.get('down_search_min_hits', _DROP_DOWN_SEARCH_MIN_HITS))
        down_search_timeout = float(p.get('down_search_timeout', _DROP_DOWN_SEARCH_TIMEOUT))
        down_search_arrive_tol = float(
            p.get('down_search_arrive_tol', _DROP_DOWN_SEARCH_ARRIVE_TOL)
        )
        down_search_hold_s = float(p.get('down_search_hold_s', _DROP_DOWN_SEARCH_HOLD_S))
        # 规则先验：蓝桶与 3 个红桶排成同一条直线（SAUVC odom 系中 x 相同、仅 y 变化）。
        # 下视没直接看到蓝桶时，若定位到红桶，可先对准红桶再沿 y 轴直线扫桶。
        drum_line_scan_enabled = bool(p.get('drum_line_scan_enabled', True))
        drum_line_scan_span_m = max(1.0, float(p.get('drum_line_scan_span_m', 7.0)))
        drum_line_scan_timeout_s = max(5.0, float(p.get('drum_line_scan_timeout_s', 55.0)))
        # 终极降级：若蓝桶经直线扫桶与螺旋搜桶仍找不到，但 /perception/objects 中有确定定位的红桶，
        # 自动飞往该红桶做下视对准并投球（SAUVC 红桶仍可得基础分）
        fallback_cid = int(p.get('fallback_align_class_id', 4))
        fallback_min_q = float(p.get('fallback_min_quality', 0.35))
        servo_id = int(p.get('servo_id', 1))
        angle = float(p.get('angle_rad', self.ANGLE_DROP_BEACON))
        reset_delay = max(0.0, float(p.get('servo_reset_delay', 0.0)))
        reset_angle = float(p.get('servo_reset_angle', self.ANGLE_INIT))

        if align_depth is not None:
            az = float(align_depth)
            self.get_logger().info(f'🎯 drop_beacon: setting align_depth -> z={az:.2f}m')
            ok, msg = self._send_action_goal(
                BasicMotion.Goal.SET,
                [self._cmd_x, self._cmd_y, az, self._cmd_yaw],
                'z',
                timeout=25.0,
            )
            if ok:
                self._cmd_z = az
            else:
                self.get_logger().warn(f'drop_beacon: align_depth SET failed: {msg}')

        actual_drop_cid = align_cid
        if align_cid >= 0:
            self.get_logger().info(
                f'🎯 drop_beacon: downward stereo aligning to class_id={align_cid}')
            aligned = self._align_to_class(align_cid, f'drop target (cid={align_cid})')
            # 优先直奔已定位的蓝桶本身（规则边界已过滤掉门边误检），红桶锚点扫线降级为兜底
            if not aligned and not self.stopped:
                blue_tracked = self._best_tracked_object_odom(
                    align_cid, min_quality=0.15, max_age_s=120.0
                )
                if blue_tracked is not None:
                    bx, by, _, bq = blue_tracked
                    cur = self._robot_pose
                    cx = float(cur[0]) if cur is not None else float(self._cmd_x)
                    cy = float(cur[1]) if cur is not None else float(self._cmd_y)
                    bdist = math.hypot(bx - cx, by - cy)
                    if bdist > 0.35 and bdist <= 8.0:
                        # Clamp tracked blue drum target inside pool walls (margin=0.65m) to prevent south-wall pins
                        bx_c, by_c = self._clamp_xy_inside_pool(bx, by, margin=0.65)
                        if bx_c != bx or by_c != by:
                            self.get_logger().warn(
                                f'drop_beacon: clamped tracked blue target ({bx:.2f},{by:.2f}) -> ({bx_c:.2f},{by_c:.2f}) inside pool wall margin'
                            )
                            bx, by = bx_c, by_c
                        bz = float(down_search_depth) if down_search_depth is not None else float(self._cmd_z)
                        self.get_logger().info(
                            f'🎯 drop_beacon: direct SET xyz to tracked blue drum '
                            f'odom=({bx:.2f}, {by:.2f}, q={bq:.2f}, dist={bdist:.2f}m) at z={bz:.2f}m (no yaw turn)'
                        )
                        if abs(bz - self._cmd_z) > 0.03:
                            ok_z, _ = self._send_action_goal(
                                BasicMotion.Goal.SET,
                                [self._cmd_x, self._cmd_y, bz, self._cmd_yaw],
                                'z',
                                timeout=15.0,
                                tolerance=(0.35, 0.35, 0.15, 15.0),
                            )
                            if ok_z:
                                self._cmd_z = bz
                        ok_b, msg_b = self._send_action_goal(
                            BasicMotion.Goal.SET,
                            [bx, by, self._cmd_z, self._cmd_yaw],
                            'xyz',
                            timeout=max(18.0, min(35.0, bdist * 9.0 + 6.0)),
                            tolerance=(0.35, 0.35, 0.15, 15.0),
                        )
                        if ok_b:
                            self._cmd_x, self._cmd_y = bx, by
                        else:
                            self.get_logger().warn(
                                f'drop_beacon: direct SET xyz to tracked blue drum failed: {msg_b}'
                            )
                        aligned = self._align_to_class(
                            align_cid, f'drop target direct tracked blue (cid={align_cid})'
                        )
            if not aligned and drum_line_scan_enabled and not self.stopped:
                if self._drum_line_y_scan(
                    target_cid=align_cid,
                    ref_cid=fallback_cid,
                    min_quality=min(0.30, fallback_min_q),
                    span_m=drum_line_scan_span_m,
                    search_depth=down_search_depth,
                    min_hits=down_search_min_hits,
                    timeout_s=drum_line_scan_timeout_s,
                ):
                    aligned = self._align_to_class(
                        align_cid, f'drop target after drum-line scan (cid={align_cid})'
                    )
            if not aligned and down_search_enabled and not self.stopped:
                self.get_logger().warn(
                    f'drop_beacon: downward align failed -> starting fallback search '
                    f'(radius={down_search_radius:.2f}m, depth={down_search_depth})'
                )
                if self._downward_fallback_search(
                    align_cid,
                    f'drop target (cid={align_cid})',
                    radius=down_search_radius,
                    step=down_search_step,
                    search_depth=down_search_depth,
                    min_hits=down_search_min_hits,
                    timeout_s=down_search_timeout,
                    arrive_tol=down_search_arrive_tol,
                    hold_s=down_search_hold_s,
                ):
                    aligned = self._align_to_class(
                        align_cid, f'drop target retry (cid={align_cid})'
                    )
            if not aligned and fallback_cid >= 0 and fallback_cid != align_cid and not self.stopped:
                fb = self._best_tracked_object_odom(
                    fallback_cid, min_quality=fallback_min_q, max_age_s=120.0
                )
                if fb is not None:
                    fx, fy, _, fq = fb
                    fx_c, fy_c = self._clamp_xy_inside_pool(fx, fy, margin=0.65)
                    if fx_c != fx or fy_c != fy:
                        self.get_logger().warn(
                            f'drop_beacon: clamped fallback red drum ({fx:.2f},{fy:.2f}) -> '
                            f'({fx_c:.2f},{fy_c:.2f}) inside pool wall margin'
                        )
                        fx, fy = fx_c, fy_c
                    cur = self._robot_pose
                    cx = float(cur[0]) if cur is not None else float(self._cmd_x)
                    cy = float(cur[1]) if cur is not None else float(self._cmd_y)
                    fyaw = (math.degrees(math.atan2(fy - cy, fx - cx)) + 180.0) % 360.0 - 180.0
                    fz = float(align_depth) if align_depth is not None else float(self._cmd_z)
                    self.get_logger().warn(
                        f'🎯 drop_beacon: blue drum not found -> ultimate fallback to '
                        f'red drum cid={fallback_cid} at odom=({fx:.2f}, {fy:.2f}, q={fq:.2f})'
                    )
                    ok_fb, msg_fb = self._send_action_goal(
                        BasicMotion.Goal.WMOVE,
                        [fx, fy, fz, fyaw],
                        'xyzrz',
                        timeout=60.0,
                    )
                    if ok_fb:
                        self._cmd_x, self._cmd_y, self._cmd_z, self._cmd_yaw = fx, fy, fz, fyaw
                    else:
                        self.get_logger().warn(
                            f'drop_beacon: fallback move to red drum failed: {msg_fb}'
                        )
                    aligned = self._align_to_class(
                        fallback_cid, f'fallback red drum (cid={fallback_cid})'
                    )
                    actual_drop_cid = fallback_cid
            if not aligned:
                self.get_logger().warn(
                    'drop_beacon: downward align did not fully converge, '
                    'continuing with current pose')

        align_target_xy = getattr(self, '_last_align_target_xy', None)
        if align_target_xy is not None:
            yaw_rad = math.radians(self._cmd_yaw)
            drop_tx = (
                align_target_xy[0]
                + drop_offset_x * math.cos(yaw_rad)
                - drop_offset_y * math.sin(yaw_rad)
            )
            drop_ty = (
                align_target_xy[1]
                + drop_offset_x * math.sin(yaw_rad)
                + drop_offset_y * math.cos(yaw_rad)
            )
            self.get_logger().info(
                f'🎯 drop_beacon: SET exact drop pose from align target '
                f'({align_target_xy[0]:.2f}, {align_target_xy[1]:.2f}) '
                f'+ offset ({drop_offset_x:+.3f}, {drop_offset_y:+.3f}) '
                f'-> odom=({drop_tx:.2f}, {drop_ty:.2f}, z={self._cmd_z:.2f}, yaw={self._cmd_yaw:.1f}°)'
            )
            ok, msg = self._send_action_goal(
                BasicMotion.Goal.SET,
                [drop_tx, drop_ty, self._cmd_z, self._cmd_yaw],
                'xyzrz',
                timeout=25.0,
            )
            if ok:
                self._cmd_x, self._cmd_y = drop_tx, drop_ty
            else:
                self.get_logger().warn(f'drop_beacon: exact drop SET failed: {msg}')
        elif abs(drop_offset_x) > 1e-4 or abs(drop_offset_y) > 1e-4:
            self.get_logger().info(
                f'🎯 drop_beacon: BMOVE drop offset '
                f'(dx={drop_offset_x:+.3f}m, dy={drop_offset_y:+.3f}m)')
            ok, msg = self._send_action_goal(
                BasicMotion.Goal.BMOVE,
                [drop_offset_x, drop_offset_y, 0.0, 0.0],
                'xy',
                timeout=15.0,
                quiet=True,
            )
            if ok:
                yaw_rad = math.radians(self._cmd_yaw)
                self._cmd_x += drop_offset_x * math.cos(yaw_rad) - drop_offset_y * math.sin(yaw_rad)
                self._cmd_y += drop_offset_x * math.sin(yaw_rad) + drop_offset_y * math.cos(yaw_rad)
            else:
                self.get_logger().warn(f'drop_beacon: BMOVE offset failed: {msg}')

        if drop_depth is not None:
            dz = float(drop_depth)
            self.get_logger().info(f'🎯 drop_beacon: descending to drop_depth -> z={dz:.2f}m')
            ok, msg = self._send_action_goal(
                BasicMotion.Goal.SET,
                [self._cmd_x, self._cmd_y, dz, self._cmd_yaw],
                'z',
                timeout=25.0,
            )
            if ok:
                self._cmd_z = dz
            else:
                self.get_logger().warn(f'drop_beacon: drop_depth SET failed: {msg}')

        if drop_settle_s > 0.0:
            self._send_action_goal(
                BasicMotion.Goal.STAY, [0.0, 0.0, 0.0, 0.0], '', timeout=3.0, quiet=True)
            t_end = time.monotonic() + drop_settle_s
            while time.monotonic() < t_end and not self.stopped:
                time.sleep(min(0.1, max(0.01, t_end - time.monotonic())))
            if self.stopped:
                return False

        self.set_servo(angle, 'drop beacon', servo_id)
        # 舵机开仓瞬间用实测位姿反算投球口真实落球坐标 (odom xy)，供 reacquire_ball 精准复访
        drop_pose = self._robot_pose
        if drop_pose is not None and len(drop_pose) >= 6:
            rx, ry, ryaw_deg = float(drop_pose[0]), float(drop_pose[1]), float(drop_pose[5])
        else:
            rx, ry, ryaw_deg = float(self._cmd_x), float(self._cmd_y), float(self._cmd_yaw)
        ryaw_rad = math.radians(ryaw_deg)
        ball_x = rx - drop_offset_x * math.cos(ryaw_rad) + drop_offset_y * math.sin(ryaw_rad)
        ball_y = ry - drop_offset_x * math.sin(ryaw_rad) - drop_offset_y * math.cos(ryaw_rad)
        self.get_logger().info(
            f'🔫 Beacon servo command sent (post_open_wait={post_open_wait_s:.1f}s, '
            f'reset_delay={reset_delay:.1f}s) | ball_odom=({ball_x:.3f}, {ball_y:.3f})'
        )

        total_wait = max(reset_delay, post_open_wait_s)
        if total_wait > 0.0:
            self._send_action_goal(
                BasicMotion.Goal.STAY, [0.0, 0.0, 0.0, 0.0], '', timeout=3.0, quiet=True)
            t0 = time.monotonic()
            servo_reset_done = reset_delay <= 0.0
            while not self.stopped:
                elapsed = time.monotonic() - t0
                if not servo_reset_done and elapsed >= reset_delay:
                    self.set_servo(reset_angle, 'reset dropper servo', servo_id)
                    servo_reset_done = True
                if elapsed >= total_wait:
                    break
                next_event = total_wait if servo_reset_done else min(reset_delay, total_wait)
                time.sleep(min(0.1, max(0.01, next_event - elapsed)))
            if not servo_reset_done and not self.stopped:
                self.set_servo(reset_angle, 'reset dropper servo', servo_id)
        drop_xy = getattr(self, '_last_align_target_xy', None)
        if drop_xy is None:
            # 退回开仓瞬间实测位姿，避免沿用超时螺旋残留的 _cmd_x/_cmd_y（如 001657 写出墙外 -12.69）
            drop_xy = (rx, ry)
        drop_color = (
            'blue' if actual_drop_cid == 0
            else ('red' if actual_drop_cid == 4 else f'cid_{actual_drop_cid}')
        )
        self.update_mission_state(
            dropped_ball_odom=[round(ball_x, 3), round(ball_y, 3)],
            dropped_drum_odom=[round(float(drop_xy[0]), 3), round(float(drop_xy[1]), 3)],
            dropped_drum_color=drop_color,
        )
        return True

    def _task_take_water_sample(self, p: dict) -> bool:
        angle = float(p.get('angle_rad', self.ANGLE_SAMPLE_WATER))
        self.set_servo(angle, 'take water sample', p.get('servo_id', 2))
        self.get_logger().info('💧 Sampler servo command sent')
        return True

    def _task_get_sample(self, p: dict) -> bool:
        """取水 — 发 pushrod 推杆收聚（speed<0）。独立任务，按需调用。"""
        speed = float(p.get('pushrod_speed', -1.0))
        duration_ms = int(p.get('pushrod_duration_ms', 20000))
        self._send_pushrod(speed, duration_ms, 'get water sample')
        self.get_logger().info('💧 WATER SAMPLE TAKEN!')
        return True

    def _task_release_sampler(self, p: dict) -> bool:
        """转向 → 对齐 START 标记 → 上浮靠岸 → pushrod 释放取水器。"""
        align_yaw = float(p.get('align_yaw', 180.0))
        start_cid = int(p.get('start_class_id', 6))   # 实机模型: start=6
        approach_z = float(p.get('approach_z', -0.3))
        approach_x = float(p.get('approach_x', -0.3))
        approach_timeout = float(p.get('approach_timeout', 25.0))
        release_speed = float(p.get('release_pushrod_speed', 1.0))
        release_duration_ms = int(p.get('release_pushrod_duration_ms', 20000))

        self.get_logger().info(
            f'🧭 release_sampler: turning to rz={align_yaw:.1f}°')
        self._send_action_goal(
            BasicMotion.Goal.WMOVE,
            [self._cmd_x, self._cmd_y, self._cmd_z, align_yaw],
            'rz', timeout=15.0)
        self._cmd_yaw = align_yaw

        self.get_logger().info(
            f'🎯 release_sampler: aligning to START marker (class={start_cid})')
        self._align_to_class(start_cid, 'START marker')

        # 上浮靠岸 — 机体系相对位移（定位漂移时绝对坐标不可靠）
        self.get_logger().info(
            f'🌊🏖️  release_sampler: bmove surfacing z={approach_z}')
        self._send_action_goal(
            BasicMotion.Goal.BMOVE,
            [0.0, 0.0, approach_z, 0.0],
            'z', timeout=approach_timeout)
        self._cmd_z += approach_z


        self._send_pushrod(release_speed, release_duration_ms, 'release water sampler')

        self.get_logger().info(
            f'🏝️  release_sampler: bmove to shore x={approach_x}')
        self._send_action_goal(
            BasicMotion.Goal.BMOVE,
            [approach_x, 0.0, 0.0, 0.0],
            'x', timeout=approach_timeout)
        self._cmd_x, self._cmd_y, _, _ = _apply_body_delta(
            self._cmd_x, self._cmd_y, self._cmd_z, self._cmd_yaw,
            approach_x, 0.0, 0.0, 0.0)

        # 释放取水器 — pushrod 推杆伸出（speed>0）
        self.get_logger().info('🗑️  WATER SAMPLER RELEASED!')
        return True

    # ========================================================================
    # Service handlers
    # ========================================================================

    def _run_task_cb(self, request, response):
        if request.start:
            if self.running:
                self.get_logger().warn(
                    'Service /task/run rejected: task list already running')
                response.success = False
                response.message = 'Task list already running; call /task/stop first'
                return response

            path = request.task_name
            if not os.path.isabs(path):
                default = os.path.join(
                    get_package_share_directory('uv_task'), 'config', 'tasks.json'
                )
                if os.path.exists(default):
                    path = default

            self.get_logger().info(f'Service /task/run: start tasks from {path}')
            self.tasks = self.load_tasks(path)
            if self.tasks:
                thread = threading.Thread(target=self.run_task_list, daemon=True)
                thread.start()
                response.success = True
                response.message = f'Started {len(self.tasks)} tasks'
            else:
                response.success = False
                response.message = 'No tasks loaded'
        else:
            self.get_logger().info('Service /task/run: stop requested')
            self.stopped = True
            response.success = True
            response.message = 'Stopped'
        return response

    def _stop_task_cb(self, request, response):
        self.get_logger().warn('Service /task/stop: emergency stop')
        # 先抓句柄再置 stopped：`_send_action_goal` 一看到 stopped 就会往下走并把
        # `_active_goal_handle` 清空，先置位会让这里读到 None 而漏掉取消。
        handle = self._active_goal_handle
        self.stopped = True
        # 修 2026-10-12（B23）：原代码是 `self._action_client.async_cancel_goal(handle)`，
        # 而 rclpy Jazzy 的 `ActionClient` **根本没有这个方法**（也没有
        # `cancel_goal_async`）—— 取消只能在 goal handle 上做。原写法每次都抛
        # AttributeError，在这个服务回调里被 rclpy 记一条日志就吞了，于是
        # `/task/stop` 一直是"停列表但不停船"：`stopped=True` 让列表不再发新
        # 命令，可**当前那条 action goal 继续跑到底**。
        #
        # 这里只负责"当前已记录"的那条；若 goal 刚发出、句柄还没回来（R4 竞态），
        # `_send_action_goal` 会在拿到句柄后发现 `stopped` 并自行取消。
        self._cancel_goal(handle, '/task/stop')
        self._active_goal_handle = None
        response.success = True
        response.message = 'Tasks stopped'
        return response

    def _exec_task_cb(self, request, response):
        """Handle /task/exec: execute a single task (debug mode only)."""
        if not self._debug_mode:
            response.success = False
            response.message = 'ExecTask service only available in debug mode'
            self.get_logger().warn('/task/exec called but debug_mode is off')
            return response

        if self._debug_executing:
            response.success = False
            response.message = (
                f'Task "{self._debug_task_name}" is already running. '
                'Wait for it or call /task/stop.'
            )
            self.get_logger().warn(f'Rejected concurrent /task/exec: {self._debug_task_name}')
            return response

        if self._action_executing:
            # `/task/execute` 正在阻塞执行：两者都写 running/stopped/_cmd_*，
            # 并发跑会让下一条命令从错误的起点出发。
            response.success = False
            response.message = (
                f'/task/execute action is running "{self._action_task_name}". '
                'Wait for it or cancel it.'
            )
            self.get_logger().warn(
                f'Rejected /task/exec while /task/execute is executing: '
                f'{self._action_task_name}')
            return response

        task_name = request.task_name
        params_json = request.params_json
        timeout = request.timeout

        # Validate task_name against task_map
        if task_name not in self.task_map:
            response.success = False
            valid = ', '.join(sorted(self.task_map.keys()))
            response.message = f'Unknown task: {task_name}. Valid: {valid}'
            return response

        # Parse params JSON
        try:
            params = json.loads(params_json) if params_json.strip() else {}
        except json.JSONDecodeError as e:
            response.success = False
            response.message = f'Invalid params JSON: {e}'
            return response

        # Store timeout for _send_action_goal override
        params['_timeout'] = timeout

        self.get_logger().info(
            f'DEBUG EXEC: {task_name} params={params} timeout={timeout:.0f}s'
        )

        # Execute in daemon thread (same pattern as run_task_list)
        thread = threading.Thread(
            target=self._debug_exec_single, args=(task_name, params),
            daemon=True
        )
        thread.start()

        response.success = True
        response.message = f'Executing task: {task_name}'
        return response

    def _debug_exec_single(self, name: str, params: dict):
        """Run a single task in debug mode (runs in daemon thread)."""
        self._debug_executing = True
        self._debug_task_name = name
        self.stopped = False
        self.running = True

        # Extract timeout override before calling execute
        timeout = params.pop('_timeout', -1.0)
        self._debug_timeout = float(timeout) if timeout > 0 else -1.0

        try:
            success = self._execute_task(name, params)
            if success:
                self.get_logger().info(f'DEBUG EXEC {name}: SUCCESS')
            else:
                self.get_logger().warn(f'DEBUG EXEC {name}: FAILED')
        except Exception as e:
            self.get_logger().error(f'DEBUG EXEC {name}: exception: {e}')
        finally:
            self._debug_executing = False
            self._debug_task_name = None
            self.running = False
            self._debug_timeout = -1.0

    # ========================================================================
    # Action handler: /task/execute (uv_msgs/ExecuteSkill)
    # ========================================================================
    #
    # 与 /task/exec 的区别：/task/exec 是"立即返回 + 成败只能看日志"的调试
    # 服务；/task/execute 是阻塞到任务结束、把 success/message/data_json 回传
    # 的 action —— Agent 需要知道每个技能到底成没成。两条路径共用
    # `_execute_task`/`task_map`，通过 `_action_executing`/`_debug_executing`
    # 互斥，避免并发写 `running`/`stopped`/`_cmd_*`。

    def _execute_busy_reason(self) -> str:
        """当前不能接受 /task/execute 的原因；空闲返回空串。"""
        if self._action_executing:
            return f'task action already executing ({self._action_task_name})'
        if self._debug_executing:
            return f'/task/exec is executing ({self._debug_task_name})'
        if self.running:
            return 'task list is running'
        return ''

    def _execute_goal_cb(self, goal_request):
        """goal_callback：忙碌 ⇒ REJECT；否则**提前占位**并 ACCEPT。"""
        with self._execute_lock:
            reason = self._execute_busy_reason()
            if not reason:
                self._action_executing = True
                self._action_task_name = goal_request.skill_name
                self._execute_cancel_requested = False
        if reason:
            self.get_logger().warn(
                f'/task/execute 拒绝 "{goal_request.skill_name}": busy — {reason}')
            return GoalResponse.REJECT
        self.get_logger().info(
            f'/task/execute ACCEPT: skill="{goal_request.skill_name}" '
            f'timeout={goal_request.timeout:.1f}s')
        return GoalResponse.ACCEPT

    def _execute_cancel_cb(self, goal_handle):
        """cancel_callback：置 stopped 并取消当前 BasicMotion goal，然后 ACCEPT。"""
        self.get_logger().warn(
            f'/task/execute cancel 请求: "{goal_handle.request.skill_name}"')
        # 与 /task/stop 同一套（B23）：先抓句柄再置 stopped，否则
        # `_send_action_goal` 可能已经清空句柄，这里就漏掉取消。
        # 锁内只做标志位：cancel 可能比 execute_callback 先到，execute 起跑时
        # 必须能看见"已经取消了"，不能把 stopped 复位后再跑一整条任务。
        with self._execute_lock:
            handle = self._active_goal_handle
            self._execute_cancel_requested = True
            self.stopped = True
        self._cancel_goal(handle, '/task/execute cancel')
        return CancelResponse.ACCEPT

    def _publish_execute_feedback(self, goal_handle, progress: float,
                                  state: str, detail: dict = None) -> None:
        """发 /task/execute feedback；任何异常都只告警，绝不影响任务执行。"""
        try:
            feedback = ExecuteSkill.Feedback()
            feedback.progress = float(progress)
            feedback.state = str(state)
            feedback.detail_json = json.dumps(detail or {}, ensure_ascii=False)
            goal_handle.publish_feedback(feedback)
        except Exception as exc:       # 客户端提前断开等
            self.get_logger().warn(f'/task/execute feedback 发送失败: {exc}')

    @staticmethod
    def _pop_timeout_override(params: dict) -> float:
        """取出并移除 params 里的任务级 ``timeout_s`` 覆盖；非法/<=0 返回 -1。

        放在 params 里是为了让 JSON 任务清单也能表达超时（Agent 用
        ``/task/execute`` 时通常是 ``goal.timeout`` 优先，spec §3）。取出来就
        **移除**，避免 task handler 把它当成自己的参数读到。
        """
        value = params.pop('timeout_s', -1.0)
        try:
            value = float(value)
        except (TypeError, ValueError):
            return -1.0
        return value if value > 0 else -1.0

    def _execute_skill_cb(self, goal_handle):
        """execute_callback：**阻塞**执行一个 task_map 任务并回传结果。

        本回调在 MultiThreadedExecutor 下独占一条执行器线程（见 ``main``），
        订阅/服务/定时器由其它线程继续处理，所以 ``_send_action_goal`` 里
        轮询 BasicMotion future 的循环能正常推进。

        Result 语义（``docs/agent/mvp_interfaces.md`` §3）：

        * ``success/message=""``：任务 handler 返回 True；
        * ``message="failed:<原因>"``：handler 返回 False / 未知任务 / 参数 JSON
          非法 / 执行中抛异常；
        * ``message="cancelled"``：收到 cancel（cancel_callback 已置 stopped 并
          取消了当前 BasicMotion goal，handler 的轮询循环会退出）；
        * ``message="not_ready"``：执行前最新 PoseInfo 超时（>0.5 s），无法把
          ``_cmd_*`` 同步到真实位置，拒绝执行（避免相对任务从错误起点出发）。
        * ``data_json={"task":..., "elapsed_s":..., [\"reason\":...]}``。
        """
        request = goal_handle.request
        name = request.skill_name
        params_json = request.params_json
        goal_timeout = float(request.timeout)
        started = time.monotonic()
        data = {'task': name}
        result = ExecuteSkill.Result()

        def finish(success: bool, message: str,
                   terminal: str = 'abort') -> ExecuteSkill.Result:
            data['elapsed_s'] = round(time.monotonic() - started, 3)
            data['code'] = int(self._last_action_code)
            if self._last_action_final_pose:
                data['final_pose'] = list(self._last_action_final_pose)
            result.success = bool(success)
            result.message = message
            result.data_json = json.dumps(data, ensure_ascii=False)
            # 先发完成 feedback（goal 尚 active/canceling），再设终态
            self._publish_execute_feedback(
                goal_handle, 1.0 if success else 0.0,
                'idle' if success else 'holding', data)
            if terminal == 'succeed':
                goal_handle.succeed()
            elif terminal == 'canceled':
                goal_handle.canceled()
            else:
                goal_handle.abort()
            return result

        self._publish_execute_feedback(goal_handle, -1.0, 'acting', data)

        try:
            # 0) cancel 先于 execute 到达：不执行任何动作，直接回 cancelled
            if goal_handle.is_cancel_requested or self._execute_cancel_requested:
                data['reason'] = 'cancelled before start'
                return finish(False, 'cancelled', terminal='canceled')

            # 1) 任务名校验（未知名字是调用方错误，不该跑任何动作）
            if name not in self.task_map:
                data['reason'] = 'unknown task'
                self.get_logger().warn(
                    f'/task/execute: 未知任务 "{name}"，拒绝执行')
                return finish(False, f'failed:unknown task "{name}"')
            if name in AGENT_DENIED_TASKS:
                data['reason'] = 'task denied on /task/execute'
                self.get_logger().warn(
                    f'/task/execute: 任务 "{name}" 不在 Agent 允许集合，拒绝执行')
                return finish(
                    False, f'rejected: task "{name}" is not allowed on '
                           f'/task/execute')

            # 2) params JSON
            try:
                params = json.loads(params_json) if params_json.strip() else {}
            except json.JSONDecodeError as exc:
                data['reason'] = f'invalid params JSON: {exc}'
                return finish(False, f'failed:invalid params JSON: {exc}')
            if not isinstance(params, dict):
                data['reason'] = 'params_json must be a JSON object'
                return finish(
                    False, 'failed:params_json must be a JSON object')

            # 3) timeout 覆盖：goal.timeout 优先，params.timeout_s 次之。
            # 不论用哪个都先把 `timeout_s` 从 params 里取走，免得 handler
            # 把它当成自己的参数。
            params_timeout = self._pop_timeout_override(params)
            override = goal_timeout if goal_timeout > 0 else params_timeout

            # 4) 状态同步：用最新 PoseInfo 覆盖 _cmd_*；位姿不新鲜就不开船
            if not self._sync_cmd_from_pose():
                data['reason'] = 'stale pose (PoseInfo > 0.5 s)'
                self.get_logger().warn(
                    f'/task/execute "{name}": not_ready — 没有新鲜 PoseInfo')
                return finish(False, 'not_ready')

            # 5) 阻塞执行（与 /task/exec 相同语义，只是结果会回传）
            # 起跑前在锁内复查 cancel/退出：这两件事都可能刚好发生在
            # "goal 被接受"与"execute 真正开始"之间，若盲目把 stopped 复位，
            # 已经取消的任务还会把船开出去。
            with self._execute_lock:
                abort_run = (self._execute_cancel_requested
                             or self._shutdown_requested)
                if not abort_run:
                    self.stopped = False
                    self.running = True
                    self._action_task_name = name
            if abort_run:
                data['reason'] = ('cancelled before start'
                                  if self._execute_cancel_requested
                                  else 'shutting down')
                return finish(False, 'cancelled', terminal='canceled')

            self._task_timeout_override = override
            self._task_hold_on_timeout = True
            self._last_action_code = 0
            self._last_action_final_pose = []
            try:
                success = self._execute_task(name, params)
            except Exception as exc:
                self.get_logger().error(
                    f'/task/execute "{name}" 执行异常: {exc}')
                data['reason'] = f'exception: {exc}'
                return finish(False, f'failed:{type(exc).__name__}: {exc}')

            # 6) 终态：取消优先于"成功"（cancel 可能在 handler 返回后才到）
            if self._execute_cancel_requested or goal_handle.is_cancel_requested:
                data['reason'] = 'cancelled'
                return finish(False, 'cancelled', terminal='canceled')
            if success:
                self.get_logger().info(f'/task/execute "{name}": SUCCESS')
                return finish(True, '', terminal='succeed')
            self.get_logger().warn(f'/task/execute "{name}": FAILED')
            message = str(data.get('reason') or 'task returned failure')
            if not message.startswith('failed:'):
                message = f'failed:{message}'
            return finish(False, message)
        finally:
            # 无论走哪条路径（含提前 return / 异常）都要归还 busy 占位
            self._task_timeout_override = -1.0
            self._task_hold_on_timeout = False
            self.running = False
            with self._execute_lock:
                self._action_executing = False
                self._action_task_name = None

    def request_shutdown(self, timeout: float = 3.0) -> None:
        """退出收尾：停下列表，并**取消正在执行的 action goal**。

        Same signal path as ``basic_motion`` (own SIGINT/SIGTERM handler, cleanup
        in ``finally``), but it deliberately does **not** publish a thrust-zero:

        ``/zit6/cmd/setpoint`` has exactly one writer -- ``basic_motion`` -- and
        adding a second one here is precisely the class of bug this repo has
        already paid for twice (B19: ``/zit6/state/vel`` with two writers;
        P7/2026-10-12: two action goals writing the setpoint topic).  On Ctrl+C
        ``basic_motion`` runs its own ``request_shutdown`` + ``emergency_stop``,
        which first cancels the goal (the AUV brakes to a position hold) and then
        zeroes thrust.  task_runner's job is only to stop asking for motion.

        Cancelling matters even though ``ros2 launch`` kills both processes
        together: during debugging task_runner is often restarted **alone**, and
        without this the AUV would keep driving to its last target.
        """
        # 先抓句柄再置 stopped：`_send_action_goal` 一看到 stopped 就会往下走并
        # 清空 `_active_goal_handle`，先置位会让这里读到 None 而漏掉取消。
        goal_handle = self._active_goal_handle
        self._shutdown_requested = True
        self.stopped = True

        # 退出把灯关掉（规范 §6.3）—— 与 basic_motion 退出时发推力归零同理：
        # 别把灯留在亮着。放在两个早退分支**之前**，保证每条路径都会关灯。
        self.set_indicator(INDICATOR_OFF)
        self.pub_light.publish(UInt8(data=self.LIGHT_OFF))

        if goal_handle is None:
            self.get_logger().info('退出收尾: 没有正在执行的 action goal')
            return

        self.get_logger().info('退出收尾: 取消正在执行的 action goal')
        if not self._cancel_goal(goal_handle, '节点退出'):
            return

        # 等它真的结束（basic_motion 收到 cancel 后会先原地保持再返回）。
        # `_send_action_goal` 拿到结果后会清空 `_active_goal_handle`，即"跑完了"。
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            if self._active_goal_handle is not goal_handle:
                self.get_logger().info(
                    f'退出收尾: goal 已结束（{time.monotonic() - t0:.2f}s）')
                return
            time.sleep(0.05)
        self.get_logger().warning(
            f'退出收尾: {timeout:.1f}s 内 goal 未确认结束，仍继续退出')

    # ========================================================================
    # Status publishing
    # ========================================================================

    def _publish_status(self):
        msg = TaskStatus()

        if self._action_executing:
            # /task/execute 单任务执行中（新路径；不影响旧的 /task/exec 显示）
            msg.status = TaskStatus.STATUS_RUNNING
            msg.current_task_name = self._action_task_name or ''
            msg.total_tasks = 1
            msg.current_task_index = 0
            msg.error_message = '[TASK ACTION]'
        elif self._debug_executing or (self._debug_mode and self.running):
            # Debug mode: single task executing
            msg.status = TaskStatus.STATUS_RUNNING
            msg.current_task_name = self._debug_task_name or 'unknown'
            msg.total_tasks = 1
            msg.current_task_index = 0
            msg.error_message = '[DEBUG MODE]'
        elif self.running:
            # Normal mode: task list executing
            msg.status = TaskStatus.STATUS_RUNNING
            msg.current_task_index = self.current_index
            msg.total_tasks = len(self.tasks)
            if self.current_index < len(self.tasks):
                msg.current_task_name = self.tasks[self.current_index].get('name', '')
            msg.error_message = ''
        elif self.stopped:
            msg.status = TaskStatus.STATUS_PAUSED
        else:
            msg.status = TaskStatus.STATUS_IDLE
            if self._debug_mode:
                msg.error_message = '[DEBUG MODE: idle, waiting for /task/exec]'

        self.pub_status.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = TaskRunnerNode()

    # ── 执行器 ─────────────────────────────────────────────────────────────
    # 必须用 MultiThreadedExecutor：`/task/execute` 的 execute_callback 是
    # **阻塞**的（内部要轮询 BasicMotion future 直到任务结束），而默认的单线程
    # 执行器只有一条线程 —— 它会一边阻塞在 action 回调里、一边再也处理不了
    # 订阅/setpoint 响应，future 永远不完成，任务直接卡死。多线程下 action
    # 回调只占一条线程，订阅/服务/定时器在其它线程继续跑。
    # 4 条线程：action execute + 订阅/服务 + 定时器 + 余量。
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    # ── 信号处理（与 basic_motion 同一套做法）──────────────────────────────
    # `rclpy.init()` 默认装的 SIGINT 处理器会在 `spin()` 返回**之前**就 shutdown
    # 上下文，于是 `finally` 里的收尾（要发 DDS 取消请求）没法工作。撤掉它换成
    # 只抛 KeyboardInterrupt 的版本，shutdown 留给 finally。
    try:
        rclpy.signals.uninstall_signal_handlers()
    except Exception as exc:
        node.get_logger().warning(f'无法撤销 rclpy 信号处理器: {exc}')

    interrupt_count = [0]

    def _on_signal(signum, _frame):
        interrupt_count[0] += 1
        if interrupt_count[0] > 1:
            # 第二次信号：用户不耐烦了。恢复默认处置硬退出，否则收尾卡住时
            # 连 Ctrl+C 都杀不掉。
            node.get_logger().warning('再次收到中断信号，强制退出')
            signal.signal(signum, signal.SIG_DFL)
            os.kill(os.getpid(), signum)
            return
        raise KeyboardInterrupt

    for _sig in (signal.SIGINT, signal.SIGTERM):
        try:
            signal.signal(_sig, _on_signal)
        except ValueError:
            pass          # 不在主线程时装不上，忽略（正常启动不会走到这里）

    if not node._debug_mode:
        # Normal mode: load the default list and start immediately.
        # `load_tasks` validates as well as parses: a typo'd task name or a
        # malformed file is caught here, before anything moves, instead of
        # silently skipping a step mid-run.
        default_path = os.path.join(
            get_package_share_directory('uv_task'), 'config', 'tasks.json'
        )
        if os.path.exists(default_path):
            node.tasks = node.load_tasks(default_path)
            if node.tasks:
                thread = threading.Thread(target=node.run_task_list, daemon=True)
                thread.start()
                node.get_logger().info(f'Auto-started task list ({len(node.tasks)} tasks)')
            else:
                node.get_logger().error(
                    'Task list 未启动（加载/校验失败，原因见上）。'
                    '修好后用 /task/run 重新启动。')
    else:
        node.get_logger().info(
            'Debug mode active: auto-start skipped. '
            'Use /task/exec service to run single tasks.'
        )

    try:
        executor.spin()
    except KeyboardInterrupt:
        node.get_logger().info('收到中断信号，开始收尾')
    except Exception:
        node.get_logger().error(f'executor.spin() 异常:\n{traceback.format_exc()}')
    finally:
        # 顺序与 basic_motion 一致：先让正在执行的命令让位（否则
        # executor.shutdown() 要等任务 handler 跑完），再关执行器。
        node.request_shutdown()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
