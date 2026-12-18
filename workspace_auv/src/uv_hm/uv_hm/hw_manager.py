"""Hardware manager node: heartbeat, state monitoring.

Responsibilities:
- 10Hz heartbeat on /zit6/cmd/agxhbt to keep MCU armed
- Subscribe to /zit6/state/status, /zit6/state/zithbt, /zit6/state/thr
- Parse and log MCU state in human-readable format
- Watchdog: heartbeat timeout (7s), battery low, error flags, thrust sat
- INS startup sequence tracking
- Motion-death watchdog: stop sending the MCU heartbeat when
  ``/basic_motion/heartbeat`` is stale (``motion_heartbeat_timeout``), so the
  real MCU disarms 1 s later (``SafetyMonitor::check``).  This is the
  ``basic_motion → hw_manager → MCU`` half of the safety chain; the agent
  supervisor is the other (it calls ``/basic_motion/hold``/``estop``).
"""

import threading
import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, UInt32, UInt8, String
from uv_msgs.msg import TaskStatus
from uv_hm.indicator import Indicator

from zit6_interfaces.msg import ZitStatus, ZitOdom


# ── INS state → human-readable name ─────────────────────────────
_INS_NAMES = {
    0: '待机',
    1: '粗对准',
    2: '精对准',
    3: 'SINS/GPS/DVL',
    4: 'SINS/DVL',
    5: 'MRU',
}

# ── Control level → human-readable name ─────────────────────────
_CTRL_NAMES = {
    0: 'NONE',
    1: 'POS',
    2: 'VEL',
    3: 'FORCE',
}

# ── Error flag bit definitions (matching ZitStatus constants) ───
_ERROR_BITS = [
    (1 << 0, 'FORCE_STOP'),
    (1 << 1, 'SENSOR_FAIL'),
    (1 << 2, 'VOLTAGE_LOW'),
    (1 << 3, 'COMM_TIMEOUT'),
]

#: Seconds of *continuous* fresh ``/basic_motion/heartbeat`` before the MCU
#: heartbeat is allowed to resume after a suppression.  A flapping
#: basic_motion must not keep re-arming the MCU right after it disarmed.
MOTION_HEARTBEAT_RESUME_GRACE = 2.0


class HwManagerNode(Node):
    """Hardware manager: heartbeat keeper + state monitor."""

    # ── Startup phase enum ───────────────────────────────────────
    PHASE_INIT = 'INIT'
    PHASE_WAITING_INS = 'WAITING_INS'
    PHASE_INS_READY = 'INS_READY'
    PHASE_ARMED = 'ARMED'
    PHASE_RUNNING = 'RUNNING'
    PHASE_DEGRADED = 'DEGRADED'

    def __init__(self):
        super().__init__('hw_manager')

        # ── Parameters ───────────────────────────────────────────
        self.declare_parameter('heartbeat_rate', 8.0)
        self.declare_parameter('watchdog_timeout', 7.0)
        self.declare_parameter('arm_mode', 1)  # 1=normal, 3=force
        self.declare_parameter('battery_low_threshold', 14.0)
        self.declare_parameter('cycle_time_warn_threshold', 100.0)
        #: Stop the MCU heartbeat when ``/basic_motion/heartbeat`` is older than
        #: this [s]; <=0 disables the watchdog (keeps the old behaviour of
        #: always sending, useful when basic_motion predates the heartbeat).
        self.declare_parameter('motion_heartbeat_timeout', 1.0)
        self.declare_parameter('indicator_enabled',True)

        # ── Internal state ───────────────────────────────────────
        self._status_lock = threading.Lock()
        self._mcu_status = ZitStatus()
        self._last_mcu_hb_seq = 0
        self._last_mcu_hb_time = self.get_clock().now()
        self._last_status_time = self.get_clock().now()
        self._last_thr_time = self.get_clock().now()
        self._last_thr_forces = [0.0] * 6
        self._startup_phase = self.PHASE_INIT
        self._prev_armed = False
        self._confirmed_origin = self._mcu_origin = 0
        self._confirmed_at = 0.0
        self.create_subscription(UInt32, '/basic_motion/origin_generation',
                                 self._confirmed_cb, 10)
        self.create_subscription(ZitOdom, '/zit6/state/odom', self._odom_cb, 10)

        # ── Motion-death watchdog state (basic_motion heartbeat) ──
        self._last_motion_hb_time = None      # rclpy Time; None = never received
        self._motion_hb_suppressed = False    # currently withholding MCU heartbeat
        self._motion_hb_resume_at_ns = None   # grace deadline while recovering

        # ── Heartbeat publisher ──────────────────────────────────
        self._heartbeat_pub = self.create_publisher(
            UInt32, '/zit6/cmd/agxhbt', 10)
        hb_rate = self.get_parameter('heartbeat_rate').value
        self._hb_timer = self.create_timer(1.0 / hb_rate, self._heartbeat_cb)

        # ── MCU state subscriptions ──────────────────────────────
        self._status_sub = self.create_subscription(
            ZitStatus, '/zit6/state/status', self._status_cb, 10)
        self._mcu_hb_sub = self.create_subscription(
            UInt32, '/zit6/state/zithbt', self._mcu_hb_cb, 10)
        self._thr_sub = self.create_subscription(
            Float32MultiArray, '/zit6/state/thr', self._thr_cb, 10)

        # ── Motion-death watchdog input ──────────────────────────
        # ``basic_motion`` publishes this at 10 Hz from its executor; if that
        # node dies/stops spinning the heartbeat stops while the MCU keeps
        # executing the last setpoint.  Deliberately **not** the setpoint
        # topic: basic_motion only publishes setpoints on state changes, so
        # activity there is not a liveness signal.
        self._motion_hb_sub = self.create_subscription(
            UInt32, '/basic_motion/heartbeat', self._motion_hb_cb, 10)

        # ── Timers ───────────────────────────────────────────────
        self._summary_timer = self.create_timer(1.0, self._summary_cb)

        self._indicator=Indicator()
        self._indicator_mcu_at=None
        self._indicator_last_color=None;self._indicator_last_publish=0.
        self._light_pub=self.create_publisher(UInt8,'/zit6/cmd/light',10)
        self._indicator_status_pub=self.create_publisher(String,'/hw/indicator_status',10)
        self._indicator_status_at=0.
        self.create_subscription(String,'/agent/status',self._agent_indicator_cb,10)
        self.create_subscription(String,'/supervisor/status',self._supervisor_indicator_cb,10)
        self.create_subscription(UInt32,'/agent/heartbeat',lambda _:self._indicator.heartbeat(time.monotonic()),10)
        self.create_subscription(UInt8,'/indicator/task_light',self._legacy_light_cb,10)
        self.create_subscription(TaskStatus,'/task/status',self._indicator_task_cb,10)
        self.create_timer(.05,self._indicator_tick)
        self.get_logger().info('HW Manager started')
        self.get_logger().info(
            f'  heartbeat_rate={hb_rate} Hz, '
            f'arm_mode={self.get_parameter("arm_mode").value}')
        self.get_logger().info(
            f'  watchdog_timeout='
            f'{self.get_parameter("watchdog_timeout").value}s')
        motion_timeout = self.get_parameter('motion_heartbeat_timeout').value
        self.get_logger().info(
            f'  motion_heartbeat_timeout={motion_timeout}s '
            f'({"disabled" if motion_timeout <= 0 else "basic_motion heartbeat gates the MCU heartbeat"})')
        self._startup_phase = self.PHASE_WAITING_INS

    def _agent_indicator_cb(self,msg):
        try:self._indicator.agent_status(json.loads(msg.data),time.monotonic())
        except (ValueError,TypeError):pass

    def _supervisor_indicator_cb(self,msg):
        try:
            data=json.loads(msg.data)
            if type(data.get('failsafe')) is bool:
                self._indicator.supervisor_fault=str(data.get('reason','agent failsafe')) if data['failsafe'] else ''
        except (ValueError,TypeError,AttributeError):pass

    def _legacy_light_cb(self,msg):
        if msg.data in (0,1,2,3):self._indicator.legacy=int(msg.data)

    def _indicator_task_cb(self,msg):
        self._indicator.task_busy=msg.status in (TaskStatus.STATUS_RUNNING,TaskStatus.STATUS_PAUSED)

    def _indicator_tick(self):
        if not self.get_parameter('indicator_enabled').value:return
        now=time.monotonic();fault=''
        with self._status_lock:
            s=self._mcu_status
            if self._indicator_mcu_at is not None:
                if now-self._indicator_mcu_at>float(self.get_parameter('watchdog_timeout').value):fault='MCU status lost'
                elif s.error_flags:fault=f'MCU error 0x{s.error_flags:X}'
                elif 0<s.battery_voltage<float(self.get_parameter('battery_low_threshold').value):fault='battery low'
            if self._motion_hb_suppressed:fault='basic_motion heartbeat lost'
        state=self._indicator.tick(now,fault)
        if state['color']!=self._indicator_last_color or now-self._indicator_last_publish>=1.:
            self._light_pub.publish(UInt8(data=state['color']))
            self._indicator_last_color=state['color'];self._indicator_last_publish=now
        if now-self._indicator_status_at>=.5:
            self._indicator_status_pub.publish(String(data=json.dumps(state)))
            self._indicator_status_at=now

    def destroy_node(self):
        if hasattr(self,'_light_pub') and self.get_parameter('indicator_enabled').value:
            self._light_pub.publish(UInt8(data=0))
        return super().destroy_node()

    # ── Heartbeat ────────────────────────────────────────────────

    def _confirmed_cb(self, msg):
        self._confirmed_origin = msg.data
        self._confirmed_at = time.monotonic()

    def _odom_cb(self, msg):
        self._mcu_origin = msg.origin_generation if msg.nav_valid and msg.origin_initialized else 0

    def _heartbeat_cb(self):
        """8 Hz: send heartbeat to MCU, unless basic_motion's is stale."""
        if not self._motion_heartbeat_allows_publish(self.get_clock().now()):
            return
        msg = UInt32()
        arm_mode = self.get_parameter('arm_mode').value
        # Normal ARM is permitted only on the generation confirmed by START.
        if arm_mode == 1 and (not self._mcu_origin or self._mcu_origin != self._confirmed_origin
                              or time.monotonic() - self._confirmed_at > 1.0):
            return
        msg.data = arm_mode
        self._heartbeat_pub.publish(msg)

    def _motion_hb_cb(self, msg: UInt32):
        """Record a ``/basic_motion/heartbeat`` (10 Hz liveness of basic_motion)."""
        self._last_motion_hb_time = self.get_clock().now()

    def _motion_heartbeat_allows_publish(self, now) -> bool:
        """Motion-death watchdog: may the MCU heartbeat be sent right now?

        Rules (``docs/agent/mvp_interfaces.md`` §4):

        * timeout <=0, or no ``/basic_motion/heartbeat`` ever received ⇒ allow
          (old behaviour; an older basic_motion without the heartbeat must not
          stop the MCU from arming).
        * currently armed + heartbeat stale ⇒ **suppress** and log **once**;
          the real MCU disarms after its own 1 s timeout.
        * after a suppression: resume only once heartbeats have been fresh for
          ``MOTION_HEARTBEAT_RESUME_GRACE`` seconds, then log a WARN.
        """
        timeout = float(self.get_parameter('motion_heartbeat_timeout').value)
        last = self._last_motion_hb_time
        if timeout <= 0.0 or last is None:
            return True

        age = (now - last).nanoseconds * 1e-9

        if not self._motion_hb_suppressed:
            with self._status_lock:
                armed = self._mcu_status.is_armed
            if armed and age > timeout:
                self._motion_hb_suppressed = True
                self._motion_hb_resume_at_ns = None
                self.get_logger().error(
                    f'/basic_motion/heartbeat lost ({age:.2f}s > {timeout:.2f}s): '
                    'stopping /zit6/cmd/agxhbt — MCU will disarm in ~1 s '
                    '(thrust 0). Restart basic_motion to recover.')
                return False
            return True

        # Suppressed: wait for a fresh heartbeat, then a 2 s continuous grace.
        if age > timeout:
            self._motion_hb_resume_at_ns = None    # still dead / flapping
            return False
        if self._motion_hb_resume_at_ns is None:
            self._motion_hb_resume_at_ns = (
                now.nanoseconds + int(MOTION_HEARTBEAT_RESUME_GRACE * 1e9))
            return False
        if now.nanoseconds < self._motion_hb_resume_at_ns:
            return False
        self._motion_hb_suppressed = False
        self._motion_hb_resume_at_ns = None
        self.get_logger().warn(
            '/basic_motion/heartbeat restored for '
            f'{MOTION_HEARTBEAT_RESUME_GRACE:g}s: resuming /zit6/cmd/agxhbt '
            '(MCU may re-arm)')
        return True

    # ── State callbacks ──────────────────────────────────────────

    def _status_cb(self, msg: ZitStatus):
        """Receive ZitStatus from MCU (10Hz). Run startup state machine."""
        with self._status_lock:
            old_phase = self._startup_phase
            self._mcu_status = msg
            self._indicator_mcu_at=time.monotonic()
            self._last_status_time = self.get_clock().now()

            # Detect unexpected disarm
            if self._prev_armed and not msg.is_armed:
                self.get_logger().error(
                    'MCU unexpectedly DISARMED! '
                    f'(was armed, now locked, error_flags=0x{msg.error_flags:08X})')
            self._prev_armed = msg.is_armed

            # ── Startup state machine ──
            if self._startup_phase == self.PHASE_WAITING_INS:
                if msg.navigation_ready:
                    self._startup_phase = self.PHASE_INS_READY
                    ins_name = _INS_NAMES.get(msg.ins_state, f'?({msg.ins_state})')
                    self.get_logger().info(
                        f'INS navigation ready! state={ins_name}')
            elif self._startup_phase == self.PHASE_INS_READY:
                if msg.is_armed:
                    self._startup_phase = self.PHASE_ARMED
                    self.get_logger().info(
                        f'MCU ARMED! arm_mode={msg.arm_mode}')
            elif self._startup_phase == self.PHASE_ARMED:
                if msg.control_level > 0:
                    self._startup_phase = self.PHASE_RUNNING
                    ctrl_name = _CTRL_NAMES.get(msg.control_level,
                                                f'?({msg.control_level})')
                    self.get_logger().info(
                        f'MCU RUNNING: control_level={ctrl_name}')

    def _mcu_hb_cb(self, msg: UInt32):
        """Receive MCU heartbeat sequence number (1Hz)."""
        with self._status_lock:
            old_seq = self._last_mcu_hb_seq
            self._last_mcu_hb_seq = msg.data
            self._last_mcu_hb_time = self.get_clock().now()

        if old_seq != 0 and msg.data == old_seq:
            # Sequence stalled — MCU may be hung
            self.get_logger().warn(
                f'MCU heartbeat seq stalled at {msg.data}',
                throttle_duration_sec=10.0)

    def _thr_cb(self, msg: Float32MultiArray):
        """Monitor thruster forces (30Hz). Warn on saturation."""
        if len(msg.data) >= 6:
            self._last_thr_forces = list(msg.data[:6])
            self._last_thr_time = self.get_clock().now()
            max_thrust = max(abs(v) for v in msg.data[:6])
            if max_thrust > 0.95:
                t_str = ', '.join(f'{t:.2f}' for t in msg.data[:6])
                self.get_logger().warn(
                    f'Thruster saturation: max={max_thrust:.3f} '
                    f'thrusts=[{t_str}]',
                    throttle_duration_sec=5.0)

    # ── Periodic timers ──────────────────────────────────────────

    def _summary_cb(self):
        """1Hz: unified status summary + watchdog checks."""
        now = self.get_clock().now()
        timeout = self.get_parameter('watchdog_timeout').value

        with self._status_lock:
            s = self._mcu_status
            hb_seq = self._last_mcu_hb_seq
            last_hb = self._last_mcu_hb_time
            last_status = self._last_status_time
            thr_forces = list(self._last_thr_forces)

        # ── Watchdog checks (inline, event-driven) ────────────
        hb_elapsed = (now - last_hb).nanoseconds / 1e9
        status_elapsed = (now - last_status).nanoseconds / 1e9

        if hb_elapsed > timeout:
            self.get_logger().error(
                f'MCU heartbeat lost: {hb_elapsed:.0f}s (timeout={timeout}s)',
                throttle_duration_sec=5.0)
            self._startup_phase = self.PHASE_DEGRADED

        if status_elapsed > timeout:
            self.get_logger().error(
                f'MCU status lost: {status_elapsed:.0f}s',
                throttle_duration_sec=5.0)

        # ── Battery warning ───────────────────────────────────
        low_thresh = self.get_parameter('battery_low_threshold').value
        if 0.1 < s.battery_voltage < low_thresh:
            self.get_logger().warn(
                f'Battery low: {s.battery_voltage:.1f}V < {low_thresh}V',
                throttle_duration_sec=30.0)

        # ── Error flags ────────────────────────────────────────
        if s.error_flags != 0:
            err_names = [name for mask, name in _ERROR_BITS if s.error_flags & mask]
            self.get_logger().error(
                f'MCU errors: 0x{s.error_flags:08X} → {", ".join(err_names)}',
                throttle_duration_sec=5.0)

        # ── Build one-line summary ─────────────────────────────
        armed = '●' if s.is_armed else '○'
        nav_ok = '✓' if s.navigation_ready else '✗'
        ins = _INS_NAMES.get(s.ins_state, f'?{s.ins_state}')
        ctrl = _CTRL_NAMES.get(s.control_level, f'?{s.control_level}')
        phase = self._startup_phase

        # Forces: only show non-zero
        force_parts = []
        labels = ['Fx', 'Fy', 'Fz', 'Mx', 'My', 'Mz']
        for i, f in enumerate(thr_forces[:6]):
            if abs(f) > 0.01:
                force_parts.append(f'{labels[i]}={f:+.1f}')
        forces = ' '.join(force_parts) if force_parts else 'idle'

        self.get_logger().info(
            f'ARM:{armed} {phase:12s} | '
            f'INS:{ins:14s} NAV:{nav_ok} | '
            f'CTRL:{ctrl:4s} | '
            f'BAT:{s.battery_voltage:4.1f}V | '
            f'CYC:{s.cycle_time_ms:5.1f}ms | '
            f'SEQ:{hb_seq:4d} | '
            f'{forces}')


def main(args=None):
    rclpy.init(args=args)
    node = HwManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('HW Manager shutting down (KeyboardInterrupt)')
    except Exception as e:
        node.get_logger().fatal(f'HW Manager crashed: {e}')
        import traceback
        traceback.print_exc()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
