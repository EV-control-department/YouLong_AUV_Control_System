"""The simulated ZIT6 MCU: setpoints in, forces out, status back.

SIL role (``hil_mode:=false``, the default and the acceptance path): owns the whole
MCU contract -- ``/zit6/cmd/*`` in, cascaded PID, thruster mixing,
``/auv/thrusters_cmd`` out, ``/zit6/state/{status,thr,zithbt}`` back, plus the
``/zit6/{get,update}_params`` services.  Input: ``/sim/sensor/{odom,imu}`` (the
filtered engine namespace, **not** ``/zit6/state/*`` -- reading its own output
would make the loop self-referential).

HIL role (``hil_mode:=true``): thruster relay only.  The real MCU computes PID and
mixing and publishes ``/zit6/state/thr``; this node subscribes that and mixes it for
Stonefish with the normalised scale (``MAX_THRUST_HIL``).  It deliberately creates
**no** ``/zit6/state/*`` publisher and **no** service, so invariant I2 (one publisher
per state topic) cannot be broken by starting both roles at once, and it loads no
gain file because it runs no PID.

The control maths and the setpoint state machine live in
:mod:`uv_sim.mcu_control` (ROS-free, replayable against
``test/data/thrust_golden.json``); this file is only the ROS glue.

SIL boots disarmed. Normal arm requires an initialized origin, navigation
and newly qualified heartbeats. The bridge launch enables the 1 s watchdog.
"""

from __future__ import annotations

import json
import math
import os
import time

from uv_sim.zit_odom import Navigation

from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64, Float64MultiArray, UInt8, UInt32, Float32MultiArray
from std_srvs.srv import SetBool

from zit6_interfaces.msg import ZitSetpoint, ZitStatus, ZitOdom, ZitServo, ZitServoState
from zit6_interfaces.srv import GetParams, UpdateParams, SetOrigin

from uv_sim import runner
from uv_sim.mcu_control import McuController
from uv_sim.mixer import MAX_THRUST_HIL, MAX_THRUST_SIL, mix_thruster_forces
from uv_sim.pid_config import load_pid_params, resolve_pid_config_path

HEARTBEAT_PERIOD_SECONDS = 0.1
CONTROL_PERIOD_SECONDS = 0.0167
TICK_CYCLE = 60             # LCM of the two gates below (pre-T5 gating kept)
STATUS_EVERY_N_TICKS = 6    # 10 Hz out of the 60 Hz tick
THRUST_EVERY_N_TICKS = 2    # 30 Hz

#: Real MCU firmware constant (``SafetyMonitor.hpp`` ``kArmedHeartbeatTimeoutMs``);
#: only the error message quotes it, the enforced value is the ROS parameter.
FIRMWARE_HEARTBEAT_TIMEOUT_SECONDS = 1.0


class McuSimNode(Node):
    def __init__(self, node_name: str = 'mcu_sim', **kwargs) -> None:
        super().__init__(node_name, **kwargs)

        self.declare_parameter('hil_mode', False)
        self.declare_parameter('pid_config_file', '')
        self.declare_parameter('heartbeat_timeout', 0.0)
        self.declare_parameter('cascade_4dof', True)
        self.declare_parameter('thruster_gain_jitter', 0.0)
        self.declare_parameter('noise_seed', 0)
        jitter = max(0.0, min(0.4, float(self.get_parameter('thruster_gain_jitter').value)))
        if jitter > 0.0:
            import random
            rng = random.Random(606000 + int(self.get_parameter('noise_seed').value))
            self._thruster_gains = [rng.uniform(1.0 - jitter, 1.0 + jitter) for _ in range(6)]
        else:
            self._thruster_gains = [1.0] * 6
        self._hil_mode = bool(self.get_parameter('hil_mode').value)
        self._pid_config_file = self.get_parameter('pid_config_file').value
        self._heartbeat_timeout = float(
            self.get_parameter('heartbeat_timeout').value)
        self._cascade_4dof = bool(self.get_parameter('cascade_4dof').value)

        self._controller = None
        self.thrust = [0.0] * 6
        self._max_thrust = MAX_THRUST_HIL if self._hil_mode else MAX_THRUST_SIL
        self._tick = 0
        #: Last ``/zit6/cmd/agxhbt`` receive time [s]; ``None`` = never received.
        self._last_agxhbt_time = None

        self.thruster_pub = self.create_publisher(
            Float64MultiArray, '/auv/thrusters_cmd', 10
        )
        self._thruster_sub_matched = False
        self._thruster_no_sub_since = None
        self._thruster_recreate_last = -1e9
        self._odom_sub_matched = False
        self._odom_no_sub_since = None
        self._odom_recreate_last = -1e9
        self._thruster_sub_check_last = -1e9

        if self._hil_mode:
            self._init_relay()
            self.get_logger().info(
                "mcu_sim started in HIL mode: relaying /zit6/state/thr to "
                "/auv/thrusters_cmd (PID, mixing and /zit6/state/* belong to the MCU)"
            )
        else:
            self._init_simulated_mcu()
            self.get_logger().info(
                "mcu_sim started (ZIT6 protocol, xunyun mixer, "
                f"max thrust {self._max_thrust:g})"
            )

    # ── HIL: thruster relay ─────────────────────────────────────────────────

    def _init_relay(self) -> None:
        self.create_subscription(
            Float32MultiArray, '/zit6/state/thr', self._thrust_cb, 10
        )

    def _thrust_cb(self, msg: Float32MultiArray) -> None:
        """Receive 6-DOF forces from the MCU, mix, publish to Stonefish."""
        if len(msg.data) == 6 and all(map(math.isfinite, msg.data)):
            self._publish_thrust_from_4dof(
                msg.data[0], msg.data[1], msg.data[2], msg.data[5]
            )

    # ── SIL: the whole simulated MCU ────────────────────────────────────────

    def _init_simulated_mcu(self) -> None:
        self._pid_config_path = resolve_pid_config_path(self._pid_config_file)
        self._pid_params = load_pid_params(self._pid_config_path, self.get_logger())
        self._controller = McuController(
            self._pid_params,
            start_time=self._now_seconds(),
            cascade_4dof=self._cascade_4dof,
        )

        self._controller.force_disarm()
        self._controller.arm_mode = 0
        self._nav = Navigation()
        self._arm_count = 0
        self._servo = ZitServoState()
        self._servo_pub = self.create_publisher(ZitServoState, '/zit6/state/servo', 10)
        self._dropper_servo_pub = self.create_publisher(Float64, '/auv/dropper_servo', 10)
        self._sauv_baffle_pub = self.create_publisher(Float64, '/sauv2026/joint/dropper_baffle', 10)
        self._sauv_pushrod_pub = self.create_publisher(Float64, '/sauv2026/joint/dropper_pushrod', 10)
        self._sauv_arm3_pub = self.create_publisher(Float64, '/sauv2026/joint/arm_link3', 10)
        self._sauv_arm2_pub = self.create_publisher(Float64, '/sauv2026/joint/arm_link2', 10)
        self._sauv_arm1_pub = self.create_publisher(Float64, '/sauv2026/joint/arm_link1', 10)
        self._arm_target_rad = 0.0
        self._arm_current_rad = 0.0
        self._arm3_actual_rad = None
        self._arm_max_rate_rad_s = 1.0
        self._magnet_enabled_once = False
        self._sauv_magnet_cli = self.create_client(SetBool, '/sauv2026/magnet/set_enabled')
        self.create_subscription(JointState, '/sauv2026/servos', self._sauv_servos_cb, 10)
        self.create_timer(1.0, self._ensure_sauv_magnet_on)
        self.create_timer(0.2, lambda: self._servo_pub.publish(self._servo))
        self._odom_pub = self.create_publisher(ZitOdom, '/zit6/state/odom', 10)
        self.create_service(SetOrigin, '/zit6/cmd/setorigin', self._set_origin)
        self.zit6_status_pub = self.create_publisher(ZitStatus, '/zit6/state/status', 10)
        self.zit6_thr_pub = self.create_publisher(Float32MultiArray, '/zit6/state/thr', 10)
        self.zit6_hbt_pub = self.create_publisher(UInt32, '/zit6/state/zithbt', 10)

        self.create_subscription(ZitSetpoint, '/zit6/cmd/setpoint', self._setpoint_cb, 10)
        self.create_subscription(ZitServo, '/zit6/cmd/servo', self._servo_cb, 10)
        self.create_subscription(UInt8, '/zit6/cmd/light', self._light_cb, 10)
        self.create_subscription(UInt32, '/zit6/cmd/agxhbt', self._agxhbt_cb, 10)
        self.create_subscription(UInt8, '/zit6/cmd/ins', self._ins_cb, 10)
        self.create_subscription(Odometry, '/sim/sensor/odom', self._odom_cb, 10)
        self.create_subscription(Imu, '/sim/sensor/imu', self._imu_cb, 10)

        self.create_service(GetParams, '/zit6/get_params', self._get_params_cb)
        self.create_service(UpdateParams, '/zit6/update_params', self._update_params_cb)

        self._realtime_factor = self._read_realtime_factor()
        self.create_timer(HEARTBEAT_PERIOD_SECONDS, self._publish_zithbt)
        self.create_timer(CONTROL_PERIOD_SECONDS / self._realtime_factor, self._tick_60hz)

        if abs(self._realtime_factor - 1.0) > 1e-3:
            self.get_logger().info(
                f"STONEFISH_REALTIME_FACTOR={self._realtime_factor:.2f}x: "
                f"scaling PID loop to {1.0 / (CONTROL_PERIOD_SECONDS / self._realtime_factor):.1f} Hz "
                f"wall-clock (effective {1.0 / CONTROL_PERIOD_SECONDS:.1f} Hz sim-time) and scaling dt"
            )

        self.get_logger().info(
            "PID gains loaded from "
            f"{self._pid_config_path or '<built-in defaults>'} "
            f"({len(self._controller.pids)} channels)"
        )
        if self._heartbeat_timeout > 0.0:
            self.get_logger().info(
                "MCU heartbeat watchdog ENABLED: /zit6/cmd/agxhbt older than "
                f"{self._heartbeat_timeout:g}s → force disarm "
                f"(real firmware uses {FIRMWARE_HEARTBEAT_TIMEOUT_SECONDS:g}s; "
                "normal ARM requires a confirmed origin)")

    @staticmethod
    def _read_realtime_factor() -> float:
        raw = os.environ.get('STONEFISH_REALTIME_FACTOR', '1.0').strip()
        try:
            rf = float(raw)
        except ValueError:
            return 1.0
        if 0.05 < rf <= 20.0:
            return rf
        return 1.0

    def _now_seconds(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    # ── setpoint / command inputs ───────────────────────────────────────────

    def _setpoint_cb(self, msg: ZitSetpoint) -> None:
        if not self._controller.armed:
            return
        values = (msg.x, msg.y, msg.z, msg.yaw)
        if not all(map(math.isfinite, values)):
            return
        # The internal SIL gains use 1000 units per full-scale channel.
        if (msg.control_key & 3) == 2:
            values = tuple(v * MAX_THRUST_SIL for v in values)
        immediate = self._controller.apply_setpoint(
            msg.control_key, msg.type_mask,
            *values,
            self._now_seconds(),
        )
        if immediate is not None:      # force mode emits output straight away
            self._publish_thrust_from_4dof(*immediate)

    def _sauv_servos_cb(self, msg: JointState) -> None:
        for name, pos in zip(msg.name, msg.position):
            if name.endswith('ArmLink3Joint'):
                self._arm3_actual_rad = float(pos)
                break

    def _ensure_sauv_magnet_on(self) -> None:
        if self._magnet_enabled_once:
            return
        cli = getattr(self, '_sauv_magnet_cli', None)
        if cli is None or not cli.service_is_ready():
            return
        req = SetBool.Request()
        req.data = True
        future = cli.call_async(req)
        future.add_done_callback(self._on_sauv_magnet_response)

    def _on_sauv_magnet_response(self, future) -> None:
        try:
            res = future.result()
            if res is not None and res.success:
                self._magnet_enabled_once = True
                self.get_logger().info('SAUV2026 permanent magnet enabled (SuctionCup ON)')
        except Exception:
            pass

    def _publish_arm_joints(self, arm3_target: float) -> None:
        arm3_pub = getattr(self, '_sauv_arm3_pub', None)
        arm2_pub = getattr(self, '_sauv_arm2_pub', None)
        arm1_pub = getattr(self, '_sauv_arm1_pub', None)
        if arm3_pub is None and arm2_pub is None and arm1_pub is None:
            return
        actual = getattr(self, '_arm3_actual_rad', None)
        arm_ref = actual if actual is not None else arm3_target
        arm_slave = 0.7 * arm_ref + 0.3 * arm3_target
        if arm3_pub is not None:
            arm3_pub.publish(Float64(data=arm3_target))
        if arm1_pub is not None:
            arm1_pub.publish(Float64(data=arm_slave))
        if arm2_pub is not None:
            arm2_pub.publish(Float64(data=-arm_slave))

    def _step_arm_linkage(self, dt: float) -> None:
        target = float(getattr(self, '_arm_target_rad', 0.0))
        cur = float(getattr(self, '_arm_current_rad', 0.0))
        max_step = max(0.05, float(getattr(self, '_arm_max_rate_rad_s', 1.0))) * max(0.0, dt)
        err = target - cur
        if abs(err) <= max_step:
            cur = target
        else:
            cur += math.copysign(max_step, err)
        self._arm_current_rad = cur
        self._publish_arm_joints(cur)

    def _servo_cb(self, msg: ZitServo) -> None:
        if msg.servo_id in (1, 2) and math.isfinite(msg.angle):
            setattr(self._servo, f'servo{msg.servo_id}_angle', msg.angle)
            angle = float(msg.angle)
            logger = self.get_logger() if hasattr(self, 'get_logger') else None
            if msg.servo_id == 1:
                pub = getattr(self, '_dropper_servo_pub', None)
                if pub is not None:
                    pub.publish(Float64(data=angle))
                baffle_pub = getattr(self, '_sauv_baffle_pub', None)
                if baffle_pub is not None:
                    baffle_rad = max(0.0, min(1.35, angle))
                    baffle_pub.publish(Float64(data=baffle_rad))
                pushrod_pub = getattr(self, '_sauv_pushrod_pub', None)
                if pushrod_pub is not None:
                    pushrod_pub.publish(Float64(data=0.035 if angle > 0.3 else 0.0))
                if logger is not None:
                    logger.info(
                        f'Dropper servo1 cmd: angle={angle:.3f}rad -> '
                        f'baffle={max(0.0, min(1.35, angle)):.3f}rad'
                    )
            elif msg.servo_id == 2:
                arm_rad = max(-1.60, min(0.10, angle))
                self._arm_target_rad = arm_rad
                if not hasattr(self, '_arm_current_rad'):
                    McuSimNode._publish_arm_joints(self, arm_rad)
                if logger is not None:
                    logger.info(
                        f'Arm servo2 cmd: angle={angle:.3f}rad -> '
                        f'clamped_arm3={arm_rad:.3f}rad'
                    )

    def _set_origin(self, request, response):
        result = self._nav.set_origin(self._controller, time.monotonic(), response)
        if result.success:
            self._arm_count = 0
            for pid in self._controller.pids.values():
                pid.reset()
            for target in (self._controller.target_pos, self._controller.target_vel):
                target.update(dict.fromkeys(target, 0.0))
        return result

    def _light_cb(self, msg: UInt8) -> None:
        # 2=绿 3=黄（2026-10-13 更正：此前写 2=yellow/3=green，与 task_runner 的
        # `LIGHT_GREEN=2` / `LIGHT_YELLOW=3` 以及实机都相反 —— 调试时会把发的绿报成
        # 黄，把人带偏）。权威定义见 docs/interfaces/indicator_light.md §2。
        colors = {0: "off", 1: "red", 2: "green", 3: "yellow"}
        name = colors.get(msg.data, f"unknown ({msg.data})")
        self.get_logger().info(f"Light: {name}")

    def _agxhbt_cb(self, msg: UInt32) -> None:
        now = self._now_seconds()
        if (self._last_agxhbt_time is None or now - self._last_agxhbt_time > 1.0
                or msg.data != self._controller.arm_mode):
            self._arm_count = 0
        self._last_agxhbt_time = now
        c = self._controller
        c.arm_mode = msg.data if msg.data in (1, 3) else 0
        if c.armed:
            return
        if msg.data != 3 and (msg.data != 1 or not self._nav.generation
                              or not self._nav.fresh(time.monotonic())):
            self._arm_count = 0
            return
        if not self._arm_count:
            self._arm_start = now
        self._arm_count += 1
        if self._arm_count >= 10 and now - self._arm_start >= 1.0:
            c.note_heartbeat(msg.data)

    def _ins_cb(self, msg: UInt8) -> None:
        for message in self._controller.ins_command(msg.data, self._now_seconds()):
            self.get_logger().info(message)

    # ── sensor inputs ───────────────────────────────────────────────────────

    def _odom_cb(self, msg: Odometry) -> None:
        self._controller.apply_odometry(msg)
        self._nav.update(self._controller, time.monotonic())

    def _imu_cb(self, msg: Imu) -> None:
        self._controller.apply_imu(msg)

    # ── parameter services ──────────────────────────────────────────────────

    def _get_params_cb(self, request, response):
        """Return PID parameters as JSON for the requested paths."""
        response.success = True
        response.config_json = json.dumps(
            self._controller.get_params(list(request.paths))
        )
        return response

    def _update_params_cb(self, request, response):
        """Update PID parameters from JSON or path/value pairs (runtime only)."""
        try:
            if request.json:
                updates = json.loads(request.json)
            else:
                updates = dict(zip(request.paths, request.values))

            for message in self._controller.apply_param_updates(updates):
                self.get_logger().info(message)

            response.success = True
            response.message = "Parameters updated"
        except Exception as error:
            response.success = False
            response.message = str(error)
        return response

    # ── thruster mixer (xunyun 6-thruster geometry) ─────────────────────────

    def _publish_thrust_from_4dof(self, x: float, y: float, z: float, rz: float) -> None:
        # Disarmed ⇒ neutral output.  The real firmware drops setpoints and
        # publishes thrust 0 unless armed (MicroRosSubscriber/ControlTask); the
        # pre-MVP SIL skipped that gate because it had no disarm path at all.
        if self._controller is not None and not self._controller.armed:
            x = y = z = rz = 0.0
        x, y, z, rz = (max(-self._max_thrust, min(self._max_thrust, f))
                       for f in (x, y, z, rz))
        if self._controller is not None:
            self._controller.force_4dof = [x, y, z, rz]
        raw = mix_thruster_forces(x, y, z, rz, max_thrust=self._max_thrust)
        gains = getattr(self, '_thruster_gains', None)
        if gains is not None and any(g != 1.0 for g in gains):
            raw = [
                max(-self._max_thrust, min(self._max_thrust, float(r) * float(g)))
                for r, g in zip(raw, gains)
            ]

        cmd = Float64MultiArray()
        cmd.data = raw
        self.thruster_pub.publish(cmd)

        for index in range(6):
            self.thrust[index] = float(raw[index])

    # ── heartbeat-loss watchdog (opt-in, see heartbeat_timeout) ─────────────

    def _check_heartbeat_timeout(self) -> None:
        """Disarm the simulated MCU when ``/zit6/cmd/agxhbt`` goes stale.

        This is the SIL counterpart of the real firmware's
        ``SafetyMonitor::check`` (armed + 1 s without heartbeat ⇒ force disarm);
        ``hw_manager`` is what stops sending when ``basic_motion`` dies, so the
        two halves together are the safety chain
        ``basic_motion heartbeat → hw_manager → MCU``.
        """
        if self._heartbeat_timeout <= 0.0 or self._last_agxhbt_time is None:
            return
        if not self._controller.armed:
            return
        age = self._now_seconds() - self._last_agxhbt_time
        if age <= self._heartbeat_timeout:
            return
        self._arm_count = 0
        for message in self._controller.force_disarm():
            self.get_logger().error(
                f"{message} — /zit6/cmd/agxhbt age {age:.2f}s > "
                f"{self._heartbeat_timeout:.2f}s")
        # Publish the neutral output immediately; the regular 60 Hz tick keeps
        # republishing zeros while disarmed.
        self._publish_thrust_from_4dof(0.0, 0.0, 0.0, 0.0)

    def _check_one_pub_sub(
        self,
        attr: str,
        msg_type,
        topic: str,
        prefix: str,
        *,
        require_armed: bool,
        min_missing_s: float,
        now: float,
    ) -> None:
        pub = getattr(self, attr, None)
        get_cnt = getattr(pub, 'get_subscription_count', None)
        if not callable(get_cnt):
            return
        try:
            sub_cnt = int(get_cnt())
        except Exception:
            return
        matched_attr = f'{prefix}_sub_matched'
        since_attr = f'{prefix}_no_sub_since'
        recreate_attr = f'{prefix}_recreate_last'
        if sub_cnt > 0:
            setattr(self, since_attr, None)
            if not getattr(self, matched_attr, False):
                setattr(self, matched_attr, True)
                self.get_logger().info(f'{topic} subscriber matched (count={sub_cnt})')
            return
        setattr(self, matched_attr, False)
        if require_armed and (self._controller is None or not self._controller.armed):
            setattr(self, since_attr, None)
            return
        since = getattr(self, since_attr, None)
        if since is None:
            setattr(self, since_attr, now)
            return
        if (now - since) < min_missing_s:
            return
        if (now - getattr(self, recreate_attr, -1e9)) < 5.0:
            return
        setattr(self, recreate_attr, now)
        setattr(self, since_attr, now)
        self.get_logger().error(
            f'NO subscriber on {topic} for >={min_missing_s:.1f}s '
            '(possible FastRTPS discovery drop) -> recreating publisher!'
        )
        try:
            self.destroy_publisher(pub)
        except Exception:
            pass
        setattr(self, attr, self.create_publisher(msg_type, topic, 10))

    def _check_thruster_subscription(self, now_mono: float | None = None) -> None:
        """Detect FastRTPS discovery drops on critical MCU outputs and recreate publishers.

        Covers both ``/auv/thrusters_cmd`` (run ``093745`` zero-actuation sink) and
        ``/zit6/state/odom`` (run ``214821`` ``START`` rejected with no odom).
        """
        now = time.monotonic() if now_mono is None else float(now_mono)
        if now - getattr(self, '_thruster_sub_check_last', -1e9) < 0.5:
            return
        self._thruster_sub_check_last = now
        self._check_one_pub_sub(
            'thruster_pub', Float64MultiArray, '/auv/thrusters_cmd', '_thruster',
            require_armed=True, min_missing_s=2.0, now=now,
        )
        if not self._hil_mode and hasattr(self, '_odom_pub'):
            self._check_one_pub_sub(
                '_odom_pub', ZitOdom, '/zit6/state/odom', '_odom',
                require_armed=False, min_missing_s=4.0, now=now,
            )

    # ── control step and status publishing ──────────────────────────────────

    def _tick_60hz(self) -> None:
        """60 Hz control tick, with rate-gated status/thrust publishing."""
        self._check_heartbeat_timeout()
        self._check_thruster_subscription()

        self._tick = (self._tick + 1) % TICK_CYCLE
        if self._tick % STATUS_EVERY_N_TICKS == 0:
            self._publish_state()
        if self._tick % THRUST_EVERY_N_TICKS == 0:
            self._publish_thr()
            self._odom_pub.publish(self._nav.snapshot(time.monotonic()))
            self._step_arm_linkage(CONTROL_PERIOD_SECONDS * THRUST_EVERY_N_TICKS)

        for message in self._controller.update_ins_alignment(self._now_seconds()):
            self.get_logger().info(message)

        if not self._controller.armed or not self._controller.current_pose_ready:
            return

        dt = min(self._controller.compute_dt(self._now_seconds()) * self._realtime_factor, 0.2)
        force = self._controller.step(dt)
        if force is not None:
            self._publish_thrust_from_4dof(*force)

    def _publish_state(self) -> None:
        """Publish ZitStatus (10 Hz)."""
        controller = self._controller
        status = ZitStatus()
        status.is_armed = controller.armed
        status.arm_mode = controller.arm_mode
        status.control_level = controller.current_mode
        status.ins_state = controller.ins_state
        status.navigation_ready = controller.ins_nav_ready
        status.forces = self._wire_forces()
        status.cycle_time_ms = CONTROL_PERIOD_SECONDS * 1000.0
        status.battery_voltage = 16.8
        status.error_flags = 0
        self.zit6_status_pub.publish(status)

    def _wire_forces(self):
        fx, fy, fz, mz = (f / MAX_THRUST_SIL for f in self._controller.force_4dof)
        return [fx, fy, fz, 0.0, 0.0, mz]

    def _publish_thr(self) -> None:
        self.zit6_thr_pub.publish(Float32MultiArray(data=self._wire_forces()))

    def _publish_zithbt(self) -> None:
        # Controller heartbeat sequence; arming itself is controlled by
        # /zit6/cmd/agxhbt (hw_manager) and, optionally, the watchdog above.
        msg = UInt32()
        msg.data = self._controller.next_heartbeat_seq()
        self.zit6_hbt_pub.publish(msg)


def main(args=None) -> int:
    return runner.run(McuSimNode, args)


if __name__ == "__main__":
    raise SystemExit(main())
