"""Simulated ZIT6 MCU: setpoint state machine, cascaded PID, ARM/INS state.

This is a **ROS-free** port of the maths that used to live in ``sim_bridge``
(T5).  Everything that was ``self.<something>`` on the node and did not touch
rclpy moved here verbatim, so it can be driven deterministically from a unit test
(``test_mcu_control.py`` replays ``test/data/thrust_golden.json``, recorded from
the pre-split monolith).

The split step (T5-2) gives each piece of ROS glue its own node: ``mcu_sim`` owns
this controller and the ``/zit6`` interface, while ``nav_sim`` owns the state
topics.  Until then ``sim_bridge`` delegates to this object.

Conventions this class **must** keep, because the golden fixture pins them:

* ``pos``/``vel`` store angles in **degrees** (``vel['rz']`` is deg/s and the
  yaw-rate loop compares it against a deg/s target).  ROS messages convert to
  radians at the publish boundary only (invariant I5).
* ``force_4dof`` is ``[Fx, Fy, Fz, Mz]`` in the units of the tuned gains.
* Mode dispatch is ``control_key & 0x03``; a value of 3 matches no branch and
  therefore leaves the previous mode running (pinned as
  ``mode_3_keeps_previous_mode``, not "fixed" here).
"""

from __future__ import annotations

import math
from typing import Optional

from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

from uv_sim.geometry import euler_rpy_to_matrix
from uv_sim.mathutil import clamp, wrap_angle_deg
from uv_sim.odometry import apply_imu_to_state, apply_odometry_to_state
from uv_sim.pid import Pid
from uv_sim.pid_config import PID_PARAM_ATTRIBUTES, build_pids

#: Coarse-alignment and SINS/DVL alignment durations of the simulated INS.
INS_COARSE_ALIGN_SECONDS = 1.5
INS_DVL_ALIGN_SECONDS = 1.5

#: Velocity ceilings of the 4-DOF position cascade's outer loop (m/s, deg/s),
#: aligned with ``third_party/AUV_zit6_cmake/UserApp/Config/config.json``.
MAX_VX_MPS = 0.8
MAX_VY_MPS = 0.6
# Identified real-vehicle heave dynamics (20260519_004943): tau_z=2.64 s,
# asymmetric g+=0.155 m/s^2 (dive) vs g-=0.100 m/s^2 (braking upward).
# At 0.50 m/s braking alone took ~1.25 m -> bottom-scraping; 0.16 m/s + 0.09 m/s^2
# ramp keeps braking distance <= 0.13 m (aligned with 控制器设计_20261112.md).
MAX_VZ_MPS = 0.16
MAX_VZ_DOWN_MPS = 0.10
MAX_VZ_UP_MPS = 0.105
MAX_AZ_MPS2 = 0.09
MAX_YAW_RATE_DEG = 45.0

#: Cascade 4-DOF braking, acceleration slew, drag feedforward, and anti-windup
#: constants.  Kept separate from the legacy ``cascade_4dof=False`` path pinned
#: by ``test/data/thrust_golden.json``.
A_BRAKE_X_MPS2 = 0.026
A_BRAKE_Y_MPS2 = 0.022
A_BRAKE_Z_DOWN_MPS2 = 0.015
A_BRAKE_Z_UP_MPS2 = 0.011
A_BRAKE_YAW_DEG_S2 = 18.0
MAX_AX_ACCEL_MPS2 = 0.35
MAX_AY_ACCEL_MPS2 = 0.25
FF_DRAG_X = 2400.0
FF_DRAG_Y = 3000.0
FF_DRAG_YAW = 4.0
BRAKE_GAIN_BOOST_XY = 1.6
BRAKE_GAIN_BOOST_Z = 1.65
BRAKE_GAIN_BOOST_YAW = 1.5
INTEGRAL_BLEED_TAU_S = 0.25
Z_TRIM_INTEGRAL_BAND = 0.15


def _sqrt_controller(err: float, kp: float, a_brake: float, v_max: float) -> float:
    """C1-continuous proportional + square-root braking velocity command.

    Within ``lin_dist = a_brake / kp^2`` behaves linearly (``kp * err``) for
    crisp precision holding; beyond it follows ``sqrt(2 * a_brake * ...)`` so
    the vehicle begins decelerating in time even under weak thrust.
    """
    if err == 0.0:
        return 0.0
    if kp <= 1e-6 or a_brake <= 1e-6:
        return clamp(kp * err, -v_max, v_max)
    abs_err = abs(err)
    lin_dist = a_brake / (kp * kp)
    if abs_err <= lin_dist:
        mag = kp * abs_err
    else:
        mag = math.sqrt(2.0 * a_brake * (abs_err - 0.5 * lin_dist))
    mag = min(v_max, mag)
    return mag if err > 0.0 else -mag


def _slew_accel_only(prev: float, target: float, max_a: float, dt: float) -> float:
    """Rate-limit speed-up magnitude only; allow instant deceleration or reversal."""
    if dt <= 0.0 or max_a <= 0.0:
        return target
    # Decelerating toward zero or reversing sign -> never delay braking!
    if target * prev <= 0.0 or abs(target) <= abs(prev):
        return target
    max_step = max_a * dt
    delta = target - prev
    if abs(delta) <= max_step:
        return target
    return prev + (max_step if delta > 0.0 else -max_step)

#: Modes as reported in ``/zit6/state/status.control_level``.
MODE_NONE = 0
MODE_POSITION = 1
MODE_VELOCITY = 2
MODE_FORCE = 3


class McuController:
    """Vehicle state plus the setpoint/PID logic a ZIT6 MCU would run."""

    def __init__(
        self,
        pid_params: dict,
        start_time: float = 0.0,
        cascade_4dof: bool = False,
    ) -> None:
        self.cascade_4dof = bool(cascade_4dof)
        # Vehicle state as last measured (NED degrees for angles).
        self.pos = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'rx': 0.0, 'ry': 0.0, 'rz': 0.0}
        self.vel = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'rx': 0.0, 'ry': 0.0, 'rz': 0.0}
        self.target_pos = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'rz': 0.0}
        self.target_vel = {'x': 0.0, 'y': 0.0, 'z': 0.0, 'rz': 0.0}
        self.force_4dof = [0.0, 0.0, 0.0, 0.0]

        self.current_mode = MODE_NONE
        self.position_ctrl_enabled = False
        self.vel_ctrl_enabled = False
        self.current_pose_ready = False
        self.last_pid_time = start_time
        self._last_vx_cmd = 0.0
        self._last_vy_cmd = 0.0
        self._last_vz_cmd = 0.0

        # ARM / heartbeat state.  Starts armed, and stays armed unless the
        # owning node drives the opt-in heartbeat watchdog (`mcu_sim`'s
        # ``heartbeat_timeout``, default off) — the core itself has no clock.
        self.armed = True
        self.arm_mode = 3
        self._hb_seq = 0

        # INS state: 0=待机 1=粗对准 2=精对准 3=SINS/GPS/DVL 4=SINS/DVL 5=MRU
        self.ins_state = 1            # start in coarse alignment
        self.ins_nav_ready = False    # not ready until coarse done
        self.dvl_enabled = False      # DVL starts off
        self._ins_boot_time = start_time
        self._ins_align_request: Optional[float] = None

        # PID gains: the file, the /zit6/get_params view and the live controllers
        # are all built from this one dict (see pid_config.build_pids).
        self.pid_params = pid_params
        self.pids: dict[str, Pid] = build_pids(pid_params)
        if self.cascade_4dof:
            for pid in self.pids.values():
                pid.suppress_d_kick = True
        # Named views (pid_x, pid_vx, ...) for the callers and tests that address a
        # channel by name; PID_PARAM_ATTRIBUTES stays the single source of those
        # names, so a channel cannot be renamed in one place only.
        for path, attribute in PID_PARAM_ATTRIBUTES.items():
            setattr(self, attribute, self.pids[path])

    # ── sensor input ────────────────────────────────────────────────────────

    def apply_odometry(self, msg: Odometry) -> None:
        """Take position/orientation from ``/sim/sensor/odom`` and mark pose ready.

        The decoding itself lives in :mod:`uv_sim.odometry` so that this state and
        ``nav_sim``'s published state cannot disagree about frames or units.  The
        DVL used to overwrite ``vel['x','y','z']`` with a *different* quantity (bug
        B19); it no longer does, so this channel has exactly one meaning: the
        velocity of the body origin.
        """
        apply_odometry_to_state(msg, self.pos, self.vel)
        self.current_pose_ready = True

    def apply_imu(self, msg: Imu) -> None:
        """Refresh the body rates from the 200 Hz IMU."""
        apply_imu_to_state(msg, self.vel)

    # ── setpoint state machine ──────────────────────────────────────────────

    def world_to_body_vector(self, wx: float, wy: float, wz: float) -> tuple:
        """世界系向量 -> 机体系，用当前姿态的 ``R_ZYX^T``。

        Mirrors the real MCU's ``SetpointRouter`` for the world-frame velocity and
        force paths (``applyRotationToBody`` / ``applyWrenchToBody`` in
        ``third_party/AUV_zit6_cmake/UserApp/Algorithm/MathUtils.hpp``).  Both of
        those use the **rotation** block ``R_ZYX(roll, pitch, yaw)^T``; the
        firmware only additionally couples the angular part through the
        Euler-rate matrix ``T(roll, pitch)^{-1}`` for *velocity*, and only the
        linear part of the command is rotated here.

        The simulator used to ignore the frame bit for velocity and force
        entirely (it was read from ``control_key`` and only consulted in the
        position branch), so world-frame commands behaved as body-frame ones --
        a silent SIL/real divergence: exactly the kind of mismatch this stack
        exists to catch.  ``yaw``/``Mz`` are left untouched by the caller:
        the control stack is 4-DOF, the message carries no roll/pitch rates, and
        ``T(roll,pitch)^{-1}`` is the identity at level attitude.

        The rpy composition comes from :func:`uv_sim.geometry.euler_rpy_to_matrix`
        rather than being spelled out here, because that function is the single
        definition of the ``Rz(yaw)Ry(pitch)Rx(roll)`` convention in this repo.
        """
        rotation = euler_rpy_to_matrix(
            math.radians(self.pos['rx']),
            math.radians(self.pos['ry']),
            math.radians(self.pos['rz']),
        )
        # 向量按列主序取 R^T 的每一行：body_i = sum_j R[j][i] * world_j
        return (
            float(rotation[0][0] * wx + rotation[1][0] * wy + rotation[2][0] * wz),
            float(rotation[0][1] * wx + rotation[1][1] * wy + rotation[2][1] * wz),
            float(rotation[0][2] * wx + rotation[1][2] * wy + rotation[2][2] * wz),
        )

    def apply_setpoint(
        self,
        control_key: int,
        type_mask: int,
        x: float,
        y: float,
        z: float,
        yaw: float,
        now: float,
    ) -> Optional[list[float]]:
        """Apply a ``ZitSetpoint``; return the 4-DOF force when it must be sent now.

        Force mode (``mode == 2``) produces output immediately, so the caller
        publishes the returned list right away.  Position/velocity modes just
        retarget and reset their loops; the caller drives them from its control
        timer.  ``yaw`` is in **radians** (the existing protocol).
        """
        mode = control_key & 0x03
        frame = control_key & 0x10        # 0x10 = body
        incremental = control_key & 0x20  # 0x20 = incremental

        if mode == 2:
            # Force mode: bit=1 = keep current, bit=0 = apply
            self.position_ctrl_enabled = False
            self.vel_ctrl_enabled = False
            self.current_mode = MODE_FORCE
            # 世界系推力先转到机体系（mask 在**转换之后**逐轴生效，与固件
            # SetpointRouter 的顺序一致）
            fx, fy, fz = (x, y, z)
            if not frame:
                fx, fy, fz = self.world_to_body_vector(x, y, z)
            self.force_4dof = [
                self.force_4dof[0] if (type_mask & 0x01) else fx,
                self.force_4dof[1] if (type_mask & 0x02) else fy,
                self.force_4dof[2] if (type_mask & 0x04) else fz,
                self.force_4dof[3] if (type_mask & 0x20) else yaw,
            ]
            return list(self.force_4dof)

        if mode == 1:
            # Velocity mode: bit=1 = ignore, bit=0 = apply
            self.position_ctrl_enabled = False
            self.vel_ctrl_enabled = True
            self.current_mode = MODE_VELOCITY
            # 世界系速度先转到机体系（同上）
            vx, vy, vz = (x, y, z)
            if not frame:
                vx, vy, vz = self.world_to_body_vector(x, y, z)
            if not (type_mask & 0x01):
                self.target_vel['x'] = vx
            if not (type_mask & 0x02):
                self.target_vel['y'] = vy
            if not (type_mask & 0x04):
                self.target_vel['z'] = vz
            if not (type_mask & 0x20):
                self.target_vel['rz'] = math.degrees(yaw)
            self.last_pid_time = now
            for path in ('chassis.pid.vel.x', 'chassis.pid.vel.y',
                         'chassis.pid.vel.z', 'chassis.pid.vel.yaw'):
                self.pids[path].reset()
            return None

        if mode == 0:
            # Position mode: bit=1 = ignore, bit=0 = apply
            switching_mode = self.current_mode != MODE_POSITION
            self.vel_ctrl_enabled = False
            self.current_mode = MODE_POSITION
            yaw_deg = math.degrees(yaw)

            if incremental:
                dx = 0.0 if (type_mask & 0x01) else x
                dy = 0.0 if (type_mask & 0x02) else y
                yaw_rad = math.radians(self.pos['rz'])
                cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
                self.target_pos['x'] += cy * dx - sy * dy
                self.target_pos['y'] += sy * dx + cy * dy
                if not (type_mask & 0x04):
                    self.target_pos['z'] += z
                if not (type_mask & 0x20):
                    self.target_pos['rz'] += yaw_deg
            else:
                if frame:
                    # Absolute body -> world
                    yaw_rad = math.radians(self.pos['rz'])
                    cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
                    if not (type_mask & 0x01):
                        self.target_pos['x'] = self.pos['x'] + cy * x - sy * y
                    if not (type_mask & 0x02):
                        self.target_pos['y'] = self.pos['y'] + sy * x + cy * y
                else:
                    # Absolute world
                    if not (type_mask & 0x01):
                        self.target_pos['x'] = x
                    if not (type_mask & 0x02):
                        self.target_pos['y'] = y
                if not (type_mask & 0x04):
                    self.target_pos['z'] = z
                if not (type_mask & 0x20):
                    self.target_pos['rz'] = yaw_deg

            self.position_ctrl_enabled = True
            self.last_pid_time = now
            if self.cascade_4dof:
                # Mirror CascadeController.cpp bumpless transition: only reset
                # outer/inner loops when entering POSITION mode, so high-rate
                # streaming SET goals (e.g. 10 Hz visual alignment) do not wipe
                # inner-loop integrators or trigger D-kick on uncommanded axes.
                if switching_mode:
                    self._last_vx_cmd = self.vel['x']
                    self._last_vy_cmd = self.vel['y']
                    self._last_vz_cmd = 0.0
                    for path in ('chassis.pid.pos.x', 'chassis.pid.pos.y', 'chassis.pid.pos.z',
                                 'chassis.pid.pos.yaw', 'chassis.pid.pos.yaw_rate',
                                 'chassis.pid.vel.x', 'chassis.pid.vel.y', 'chassis.pid.vel.z'):
                        self.pids[path].reset()
            else:
                for path in ('chassis.pid.pos.x', 'chassis.pid.pos.y', 'chassis.pid.pos.z',
                             'chassis.pid.pos.yaw', 'chassis.pid.pos.yaw_rate'):
                    self.pids[path].reset()
            return None

        # control_key & 0x03 == 3: no branch matched.  The previous mode, its
        # targets and its enabled flag all survive, so the loop keeps running.
        return None

    # ── control step ────────────────────────────────────────────────────────

    def compute_dt(self, now: float) -> float:
        """Seconds since the previous call, clamped to a sane control period."""
        dt = now - self.last_pid_time
        self.last_pid_time = now
        return clamp(dt, 0.001, 0.2)

    def step_position(self, dt: float) -> list[float]:
        """Position mode.

        When ``self.cascade_4dof`` is True, runs full 4-DOF position -> velocity
        cascade aligned with ``AUV_zit6_cmake/CascadeController.cpp``:
          outer loop (world frame): pos error -> target velocity (clamped)
          rotate target velocity world -> body
          inner loop (body frame):  vel error -> body force/torque
        Otherwise preserves the legacy x/y/z single-loop + yaw cascade path
        pinned by ``test/data/thrust_golden.json``.
        """
        x, y, z, yaw = self.pos['x'], self.pos['y'], self.pos['z'], self.pos['rz']

        ex_w = self.target_pos['x'] - x
        ey_w = self.target_pos['y'] - y
        ez = self.target_pos['z'] - z
        eyaw = wrap_angle_deg(self.target_pos['rz'] - yaw)

        yaw_rad = math.radians(yaw)
        cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)

        if self.cascade_4dof:
            pid_px = self.pids['chassis.pid.pos.x']
            pid_py = self.pids['chassis.pid.pos.y']
            pid_pz = self.pids['chassis.pid.pos.z']
            pid_pyaw = self.pids['chassis.pid.pos.yaw']
            pid_vx = self.pids['chassis.pid.vel.x']
            pid_vy = self.pids['chassis.pid.vel.y']
            pid_vz = self.pids['chassis.pid.vel.z']
            pid_yaw_rate = self.pids['chassis.pid.pos.yaw_rate']

            # 1) Yaw outer loop: square-root braking curve
            target_yaw_rate = _sqrt_controller(
                eyaw, pid_pyaw.kp, A_BRAKE_YAW_DEG_S2, MAX_YAW_RATE_DEG
            )
            eyaw_rate = target_yaw_rate - self.vel['rz']

            # 2) 2D vectorized XY outer loop in body frame
            ex_b = cy * ex_w + sy * ey_w
            ey_b = -sy * ex_w + cy * ey_w
            dist_xy = math.hypot(ex_b, ey_b)
            if dist_xy > 1e-6:
                ux = ex_b / dist_xy
                uy = ey_b / dist_xy
                kp_dir = math.hypot(ux * pid_px.kp, uy * pid_py.kp)
                vmax_dir = 1.0 / math.hypot(ux / MAX_VX_MPS, uy / MAX_VY_MPS)
                abrake_dir = 1.0 / math.hypot(ux / A_BRAKE_X_MPS2, uy / A_BRAKE_Y_MPS2)
                v_mag = _sqrt_controller(dist_xy, kp_dir, abrake_dir, vmax_dir)
                vx_raw = v_mag * ux
                vy_raw = v_mag * uy
            else:
                vx_raw = 0.0
                vy_raw = 0.0
            vx_b = _slew_accel_only(self._last_vx_cmd, vx_raw, MAX_AX_ACCEL_MPS2, dt)
            vy_b = _slew_accel_only(self._last_vy_cmd, vy_raw, MAX_AY_ACCEL_MPS2, dt)
            self._last_vx_cmd = vx_b
            self._last_vy_cmd = vy_b

            # 3) Z outer loop: asymmetric square-root braking + accel-only ramp
            v_max_z = MAX_VZ_DOWN_MPS if ez >= 0.0 else MAX_VZ_UP_MPS
            a_brake_z = A_BRAKE_Z_DOWN_MPS2 if ez >= 0.0 else A_BRAKE_Z_UP_MPS2
            vz_raw = _sqrt_controller(ez, pid_pz.kp, a_brake_z, v_max_z)
            vz_b = _slew_accel_only(self._last_vz_cmd, vz_raw, MAX_AZ_MPS2, dt)
            self._last_vz_cmd = vz_b

            # 4) Rotate body-frame XY integrators with hull yaw & bleed opposing integrals
            if dt > 0.0:
                dpsi = -math.radians(self.vel['rz'] * dt)
                if dpsi != 0.0:
                    cd, sd = math.cos(dpsi), math.sin(dpsi)
                    ix_old = pid_vx.integral
                    iy_old = pid_vy.integral
                    pid_vx.integral = clamp(cd * ix_old - sd * iy_old, -pid_vx.i_limit, pid_vx.i_limit)
                    pid_vy.integral = clamp(sd * ix_old + cd * iy_old, -pid_vy.i_limit, pid_vy.i_limit)

            evx = vx_b - self.vel['x']
            evy = vy_b - self.vel['y']
            evz = vz_b - self.vel['z']

            if dt > 0.0 and INTEGRAL_BLEED_TAU_S > 0.0:
                bleed = math.exp(-dt / INTEGRAL_BLEED_TAU_S)
                if pid_vx.integral * evx < 0.0:
                    pid_vx.integral *= bleed
                if pid_vy.integral * evy < 0.0:
                    pid_vy.integral *= bleed
                if pid_yaw_rate.integral * eyaw_rate < 0.0:
                    pid_yaw_rate.integral *= bleed
                if pid_vz.integral * evz < 0.0 and abs(pid_vz.integral) > Z_TRIM_INTEGRAL_BAND:
                    sign_iz = 1.0 if pid_vz.integral > 0.0 else -1.0
                    excess = abs(pid_vz.integral) - Z_TRIM_INTEGRAL_BAND
                    pid_vz.integral = sign_iz * (Z_TRIM_INTEGRAL_BAND + excess * bleed)

            # 5) Inner velocity loops + drag feedforward + active braking boost
            prev_ix = pid_vx.integral
            prev_iy = pid_vy.integral
            prev_iz = pid_vz.integral
            prev_iyaw = pid_yaw_rate.integral

            cmd_x = float(pid_vx.step(evx, dt)) + FF_DRAG_X * vx_b
            cmd_y = float(pid_vy.step(evy, dt)) + FF_DRAG_Y * vy_b
            cmd_z = float(pid_vz.step(evz, dt))
            cmd_rz = float(pid_yaw_rate.step(eyaw_rate, dt)) + FF_DRAG_YAW * target_yaw_rate

            if evx * self.vel['x'] < 0.0 and abs(self.vel['x']) > 0.025:
                cmd_x += (BRAKE_GAIN_BOOST_XY - 1.0) * pid_vx.kp * evx
            if evy * self.vel['y'] < 0.0 and abs(self.vel['y']) > 0.025:
                cmd_y += (BRAKE_GAIN_BOOST_XY - 1.0) * pid_vy.kp * evy
            if evz * self.vel['z'] < 0.0 and abs(self.vel['z']) > 0.015:
                cmd_z += (BRAKE_GAIN_BOOST_Z - 1.0) * pid_vz.kp * evz
            if eyaw_rate * self.vel['rz'] < 0.0 and abs(self.vel['rz']) > 3.0:
                cmd_rz += (BRAKE_GAIN_BOOST_YAW - 1.0) * pid_yaw_rate.kp * eyaw_rate

            # 6) Priority-preserving horizontal thrust allocator (|fx| + |fy| + |mz| <= 1000)
            if (abs(cmd_x) + abs(cmd_y)) < 200.0:
                mz_cap = 1000.0
            elif abs(eyaw) > 12.0:
                mz_cap = 700.0
            else:
                mz_cap = 500.0
            mz_out = clamp(cmd_rz, -mz_cap, mz_cap)
            rem = max(0.0, 1000.0 - abs(mz_out))
            xy_sum = abs(cmd_x) + abs(cmd_y)
            if xy_sum > rem and xy_sum > 1e-6:
                scale = rem / xy_sum
                fx_out = cmd_x * scale
                fy_out = cmd_y * scale
                xy_saturated = True
            else:
                fx_out = cmd_x
                fy_out = cmd_y
                xy_saturated = False

            # 7) Conditional anti-windup
            if (xy_saturated or abs(cmd_x) > 1000.0) and (cmd_x * evx > 0.0):
                pid_vx.integral = prev_ix
            if (xy_saturated or abs(cmd_y) > 1000.0) and (cmd_y * evy > 0.0):
                pid_vy.integral = prev_iy
            if abs(cmd_rz) > mz_cap and (cmd_rz * eyaw_rate > 0.0):
                pid_yaw_rate.integral = prev_iyaw
            # Anti-windup: freeze vel.z integrator when thrust saturates in the same
            # direction OR during a large Z step transient (never block unwinding
            # opposite-sign pre-drop integral back toward zero).
            if (
                (cmd_z > 1000.0 and evz > 0.0)
                or (cmd_z < -1000.0 and evz < 0.0)
                or (ez > 0.12 and evz > 0.0 and prev_iz >= 0.0)
                or (ez < -0.12 and evz < 0.0 and prev_iz <= 0.0)
            ):
                pid_vz.integral = prev_iz
            return [fx_out, fy_out, cmd_z, mz_out]

        target_yaw_rate = self.pids['chassis.pid.pos.yaw'].step(eyaw, dt)
        target_yaw_rate = clamp(target_yaw_rate, -MAX_YAW_RATE_DEG, MAX_YAW_RATE_DEG)
        eyaw_rate = target_yaw_rate - self.vel['rz']
        cmd_rz = float(self.pids['chassis.pid.pos.yaw_rate'].step(eyaw_rate, dt))

        ex_body = cy * ex_w + sy * ey_w
        ey_body = -sy * ex_w + cy * ey_w

        cmd_x = float(self.pids['chassis.pid.pos.x'].step(ex_body, dt))
        cmd_y = float(self.pids['chassis.pid.pos.y'].step(ey_body, dt))
        cmd_z = float(self.pids['chassis.pid.pos.z'].step(ez, dt))
        return [cmd_x, cmd_y, cmd_z, cmd_rz]

    def step_velocity(self, dt: float) -> list[float]:
        """Velocity mode: four independent single loops."""
        evx = self.target_vel['x'] - self.vel['x']
        evy = self.target_vel['y'] - self.vel['y']
        evz = self.target_vel['z'] - self.vel['z']
        evyaw = self.target_vel['rz'] - self.vel['rz']

        cmd_x = float(self.pids['chassis.pid.vel.x'].step(evx, dt))
        cmd_y = float(self.pids['chassis.pid.vel.y'].step(evy, dt))
        cmd_z = float(self.pids['chassis.pid.vel.z'].step(evz, dt))
        cmd_rz = float(self.pids['chassis.pid.vel.yaw'].step(evyaw, dt))
        return [cmd_x, cmd_y, cmd_z, cmd_rz]

    def step(self, dt: float) -> Optional[list[float]]:
        """Run whichever loop is enabled; ``None`` when neither is."""
        if self.position_ctrl_enabled:
            return self.step_position(dt)
        if self.vel_ctrl_enabled:
            return self.step_velocity(dt)
        return None

    # ── INS state machine ───────────────────────────────────────────────────

    def update_ins_alignment(self, now: float) -> list[str]:
        """Advance the INS alignment state machine; return log lines."""
        messages: list[str] = []

        # Phase 1: coarse alignment (1 -> 5, ~1.5 s after boot)
        if self.ins_state == 1:
            if now - self._ins_boot_time >= INS_COARSE_ALIGN_SECONDS:
                self.ins_state = 5
                self.ins_nav_ready = True
                messages.append("INS: coarse alignment done → MRU mode")
                # If DVL was already requested while in state 1, start alignment now
                if self.dvl_enabled:
                    self._ins_align_request = now

        # Phase 2: SINS/DVL alignment (5 -> 4, ~1.5 s after request)
        if self.ins_state == 5 and self._ins_align_request is not None:
            if now - self._ins_align_request >= INS_DVL_ALIGN_SECONDS:
                self.ins_state = 4
                self._ins_align_request = None
                messages.append("INS: SINS/DVL alignment complete")

        return messages

    def ins_command(self, command: int, now: float) -> list[str]:
        """Handle ``/zit6/cmd/ins``: 1=enable DVL 2=disable 3=restart alignment."""
        messages: list[str] = []
        if command == 1:
            self.dvl_enabled = True
            messages.append("INS: DVL enabled, requesting SINS/DVL alignment")
            if self.ins_state == 5:
                self._ins_align_request = now
            elif self.ins_state == 1:
                messages.append("INS: waiting for coarse alignment first")
        elif command == 2:
            self.dvl_enabled = False
            self._ins_align_request = None
            messages.append("INS: DVL disabled, fallback to MRU")
            if self.ins_state == 4:
                self.ins_state = 5
        elif command == 3:
            messages.append("INS: restarting alignment...")
            self.ins_state = 1
            self.ins_nav_ready = False
            self.dvl_enabled = False
            self._ins_align_request = None
            self._ins_boot_time = now
        return messages

    # ── ARM / heartbeat ─────────────────────────────────────────────────────

    def note_heartbeat(self, arm_value: int) -> list[str]:
        """Handle ``/zit6/cmd/agxhbt``: 3=force arm, 1=normal arm (INS must be ready).

        Only the arm request is honoured here; the *timeout* half of the real
        firmware's safety monitor lives in :meth:`force_disarm` and is driven by
        ``mcu_sim`` behind its opt-in ``heartbeat_timeout`` parameter (default 0
        = disabled, so plain SIL keeps the controller permanently armed).
        """
        messages: list[str] = []
        if arm_value == 3:
            self.arm_mode = 3
            if not self.armed:
                messages.append("ARM: force arm (mode 3)")
            self.armed = True
        elif arm_value == 1 and self.ins_nav_ready:
            self.arm_mode = 1
            if not self.armed:
                messages.append("ARM: normal arm (mode 0)")
            self.armed = True
        return messages

    def force_disarm(self) -> list[str]:
        """Force the disarmed/neutral state — the firmware's heartbeat-loss response.

        Mirrors ``SafetyMonitor::forceDisarmWithNeutralLevel``: ``armed=False``,
        control level NONE, both control loops disabled and a neutral
        ``force_4dof`` (the caller keeps publishing zeros until re-armed).  This
        is *not* an arm-mode request; a later heartbeat re-arms through
        :meth:`note_heartbeat` exactly like the real MCU.

        Returns one log line when the controller actually changed state (empty
        when it was already disarmed) so the caller can log the transition once
        instead of at control rate.
        """
        messages: list[str] = []
        if self.armed:
            messages.append("ARM: force disarm → control_level=NONE, thrust=0")
        self.armed = False
        self.current_mode = MODE_NONE
        self.position_ctrl_enabled = False
        self.vel_ctrl_enabled = False
        self.force_4dof = [0.0, 0.0, 0.0, 0.0]
        return messages

    def next_heartbeat_seq(self) -> int:
        """Return the next ``/zit6/state/zithbt`` sequence number."""
        self._hb_seq += 1
        return self._hb_seq

    # ── parameter service ───────────────────────────────────────────────────

    def get_params(self, paths: Optional[list[str]] = None) -> dict:
        """Gains for ``paths`` (all channels when ``paths`` is empty)."""
        if not paths:
            return dict(self.pid_params)
        result = {}
        for path in paths:
            value = self.pid_params.get(path)
            if value is not None:
                result[path] = value
        return result

    def apply_param_updates(self, updates: dict) -> list[str]:
        """Write ``{path: gains-or-kp}`` through to the live PID objects.

        Raises whatever ``float()`` raises for a bad value; the service wrapper
        turns that into an unsuccessful response.  Only the running process is
        touched -- the YAML file is never rewritten.
        """
        messages: list[str] = []
        for path, value in updates.items():
            if path not in self.pid_params:
                continue
            gains = self.pid_params[path]
            if isinstance(value, dict):
                # Full gain dict: {"kp": 800, "ki": 130.0, ...}
                for key, item in value.items():
                    if key in gains:
                        gains[key] = float(item)
            elif isinstance(value, (int, float)):
                # Single value: interpreted as kp
                gains['kp'] = float(value)

            pid = self.pids.get(path)
            if pid is not None:
                pid.kp = gains['kp']
                pid.ki = gains.get('ki', 0.0)
                pid.kd = gains.get('kd', 0.0)
                pid.i_limit = gains.get('i_limit', 0.5)
                if 'z_thrust_ff' in gains:
                    pid.z_thrust_ff = gains['z_thrust_ff']
            messages.append(f"Params: {path} → {gains}")
        return messages
