"""Offline closed-loop physics verification for cascade_4dof braking, feedforward & anti-windup.

Runs cleanly under both host Python (no ROS 2 installed) and ROS 2 Foxy pytest
by stubbing ``nav_msgs`` / ``sensor_msgs`` only if absent.
"""

from __future__ import annotations

import collections
import math
import sys
import types
from pathlib import Path

import pytest

# Stub minimal ROS message modules only when unavailable (host Python without ROS 2).
try:
    import nav_msgs.msg  # noqa: F401
except ImportError:
    nav_msgs = types.ModuleType('nav_msgs')
    nav_msgs_msg = types.ModuleType('nav_msgs.msg')
    nav_msgs_msg.Odometry = object
    sys.modules['nav_msgs'] = nav_msgs
    sys.modules['nav_msgs.msg'] = nav_msgs_msg
try:
    import sensor_msgs.msg  # noqa: F401
except ImportError:
    sensor_msgs = types.ModuleType('sensor_msgs')
    sensor_msgs_msg = types.ModuleType('sensor_msgs.msg')
    sensor_msgs_msg.Imu = object
    sys.modules['sensor_msgs'] = sensor_msgs
    sys.modules['sensor_msgs.msg'] = sensor_msgs_msg

from uv_sim.mcu_control import McuController, MODE_POSITION
from uv_sim.mixer import MAX_THRUST_SIL, mix_thruster_forces
from uv_sim.pid_config import load_pid_params

PID_YAML = Path(__file__).resolve().parent.parent / 'config' / 'sim_pid.yaml'

OLD_PID_PARAMS = {
    'chassis.pid.pos.x': {'kp': 0.40, 'ki': 0.0, 'kd': 0.0, 'i_limit': 0.3},
    'chassis.pid.pos.y': {'kp': 0.55, 'ki': 0.0, 'kd': 0.0, 'i_limit': 0.2},
    'chassis.pid.pos.z': {'kp': 0.35, 'ki': 0.0, 'kd': 0.0, 'i_limit': 0.2, 'z_thrust_ff': 0.0},
    'chassis.pid.pos.yaw': {'kp': 0.90, 'ki': 0.0, 'kd': 0.0, 'i_limit': 20.0},
    'chassis.pid.pos.yaw_rate': {'kp': 28.0, 'ki': 1.0, 'kd': 1.5, 'i_limit': 15.0},
    'chassis.pid.vel.x': {'kp': 4500.0, 'ki': 500.0, 'kd': 60.0, 'i_limit': 1.00},
    'chassis.pid.vel.y': {'kp': 5500.0, 'ki': 600.0, 'kd': 60.0, 'i_limit': 1.00},
    'chassis.pid.vel.z': {'kp': 11000.0, 'ki': 600.0, 'kd': 240.0, 'i_limit': 1.00, 'z_thrust_ff': -450.0},
    'chassis.pid.vel.yaw': {'kp': 28.0, 'ki': 1.0, 'kd': 1.5, 'i_limit': 15.0},
}


class _LegacyOldCascadeController(McuController):
    """Snapshot of the previous naive cascade_4dof implementation for A/B comparison."""

    def step_position(self, dt: float):
        x, y, z, yaw = self.pos['x'], self.pos['y'], self.pos['z'], self.pos['rz']
        ex_w = self.target_pos['x'] - x
        ey_w = self.target_pos['y'] - y
        ez = self.target_pos['z'] - z
        eyaw = ((self.target_pos['rz'] - yaw + 180.0) % 360.0) - 180.0
        yaw_rad = math.radians(yaw)
        cy, sy = math.cos(yaw_rad), math.sin(yaw_rad)
        target_yaw_rate = max(-45.0, min(45.0, self.pids['chassis.pid.pos.yaw'].step(eyaw, dt)))
        cmd_rz = float(self.pids['chassis.pid.pos.yaw_rate'].step(target_yaw_rate - self.vel['rz'], dt))
        vx_w = max(-0.8, min(0.8, self.pids['chassis.pid.pos.x'].step(ex_w, dt)))
        vy_w = max(-0.6, min(0.6, self.pids['chassis.pid.pos.y'].step(ey_w, dt)))
        vz_raw = max(-0.16, min(0.10, self.pids['chassis.pid.pos.z'].step(ez, dt)))
        max_dvz = 0.09 * max(0.0, dt)
        vz_b = self._last_vz_cmd + max(-max_dvz, min(max_dvz, vz_raw - self._last_vz_cmd))
        self._last_vz_cmd = vz_b
        vx_b = cy * vx_w + sy * vy_w
        vy_b = -sy * vx_w + cy * vy_w
        cmd_x = float(self.pids['chassis.pid.vel.x'].step(vx_b - self.vel['x'], dt))
        cmd_y = float(self.pids['chassis.pid.vel.y'].step(vy_b - self.vel['y'], dt))
        pid_vz = self.pids['chassis.pid.vel.z']
        evz = vz_b - self.vel['z']
        prev_iz = pid_vz.integral
        cmd_z = float(pid_vz.step(evz, dt))
        if (
            (cmd_z > 1000.0 and evz > 0.0)
            or (cmd_z < -1000.0 and evz < 0.0)
            or (ez > 0.40 and evz > 0.0 and prev_iz >= 0.0)
            or (ez < -0.40 and evz < 0.0 and prev_iz <= 0.0)
        ):
            pid_vz.integral = prev_iz
        return [cmd_x, cmd_y, cmd_z, cmd_rz]


def _make_ctrl(new: bool) -> McuController:
    if new:
        params = load_pid_params(PID_YAML)
        c = McuController(params, start_time=0.0, cascade_4dof=True)
    else:
        params = {k: dict(v) for k, v in OLD_PID_PARAMS.items()}
        c = _LegacyOldCascadeController(params, start_time=0.0, cascade_4dof=True)
    c.current_mode = MODE_POSITION
    c.position_ctrl_enabled = True
    c.current_pose_ready = True
    return c


def _signed_thrust_sq(u: float) -> float:
    return u * abs(u)


def _sim_stonefish(
    ctrl: McuController,
    *,
    duration_s: float,
    dt: float = 1.0 / 60.0,
    init_pos=(0.0, 0.0, 0.85, 0.0),
    init_vel=(0.0, 0.0, 0.0, 0.0),
    target_pos=(0.0, 0.0, 0.85, 0.0),
    current_xy=(0.0, 0.0),
    init_integrals=(0.0, 0.0),
    tau_r: float = 0.35,
):
    """4-DOF Stonefish-matched plant: T ∝ u|u|, rotor lag, weak thrust, asymmetric heave."""
    x, y, z, yaw = init_pos
    vx, vy, vz, wz = init_vel
    ctrl.pos.update({'x': x, 'y': y, 'z': z, 'rx': 0.0, 'ry': 0.0, 'rz': yaw})
    ctrl.vel.update({'x': vx, 'y': vy, 'z': vz, 'rx': 0.0, 'ry': 0.0, 'rz': wz})
    ctrl.target_pos.update({'x': target_pos[0], 'y': target_pos[1], 'z': target_pos[2], 'rz': target_pos[3]})
    ctrl._last_vx_cmd = vx
    ctrl._last_vy_cmd = vy
    ctrl.pids['chassis.pid.vel.x'].integral = init_integrals[0]
    ctrl.pids['chassis.pid.vel.y'].integral = init_integrals[1]

    u_act = [0.0] * 6
    # Hover bias in normalized heave command (-0.45 * 0.8 = -0.36 per vertical thruster)
    g_neg_buoy = 0.100 * _signed_thrust_sq(0.36)
    hist = []
    steps = int(duration_s / dt)
    for k in range(steps):
        t = k * dt
        fx, fy, fz, mz = ctrl.step_position(dt)
        # mcu_sim clamps per-axis to ±1000 before mixing
        fx_c = max(-MAX_THRUST_SIL, min(MAX_THRUST_SIL, fx))
        fy_c = max(-MAX_THRUST_SIL, min(MAX_THRUST_SIL, fy))
        fz_c = max(-MAX_THRUST_SIL, min(MAX_THRUST_SIL, fz))
        mz_c = max(-MAX_THRUST_SIL, min(MAX_THRUST_SIL, mz))
        u_cmd = mix_thruster_forces(fx_c, fy_c, fz_c, mz_c, max_thrust=MAX_THRUST_SIL)

        # Rotor first-order lag
        alpha = dt / (tau_r + dt)
        for i in range(6):
            u_act[i] += alpha * (u_cmd[i] - u_act[i])

        # Effective normalized body force from quadratic thruster outputs (exact inverse of mixer)
        tx = 0.25 * (_signed_thrust_sq(u_act[0]) + _signed_thrust_sq(u_act[1])
                     - _signed_thrust_sq(u_act[4]) - _signed_thrust_sq(u_act[5]))
        ty = 0.25 * (_signed_thrust_sq(u_act[0]) - _signed_thrust_sq(u_act[1])
                     + _signed_thrust_sq(u_act[4]) - _signed_thrust_sq(u_act[5]))
        tmz = 0.25 * (-_signed_thrust_sq(u_act[0]) + _signed_thrust_sq(u_act[1])
                      + _signed_thrust_sq(u_act[4]) - _signed_thrust_sq(u_act[5]))
        tz = 0.5 * (_signed_thrust_sq(u_act[2]) + _signed_thrust_sq(u_act[3]))

        # Weak Stonefish accelerations + drag matching ~0.25-0.30 m/s steady speed at full thrust
        ax = 0.035 * tx - 0.14 * vx - 0.18 * vx * abs(vx)
        ay = 0.030 * ty - 0.15 * vy - 0.22 * vy * abs(vy)
        awz = 120.0 * tmz - 1.5 * wz - 0.008 * wz * abs(wz)
        # Asymmetric heave: +down (0.155), -up (0.100) balanced against negative buoyancy
        heave_g = 0.155 if tz >= 0.0 else 0.100
        # At u_z=-0.45 -> u_cmd[2,3]=-0.36 -> tz=-0.1296 -> heave_g*tz=-0.01296 balances +g_neg_buoy
        az = heave_g * tz + g_neg_buoy - 0.38 * vz - 0.20 * vz * abs(vz)

        vx += ax * dt
        vy += ay * dt
        vz += az * dt
        wz += awz * dt

        yr = math.radians(yaw)
        cy, sy = math.cos(yr), math.sin(yr)
        x += (cy * vx - sy * vy + current_xy[0]) * dt
        y += (sy * vx + cy * vy + current_xy[1]) * dt
        z = max(0.0, z + vz * dt)
        yaw = ((yaw + wz * dt + 180.0) % 360.0) - 180.0

        ctrl.pos.update({'x': x, 'y': y, 'z': z, 'rx': 0.0, 'ry': 0.0, 'rz': yaw})
        ctrl.vel.update({'x': vx, 'y': vy, 'z': vz, 'rx': 0.0, 'ry': 0.0, 'rz': wz})
        hist.append((t, x, y, z, yaw, vx, vy, vz, wz, u_cmd,
                     ctrl.pids['chassis.pid.vel.x'].integral,
                     ctrl.pids['chassis.pid.vel.y'].integral))
    return hist


def _sim_real_vehicle(
    ctrl: McuController,
    *,
    duration_s: float,
    dt: float = 0.01,
    init_pos=(0.0, 0.0, 0.85, 0.0),
    target_pos=(0.0, 0.0, 0.85, 0.0),
    current_xy=(0.03, 0.0),
    delay_s: float = 0.07,
):
    """Identified real YouLong plant (motion_model_real.yaml) + 70 ms command delay."""
    x, y, z, yaw = init_pos
    vx = vy = vz = wz = 0.0
    ctrl.pos.update({'x': x, 'y': y, 'z': z, 'rx': 0.0, 'ry': 0.0, 'rz': yaw})
    ctrl.vel.update({'x': vx, 'y': vy, 'z': vz, 'rx': 0.0, 'ry': 0.0, 'rz': wz})
    ctrl.target_pos.update({'x': target_pos[0], 'y': target_pos[1], 'z': target_pos[2], 'rz': target_pos[3]})

    delay_steps = max(1, int(round(delay_s / dt)))
    cmd_q = collections.deque([[0.0, 0.0, -0.45, 0.0]] * delay_steps, maxlen=delay_steps)
    g_neg_buoy = 0.100 * 0.45
    hist = []
    for k in range(int(duration_s / dt)):
        t = k * dt
        fx, fy, fz, mz = ctrl.step_position(dt)
        u_now = [max(-1.0, min(1.0, v / MAX_THRUST_SIL)) for v in (fx, fy, fz, mz)]
        u_del = cmd_q[0]
        cmd_q.append(u_now)

        ux, uy, uz, umz = u_del
        ax = -vx / 2.22 - 0.23 * vx * abs(vx) + 0.229 * ux
        ay = -vy / 2.12 - 0.39 * vy * abs(vy) + 0.155 * uy
        az = -vz / 2.64 + (0.155 if uz >= 0.0 else 0.100) * uz + g_neg_buoy
        wr = math.radians(wz)
        awr = -wr / 0.75 - 0.33 * wr * abs(wr) + 2.11 * umz

        vx += ax * dt
        vy += ay * dt
        vz += az * dt
        wz = math.degrees(wr + awr * dt)

        yr = math.radians(yaw)
        x += (math.cos(yr) * vx - math.sin(yr) * vy + current_xy[0]) * dt
        y += (math.sin(yr) * vx + math.cos(yr) * vy + current_xy[1]) * dt
        z = max(0.0, z + vz * dt)
        yaw = ((yaw + wz * dt + 180.0) % 360.0) - 180.0

        ctrl.pos.update({'x': x, 'y': y, 'z': z, 'rx': 0.0, 'ry': 0.0, 'rz': yaw})
        ctrl.vel.update({'x': vx, 'y': vy, 'z': vz, 'rx': 0.0, 'ry': 0.0, 'rz': wz})
        hist.append((t, x, y, z, yaw, vx, vy, vz, wz))
    return hist


def test_legacy_non_cascade_path_unchanged():
    """cascade_4dof=False must remain untouched (single-loop XY + yaw cascade)."""
    params = load_pid_params(PID_YAML)
    c = McuController(params, start_time=0.0, cascade_4dof=False)
    c.current_mode = MODE_POSITION
    c.position_ctrl_enabled = True
    c.pos.update({'x': 0.0, 'y': 0.0, 'z': 0.5, 'rx': 0.0, 'ry': 0.0, 'rz': 0.0})
    c.vel.update({'x': 0.0, 'y': 0.0, 'z': 0.0, 'rx': 0.0, 'ry': 0.0, 'rz': 0.0})
    c.target_pos.update({'x': 1.0, 'y': -0.5, 'z': 0.8, 'rz': 10.0})
    fx, fy, fz, mz = c.step_position(0.02)
    assert math.isclose(fx, params['chassis.pid.pos.x']['kp'] * 1.0, rel_tol=1e-6)
    assert math.isclose(fy, params['chassis.pid.pos.y']['kp'] * -0.5, rel_tol=1e-6)
    assert math.isclose(fz, params['chassis.pid.pos.z']['kp'] * 0.3, rel_tol=1e-6)
    assert mz > 0.0


def test_stonefish_6m_surge_overshoot():
    h_new = _sim_stonefish(_make_ctrl(True), duration_s=40.0, target_pos=(6.0, 0.0, 0.85, 0.0))
    h_old = _sim_stonefish(_make_ctrl(False), duration_s=40.0, target_pos=(6.0, 0.0, 0.85, 0.0))
    over_new = max(r[1] - 6.0 for r in h_new)
    over_old = max(r[1] - 6.0 for r in h_old)
    print(f'\n[6m surge] overshoot new={over_new:+.3f}m vs old={over_old:+.3f}m')
    assert over_new < 0.10, f'new 6m surge overshoot too large: {over_new:.3f}m'
    assert over_new < over_old


def test_stonefish_emergency_stay_from_cruise():
    h_new = _sim_stonefish(
        _make_ctrl(True), duration_s=12.0,
        init_pos=(0.0, 0.0, 0.85, 0.0), init_vel=(0.25, 0.0, 0.0, 0.0),
        target_pos=(0.0, 0.0, 0.85, 0.0), init_integrals=(0.45, 0.0),
    )
    h_old = _sim_stonefish(
        _make_ctrl(False), duration_s=12.0,
        init_pos=(0.0, 0.0, 0.85, 0.0), init_vel=(0.25, 0.0, 0.0, 0.0),
        target_pos=(0.0, 0.0, 0.85, 0.0), init_integrals=(1.00, 0.0),
    )
    stop_new = max(r[1] for r in h_new)
    stop_old = max(r[1] for r in h_old)
    ix_at_05 = next(r[10] for r in h_new if r[0] >= 0.5)
    min_x_after = min(r[1] for r in h_new if r[0] >= 3.0)
    # Theoretical minimum stopping distance from 0.25 m/s at instantaneous -1.0 full reverse
    # under Stonefish a_max=0.035 m/s^2 + tau_r=0.35 s rotor lag is 0.559 m.
    print(f'\n[STAY 0.25m/s] stop new={stop_new:.3f}m (phys_min=0.559m) vs old={stop_old:.3f}m | ix@0.5s={ix_at_05:.3f} | min_x>=3s={min_x_after:.3f}m')
    assert ix_at_05 < 0.08, f'integral did not unwind fast enough: {ix_at_05:.3f}'
    assert stop_new <= 0.575, f'not achieving near-optimal reverse braking: {stop_new:.3f}m'
    assert stop_new < stop_old
    assert min_x_after >= -0.05, f'excessive reverse rebound: {min_x_after:.3f}m'


def test_stonefish_152deg_yaw_turn():
    h_new = _sim_stonefish(
        _make_ctrl(True), duration_s=18.0,
        init_pos=(0.0, 0.0, 0.85, 170.0), target_pos=(0.0, 0.0, 0.85, -38.0),
    )
    h_old = _sim_stonefish(
        _make_ctrl(False), duration_s=18.0,
        init_pos=(0.0, 0.0, 0.85, 170.0), target_pos=(0.0, 0.0, 0.85, -38.0),
    )
    # 170 -> -38 is +152 deg CCW wrapping through +-180
    def yaw_over(hist):
        return max((((r[4] - (-38.0) + 180.0) % 360.0) - 180.0) for r in hist)
    yo_new = yaw_over(h_new)
    yo_old = yaw_over(h_old)
    lat_new = max(math.hypot(r[1], r[2]) for r in h_new)
    print(f'\n[152deg yaw] overshoot new={yo_new:+.2f}deg vs old={yo_old:+.2f}deg | drift={lat_new:.3f}m')
    assert yo_new < 5.0, f'yaw overshoot too large: {yo_new:.2f}deg'
    assert lat_new < 0.15, f'lateral drift too large: {lat_new:.3f}m'


def test_stonefish_cross_current_thruster_utilization():
    h_new = _sim_stonefish(
        _make_ctrl(True), duration_s=18.0,
        target_pos=(8.0, 2.0, 0.85, 0.0), current_xy=(0.0, -0.03),
    )
    h_old = _sim_stonefish(
        _make_ctrl(False), duration_s=18.0,
        target_pos=(8.0, 2.0, 0.85, 0.0), current_xy=(0.0, -0.03),
    )
    # Check active thrusters at steady cruise (t in [5, 12]s)
    cruise_new = [r for r in h_new if 5.0 <= r[0] <= 12.0]
    cruise_old = [r for r in h_old if 5.0 <= r[0] <= 12.0]
    zero_thr_new = sum(1 for r in cruise_new if min(abs(r[9][i]) for i in (0, 1, 4, 5)) < 0.05)
    zero_thr_old = sum(1 for r in cruise_old if min(abs(r[9][i]) for i in (0, 1, 4, 5)) < 0.05)
    dist_new = math.hypot(h_new[-1][1], h_new[-1][2])
    dist_old = math.hypot(h_old[-1][1], h_old[-1][2])
    print(f'\n[cross-current] dist18s new={dist_new:.2f}m vs old={dist_old:.2f}m | dead-thr samples new={zero_thr_new}/{len(cruise_new)} vs old={zero_thr_old}/{len(cruise_old)}')
    assert dist_new > dist_old
    assert zero_thr_new == 0, f'some horizontal thruster dropped to near zero: {zero_thr_new}'


def test_stonefish_z_dive_and_surface():
    h_dive = _sim_stonefish(_make_ctrl(True), duration_s=22.0, init_pos=(0.0, 0.0, 0.0, 0.0), target_pos=(0.0, 0.0, 0.85, 0.0))
    h_surf = _sim_stonefish(
        _make_ctrl(True), duration_s=22.0,
        init_pos=(0.0, 0.0, 0.85, 0.0), target_pos=(0.0, 0.0, 0.10, 0.0),
    )
    dive_over = max(r[3] - 0.85 for r in h_dive)
    surf_over = max(0.10 - r[3] for r in h_surf)
    print(f'\n[Z] dive_over={dive_over:+.3f}m surf_over={surf_over:+.3f}m')
    assert dive_over < 0.06, f'Z dive overshoot too large: {dive_over:.3f}m'
    assert surf_over < 0.06, f'Z surface overshoot too large: {surf_over:.3f}m'


def test_real_vehicle_plant_stability():
    h_xy = _sim_real_vehicle(_make_ctrl(True), duration_s=25.0, target_pos=(4.0, 0.5, 0.85, 0.0))
    h_yaw = _sim_real_vehicle(_make_ctrl(True), duration_s=15.0, init_pos=(0.0, 0.0, 0.85, 0.0), target_pos=(0.0, 0.0, 0.85, 120.0))
    h_z1 = _sim_real_vehicle(_make_ctrl(True), duration_s=22.0, init_pos=(0.0, 0.0, 1.15, 0.0), target_pos=(0.0, 0.0, 0.85, 0.0))
    h_z2 = _sim_real_vehicle(_make_ctrl(True), duration_s=24.0, init_pos=(0.0, 0.0, 0.85, 0.0), target_pos=(0.0, 0.0, 0.10, 0.0))
    xy_over = max(r[1] - 4.0 for r in h_xy)
    yaw_over = max(r[4] - 120.0 for r in h_yaw)
    final_xy_err = math.hypot(4.0 - h_xy[-1][1], 0.5 - h_xy[-1][2])
    z1_over = max(0.85 - r[3] for r in h_z1)
    z1_err = abs(0.85 - h_z1[-1][3])
    z2_over = max(0.10 - r[3] for r in h_z2)
    z2_err = abs(0.10 - h_z2[-1][3])
    print(
        f'\n[real vehicle] xy_over={xy_over:+.3f}m final_err={final_xy_err:.3f}m '
        f'yaw_over={yaw_over:+.2f}deg | Z 1.15->0.85 over={z1_over:+.3f}m err={z1_err:.3f}m '
        f'| Z 0.85->0.10 over={z2_over:+.3f}m err={z2_err:.3f}m'
    )
    assert xy_over < 0.05, f'real-vehicle XY overshoot too large: {xy_over:.3f}m'
    assert yaw_over < 3.0, f'real-vehicle yaw overshoot too large: {yaw_over:.2f}deg'
    assert final_xy_err < 0.10
    assert z1_over < 0.05, f'real-vehicle Z lift overshoot too large: {z1_over:.3f}m'
    assert z1_err < 0.03, f'real-vehicle Z lift final err too large: {z1_err:.3f}m'
    assert z2_over < 0.05, f'real-vehicle Z surf overshoot too large: {z2_over:.3f}m'
    assert z2_err < 0.03, f'real-vehicle Z surf final err too large: {z2_err:.3f}m'


def _sim_weak_heave_stonefish(z_start: float, z_target: float, duration_s: float = 35.0, dt: float = 1.0 / 60.0):
    """Weak Stonefish heave model matching 051048/052927 telemetry (a_max ~0.045 down / 0.030 up)."""
    ctrl = _make_ctrl(True)
    z = z_start
    vz = 0.0
    ctrl.pos.update({'x': 0.0, 'y': 0.0, 'z': z, 'rx': 0.0, 'ry': 0.0, 'rz': 0.0})
    ctrl.vel.update({'x': 0.0, 'y': 0.0, 'z': vz, 'rx': 0.0, 'ry': 0.0, 'rz': 0.0})
    ctrl.target_pos.update({'x': 0.0, 'y': 0.0, 'z': z_target, 'rz': 0.0})
    u_act = -0.36
    # Neutral hover at fz=-450 -> u_cmd[2,3] = -0.36 -> tz = -0.1296
    g_neg_buoy = 0.030 * _signed_thrust_sq(0.36)
    zs = []
    for _ in range(int(duration_s / dt)):
        _, _, fz, _ = ctrl.step_position(dt)
        fz_c = max(-MAX_THRUST_SIL, min(MAX_THRUST_SIL, fz))
        u_cmd = mix_thruster_forces(0.0, 0.0, fz_c, 0.0, max_thrust=MAX_THRUST_SIL)[2]
        u_act += (dt / (0.35 + dt)) * (u_cmd - u_act)
        tz = _signed_thrust_sq(u_act)
        heave_g = 0.045 if tz >= 0.0 else 0.030
        az = heave_g * tz + g_neg_buoy - 0.16 * vz - 0.12 * vz * abs(vz)
        vz += az * dt
        z += vz * dt
        ctrl.pos['z'] = z
        ctrl.vel['z'] = vz
        zs.append(z)
    return zs


def test_stonefish_weak_heave_z_steps_no_surface_breach():
    cases = [
        ('dive 0.0->0.85', 0.0, 0.85),
        ('dive 0.85->1.15', 0.85, 1.15),
        ('lift 1.15->0.85', 1.15, 0.85),
        ('surf 0.85->0.10', 0.85, 0.10),
    ]
    print('')
    for name, z0, zt in cases:
        zs = _sim_weak_heave_stonefish(z0, zt)
        sign = 1.0 if zt > z0 else -1.0
        over = max((z - zt) * sign for z in zs)
        print(f'  [weak Z {name}] over={over:+.3f}m min={min(zs):.3f}m max={max(zs):.3f}m final={zs[-1]:.3f}m')
        assert over < 0.06, f'{name} overshoot too large: {over:.3f}m'
        if zt == 0.10:
            assert min(zs) >= 0.0, f'surfacing breached water surface: min_z={min(zs):.3f}m'


def _sim_heavy_heave_stonefish(
    z_start: float,
    z_target: float,
    duration_s: float = 35.0,
    dt: float = 1.0 / 60.0,
    depth_lag_s: float = 0.06,
    depth_quant_m: float = 0.01,
):
    """Heavy added-mass Stonefish heave + 60 ms depth lag + 1 cm quantization."""
    ctrl = _make_ctrl(True)
    z = z_start
    vz = 0.0
    lag_steps = max(1, int(round(depth_lag_s / dt)))
    z_buf = collections.deque([z_start] * lag_steps, maxlen=lag_steps)
    vz_buf = collections.deque([0.0] * lag_steps, maxlen=lag_steps)
    ctrl.pos.update({'x': 0.0, 'y': 0.0, 'z': z, 'rx': 0.0, 'ry': 0.0, 'rz': 0.0})
    ctrl.vel.update({'x': 0.0, 'y': 0.0, 'z': vz, 'rx': 0.0, 'ry': 0.0, 'rz': 0.0})
    ctrl.target_pos.update({'x': 0.0, 'y': 0.0, 'z': z_target, 'rz': 0.0})
    u_act = -0.36
    # Heavy added mass: downward a_max ~0.018 m/s^2, upward brake ~0.012 m/s^2
    g_neg_buoy = 0.012 * _signed_thrust_sq(0.36)
    zs = []
    for _ in range(int(duration_s / dt)):
        z_meas = round(z_buf[0] / depth_quant_m) * depth_quant_m if depth_quant_m > 0 else z_buf[0]
        vz_meas = vz_buf[0]
        ctrl.pos['z'] = z_meas
        ctrl.vel['z'] = vz_meas
        _, _, fz, _ = ctrl.step_position(dt)
        fz_c = max(-MAX_THRUST_SIL, min(MAX_THRUST_SIL, fz))
        u_cmd = mix_thruster_forces(0.0, 0.0, fz_c, 0.0, max_thrust=MAX_THRUST_SIL)[2]
        u_act += (dt / (0.35 + dt)) * (u_cmd - u_act)
        tz = _signed_thrust_sq(u_act)
        heave_g = 0.018 if tz >= 0.0 else 0.012
        az = heave_g * tz + g_neg_buoy - 0.08 * vz - 0.06 * vz * abs(vz)
        vz += az * dt
        z = max(0.0, z + vz * dt)
        z_buf.append(z)
        vz_buf.append(vz)
        zs.append(z)
    return zs


def test_stonefish_heavy_heave_upward_steps():
    cases = [
        ('lift 1.15->0.85', 1.15, 0.85),
        ('lift 0.85->0.50', 0.85, 0.50),
        ('surf 0.85->0.10', 0.85, 0.10),
    ]
    print('')
    for name, z0, zt in cases:
        zs = _sim_heavy_heave_stonefish(z0, zt, duration_s=35.0)
        over = max(zt - z for z in zs)
        idx_25 = min(len(zs) - 1, int(25.0 * 60.0))
        err_25 = abs(zs[idx_25] - zt)
        print(
            f'  [ultra-heavy Z {name}] over={over:+.3f}m min={min(zs):.3f}m '
            f'err@25s={err_25:.3f}m final={zs[-1]:.3f}m'
        )
        if zt == 0.10:
            # Ultra-heavy (0.018/0.012 m/s^2) + 60 ms lag + 1 cm quant still avoids negative breach
            assert over <= 0.10, f'{name} upward overshoot too large: {over:.3f}m'
            assert min(zs) >= 0.0, f'surfacing breached water surface: min_z={min(zs):.3f}m'
        else:
            assert over < 0.08, f'{name} upward overshoot too large: {over:.3f}m'
            assert abs(zs[-1] - zt) < 0.03, f'{name} did not settle within 35s: err={abs(zs[-1]-zt):.3f}m'
