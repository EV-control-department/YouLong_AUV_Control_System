"""``/auv/odometry`` -> ``/sim/sensor/odom`` (or ``/sim/sensor/odom_raw`` when guarded).

Supports three modes (default = pure zero-overhead passthrough):

1. **Passthrough (default)**: all disturbance parameters at 0 / 1.0.
2. **Legacy random XY drift** (``xy_drift_rate_mps`` / ``scale_error`` /
   ``xy_noise_std``): adds a constant-direction XY drift and per-axis scale
   bias directly onto the true NED position.
3. **Real external SINS/DVL mode** (calibrated against 2026-11-06 vehicle data
   ``dvl_calibration_002003.json``, ``数据集说明_20261106.md``, ``prior.py``):
   - Integrates 10 Hz DVL body-frame XY velocity using the INS heading (with
     ``dvl_scale``, ``dvl_yaw_offset_deg``, Gaussian velocity noise, low-altitude
     bottom-lock hold, random dropout hold, and optional empirical
     :class:`~uv_sim.dvl_fault.DvlFaultInjector` occasional faults);
   - Quantizes depth ``z`` to 1 cm steps (``depth_quant_m``);
   - Applies independent transport lag ring buffers: ``xy_att_lag_s`` (0.18 s)
     for XY/orientation/body-XY-twist, and ``depth_lag_s`` (0.06 s) for Z.
"""

from __future__ import annotations

from collections import deque
import copy
import math
import random
import time

from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, Float32

from uv_sim import runner
from uv_sim.dvl_fault import DvlFaultConfig, DvlFaultInjector
from uv_sim.odometry import quat_to_rpy


class OdomSimNode(Node):
    def __init__(self, node_name: str = 'odom_sim', **kwargs) -> None:
        super().__init__(node_name, **kwargs)
        # Routing
        self.declare_parameter('output_topic', '/sim/sensor/odom')
        output_topic = str(self.get_parameter('output_topic').value or '/sim/sensor/odom')

        # Legacy synthetic XY drift parameters
        self.declare_parameter('xy_drift_rate_mps', 0.0)
        self.declare_parameter('scale_error', 0.0)
        self.declare_parameter('xy_noise_std', 0.0)
        self.declare_parameter('noise_seed', 0)

        # Data-calibrated real external SINS/DVL parameters
        self.declare_parameter('dvl_scale', 1.0)
        self.declare_parameter('dvl_yaw_offset_deg', 0.0)
        self.declare_parameter('dvl_rate_hz', 0.0)
        self.declare_parameter('dvl_vel_noise_std', 0.0)
        self.declare_parameter('dvl_min_altitude_m', 0.0)
        self.declare_parameter('pool_depth_m', 2.0)
        self.declare_parameter('dvl_dropout_prob', 0.0)
        self.declare_parameter('depth_quant_m', 0.0)
        self.declare_parameter('xy_att_lag_s', 0.0)
        self.declare_parameter('depth_lag_s', 0.0)

        # Empirical occasional DVL fault injector (dropout/ZOH/alt jump/false-lock spikes)
        self.declare_parameter('dvl_fault_enabled', False)
        self.declare_parameter('dvl_midwater_spike_rate_hz', 0.0)

        seed = int(self.get_parameter('noise_seed').value)
        self._drift_rate = max(0.0, float(self.get_parameter('xy_drift_rate_mps').value))
        self._scale_error = abs(float(self.get_parameter('scale_error').value))
        self._noise_std = max(0.0, float(self.get_parameter('xy_noise_std').value))

        self._dvl_scale = float(self.get_parameter('dvl_scale').value)
        self._dvl_yaw_rad = math.radians(float(self.get_parameter('dvl_yaw_offset_deg').value))
        self._dvl_cos = math.cos(self._dvl_yaw_rad)
        self._dvl_sin = math.sin(self._dvl_yaw_rad)
        self._dvl_rate_hz = max(0.0, float(self.get_parameter('dvl_rate_hz').value))
        self._dvl_period = (1.0 / self._dvl_rate_hz) if self._dvl_rate_hz > 0.0 else 0.0
        self._dvl_vel_noise = max(0.0, float(self.get_parameter('dvl_vel_noise_std').value))
        self._dvl_min_alt = max(0.0, float(self.get_parameter('dvl_min_altitude_m').value))
        self._pool_depth = float(self.get_parameter('pool_depth_m').value)
        self._dvl_dropout_prob = max(0.0, min(0.8, float(self.get_parameter('dvl_dropout_prob').value)))
        self._depth_quant = max(0.0, float(self.get_parameter('depth_quant_m').value))
        self._xy_att_lag = max(0.0, float(self.get_parameter('xy_att_lag_s').value))
        self._depth_lag = max(0.0, float(self.get_parameter('depth_lag_s').value))

        self._dvl_fault_enabled = bool(self.get_parameter('dvl_fault_enabled').value)
        mid_spike_rate = max(0.0, float(self.get_parameter('dvl_midwater_spike_rate_hz').value))
        self._fault_inj: DvlFaultInjector | None = None
        self._dvl_alt_pub = None
        self._dvl_valid_pub = None
        if self._dvl_fault_enabled:
            self._fault_inj = DvlFaultInjector(
                DvlFaultConfig(
                    enabled=True,
                    seed=707000 + seed,
                    midwater_spike_rate_hz=mid_spike_rate,
                )
            )
            self._dvl_alt_pub = self.create_publisher(Float32, '/zit6/state/dvl_altitude', 10)
            self._dvl_valid_pub = self.create_publisher(Bool, '/zit6/state/dvl_valid', 10)
            self._last_fault_log_t = 0.0

        self._ins_mode = (
            self._dvl_fault_enabled
            or abs(self._dvl_scale - 1.0) > 1e-9
            or abs(self._dvl_yaw_rad) > 1e-9
            or self._dvl_rate_hz > 0.0
            or self._dvl_vel_noise > 0.0
            or self._dvl_min_alt > 0.0
            or self._dvl_dropout_prob > 0.0
            or self._depth_quant > 0.0
            or self._xy_att_lag > 0.0
            or self._depth_lag > 0.0
        )
        self._enabled = self._ins_mode or (
            self._drift_rate > 0.0 or self._scale_error > 0.0 or self._noise_std > 0.0
        )

        self._rng = random.Random(505000 + seed)
        theta = self._rng.uniform(0.0, 2.0 * math.pi)
        self._drift_vx = self._drift_rate * math.cos(theta)
        self._drift_vy = self._drift_rate * math.sin(theta)
        self._sx = self._rng.uniform(-self._scale_error, self._scale_error) if self._scale_error > 0.0 else 0.0
        self._sy = self._rng.uniform(-self._scale_error, self._scale_error) if self._scale_error > 0.0 else 0.0

        # Legacy drift state
        self._prev_x: float | None = None
        self._prev_y: float | None = None
        self._prev_t: float | None = None
        self._drift_x = 0.0
        self._drift_y = 0.0

        # Real external SINS/DVL DR state
        self._dr_init = False
        self._dr_x = 0.0
        self._dr_y = 0.0
        self._last_dvl_t: float | None = None
        self._u_held = 0.0
        self._v_held = 0.0
        self._z_held = 0.0
        self._dvl_alt_held: float = 0.0
        self._dvl_valid_held: bool = True
        self._dvl_tick_id: int = 0
        self._last_pub_dvl_tick_id: int = -1
        # Entries: (t_s, dr_x, dr_y, orientation_copy, z_held, u_held, v_held, w_true,
        #           dvl_alt_held, dvl_valid_held, dvl_tick_id)
        self._ring: deque = deque()

        self.publisher = self.create_publisher(Odometry, output_topic, 10)
        self.create_subscription(Odometry, '/auv/odometry', self._odom_cb, 10)
        self.count = 0
        if self._ins_mode:
            self.get_logger().info(
                f"odom_sim real-INS mode -> {output_topic}: dvl_scale={self._dvl_scale:.4f}, "
                f"yaw_off={math.degrees(self._dvl_yaw_rad):+.2f} deg, "
                f"rate={self._dvl_rate_hz:.1f} Hz, vel_noise={self._dvl_vel_noise:.3f} m/s, "
                f"min_alt={self._dvl_min_alt:.2f} m, drop={self._dvl_dropout_prob:.3f}, "
                f"depth_q={self._depth_quant:.3f} m, lag_xy_att={self._xy_att_lag:.2f}s, "
                f"lag_z={self._depth_lag:.2f}s, drift={self._drift_rate:.4f} m/s, "
                f"fault_inj={self._dvl_fault_enabled} (mid_spike={mid_spike_rate:.3f} Hz)"
            )
        elif self._enabled:
            self.get_logger().info(
                f"odom_sim drift enabled -> {output_topic}: rate={self._drift_rate:.4f} m/s "
                f"(vx={self._drift_vx:.4f}, vy={self._drift_vy:.4f}), "
                f"scale=({self._sx:+.4f}, {self._sy:+.4f}), noise_std={self._noise_std:.4f} m"
            )

    def _lookup_lag(self, target_t: float):
        """Return the ring entry closest in timestamp to ``target_t``."""
        ring = self._ring
        if len(ring) == 1 or target_t >= ring[-1][0]:
            return ring[-1]
        if target_t <= ring[0][0]:
            return ring[0]
        best = ring[-1]
        best_err = abs(best[0] - target_t)
        for item in reversed(ring):
            err = abs(item[0] - target_t)
            if err <= best_err:
                best = item
                best_err = err
            elif item[0] < target_t:
                break
        return best

    def _odom_cb_ins(self, msg: Odometry, now_t: float) -> None:
        x_true = float(msg.pose.pose.position.x)
        y_true = float(msg.pose.pose.position.y)
        z_true = float(msg.pose.pose.position.z)
        q = msg.pose.pose.orientation
        _, _, yaw = quat_to_rpy(float(q.x), float(q.y), float(q.z), float(q.w))
        u_true = float(msg.twist.twist.linear.x)
        v_true = float(msg.twist.twist.linear.y)
        w_true = float(msg.twist.twist.linear.z)

        if not self._dr_init:
            self._dr_init = True
            self._dr_x = x_true
            self._dr_y = y_true
            self._prev_t = now_t
            self._last_dvl_t = now_t - self._dvl_period
            self._z_held = (
                round(z_true / self._depth_quant) * self._depth_quant
                if self._depth_quant > 0.0 else z_true
            )

        dt = max(0.0, min(0.5, now_t - (self._prev_t if self._prev_t is not None else now_t)))
        self._prev_t = now_t

        dvl_due = (
            self._dvl_period <= 0.0
            or self._last_dvl_t is None
            or (now_t - self._last_dvl_t) >= self._dvl_period - 1e-6
        )
        if dvl_due:
            self._last_dvl_t = now_t
            self._dvl_tick_id += 1
            alt = self._pool_depth - z_true
            alt_lost = self._dvl_min_alt > 0.0 and alt < self._dvl_min_alt
            dropped = (
                not self._dvl_fault_enabled
                and self._dvl_dropout_prob > 0.0
                and self._rng.random() < self._dvl_dropout_prob
            )
            if self._fault_inj is not None:
                u_rot = self._dvl_cos * u_true - self._dvl_sin * v_true
                v_rot = self._dvl_sin * u_true + self._dvl_cos * v_true
                nu = self._rng.gauss(0.0, self._dvl_vel_noise) if self._dvl_vel_noise > 0.0 else 0.0
                nv = self._rng.gauss(0.0, self._dvl_vel_noise) if self._dvl_vel_noise > 0.0 else 0.0
                u_clean = u_rot * self._dvl_scale + nu
                v_clean = v_rot * self._dvl_scale + nv
                fout = self._fault_inj.step(now_t, (u_clean, v_clean, w_true), max(0.0, alt), not alt_lost)
                self._u_held = fout.velocity[0]
                self._v_held = fout.velocity[1]
                self._dvl_alt_held = float(fout.altitude)
                self._dvl_valid_held = bool(fout.velocity_valid)
                if now_t - self._last_fault_log_t >= 10.0:
                    self._last_fault_log_t = now_t
                    self.get_logger().info(
                        f"[DvlFault stats] frames={self._fault_inj.total_frames} "
                        f"dropouts={self._fault_inj.dropout_events} "
                        f"drop_frames={self._fault_inj.dropout_frames} "
                        f"false_lock_spikes={self._fault_inj.false_lock_spikes} "
                        f"rec_spikes={self._fault_inj.recovery_spikes}"
                    )
            else:
                if not (alt_lost or dropped):
                    u_rot = self._dvl_cos * u_true - self._dvl_sin * v_true
                    v_rot = self._dvl_sin * u_true + self._dvl_cos * v_true
                    nu = self._rng.gauss(0.0, self._dvl_vel_noise) if self._dvl_vel_noise > 0.0 else 0.0
                    nv = self._rng.gauss(0.0, self._dvl_vel_noise) if self._dvl_vel_noise > 0.0 else 0.0
                    self._u_held = u_rot * self._dvl_scale + nu
                    self._v_held = v_rot * self._dvl_scale + nv
                self._dvl_alt_held = max(0.0, alt)
                self._dvl_valid_held = not (alt_lost or dropped)
            self._z_held = (
                round(z_true / self._depth_quant) * self._depth_quant
                if self._depth_quant > 0.0 else z_true
            )

        cy, sy = math.cos(yaw), math.sin(yaw)
        self._dr_x += (cy * self._u_held - sy * self._v_held + self._drift_vx) * dt
        self._dr_y += (sy * self._u_held + cy * self._v_held + self._drift_vy) * dt

        ori_copy = copy.deepcopy(q)
        self._ring.append((
            now_t, self._dr_x, self._dr_y, ori_copy,
            self._z_held, self._u_held, self._v_held, w_true,
            self._dvl_alt_held, self._dvl_valid_held, self._dvl_tick_id,
        ))
        keep_after = now_t - max(2.0, self._xy_att_lag + 0.5, self._depth_lag + 0.5)
        while len(self._ring) > 1 and self._ring[0][0] < keep_after:
            self._ring.popleft()

        s_xy = self._lookup_lag(now_t - self._xy_att_lag) if self._xy_att_lag > 0.0 else self._ring[-1]
        s_z = self._lookup_lag(now_t - self._depth_lag) if self._depth_lag > 0.0 else self._ring[-1]

        out = copy.deepcopy(msg)
        out.pose.pose.position.x = s_xy[1]
        out.pose.pose.position.y = s_xy[2]
        out.pose.pose.orientation = copy.deepcopy(s_xy[3])
        out.pose.pose.position.z = s_z[4]
        out.twist.twist.linear.x = s_xy[5]
        out.twist.twist.linear.y = s_xy[6]
        out.twist.twist.linear.z = s_z[7]
        if (
            self._dvl_alt_pub is not None
            and self._dvl_valid_pub is not None
            and s_xy[10] != self._last_pub_dvl_tick_id
        ):
            self._last_pub_dvl_tick_id = s_xy[10]
            self._dvl_alt_pub.publish(Float32(data=float(s_xy[8])))
            self._dvl_valid_pub.publish(Bool(data=bool(s_xy[9])))
        self.publisher.publish(out)
        self.count += 1

    def _odom_cb(self, msg: Odometry) -> None:
        if not self._enabled:
            self.publisher.publish(msg)
            self.count += 1
            return

        stamp_t = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        now_t = stamp_t if stamp_t > 0.0 else time.monotonic()

        if self._ins_mode:
            self._odom_cb_ins(msg, now_t)
            return

        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        if self._prev_x is not None and self._prev_y is not None and self._prev_t is not None:
            dt = max(0.0, min(0.5, now_t - self._prev_t))
            dx = x - self._prev_x
            dy = y - self._prev_y
            self._drift_x += self._sx * dx + self._drift_vx * dt
            self._drift_y += self._sy * dy + self._drift_vy * dt
        self._prev_x = x
        self._prev_y = y
        self._prev_t = now_t

        out = copy.deepcopy(msg)
        nx = self._rng.gauss(0.0, self._noise_std) if self._noise_std > 0.0 else 0.0
        ny = self._rng.gauss(0.0, self._noise_std) if self._noise_std > 0.0 else 0.0
        out.pose.pose.position.x = x + self._drift_x + nx
        out.pose.pose.position.y = y + self._drift_y + ny
        self.publisher.publish(out)
        self.count += 1


def main(args=None) -> int:
    return runner.run(OdomSimNode, args)


if __name__ == "__main__":
    raise SystemExit(main())
