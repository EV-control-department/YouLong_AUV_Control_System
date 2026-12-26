"""``/auv/odometry`` -> ``/sim/sensor/odom`` (the simulation sensor namespace).

Why a relay instead of letting consumers read ``/auv/odometry`` directly: the
``/sim/sensor/*`` topics are *ours*.  The engine's namespace is whatever
Stonefish happens to publish (and would change if the scene or the engine
changed); the stack's namespace is a contract we own, it is where the frame
decoding is applied once, and it is what the AQUA-SLAM port (T6) will consume.

Pure passthrough -- the message, its ``header`` (``world_ned`` pose, ``dynamics``
child frame) and its body-frame twist are forwarded unchanged, because T1's
verification and ``docs/frames/frame_convention.md`` describe exactly that
message.  Timestamps are **not** re-stamped: the extra hop must not fake new
samples (that is what made the pre-T5 image-rate measurements inconsistent).
"""

from __future__ import annotations

import copy
import math
import random
import time

from nav_msgs.msg import Odometry
from rclpy.node import Node

from uv_sim import runner


class OdomSimNode(Node):
    def __init__(self, node_name: str = 'odom_sim', **kwargs) -> None:
        super().__init__(node_name, **kwargs)
        self.declare_parameter('xy_drift_rate_mps', 0.0)
        self.declare_parameter('scale_error', 0.0)
        self.declare_parameter('xy_noise_std', 0.0)
        self.declare_parameter('noise_seed', 0)

        self._drift_rate = max(0.0, float(self.get_parameter('xy_drift_rate_mps').value))
        self._scale_error = abs(float(self.get_parameter('scale_error').value))
        self._noise_std = max(0.0, float(self.get_parameter('xy_noise_std').value))
        self._enabled = (
            self._drift_rate > 0.0 or self._scale_error > 0.0 or self._noise_std > 0.0
        )
        self._rng = random.Random(505000 + int(self.get_parameter('noise_seed').value))
        theta = self._rng.uniform(0.0, 2.0 * math.pi)
        self._drift_vx = self._drift_rate * math.cos(theta)
        self._drift_vy = self._drift_rate * math.sin(theta)
        self._sx = self._rng.uniform(-self._scale_error, self._scale_error) if self._scale_error > 0.0 else 0.0
        self._sy = self._rng.uniform(-self._scale_error, self._scale_error) if self._scale_error > 0.0 else 0.0
        self._prev_x: float | None = None
        self._prev_y: float | None = None
        self._prev_t: float | None = None
        self._drift_x = 0.0
        self._drift_y = 0.0

        self.publisher = self.create_publisher(Odometry, '/sim/sensor/odom', 10)
        self.create_subscription(Odometry, '/auv/odometry', self._odom_cb, 10)
        self.count = 0
        if self._enabled:
            self.get_logger().info(
                f"odom_sim drift enabled: rate={self._drift_rate:.4f} m/s "
                f"(vx={self._drift_vx:.4f}, vy={self._drift_vy:.4f}), "
                f"scale=({self._sx:+.4f}, {self._sy:+.4f}), noise_std={self._noise_std:.4f} m"
            )

    def _odom_cb(self, msg: Odometry) -> None:
        if not self._enabled:
            self.publisher.publish(msg)
            self.count += 1
            return

        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        stamp_t = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        now_t = stamp_t if stamp_t > 0.0 else time.monotonic()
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
