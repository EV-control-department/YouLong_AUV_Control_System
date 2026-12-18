"""SIL counterpart of MotionContext's raw navigation and yaw-only home."""
import math

from zit6_interfaces.msg import ZitOdom

AXES = ('x', 'y', 'z', 'rx', 'ry', 'rz')


def to_wire(values):
    return [float(values[k]) if i < 3 else math.radians(values[k])
            for i, k in enumerate(AXES)]


class Navigation:
    def __init__(self):
        self.raw = None
        self.sample_time = None
        self.origin = None
        self.generation = 0
        self.twist = [0.0] * 6

    def update(self, controller, now):
        pose, twist = to_wire(controller.pos), to_wire(controller.vel)
        if not all(map(math.isfinite, pose + twist)):
            self.sample_time = None
            controller.current_pose_ready = False
            return
        self.raw, self.twist, self.sample_time = pose, twist, now
        self.apply_frame(controller)

    def apply_frame(self, controller):
        p = self.raw.copy()
        if self.origin is not None:
            x, y, z, _, _, yaw = self.origin
            dx, dy = p[0] - x, p[1] - y
            c, s = math.cos(yaw), math.sin(yaw)
            p[:3] = [c*dx + s*dy, -s*dx + c*dy, p[2] - z]
            p[5] = math.remainder(p[5] - yaw, math.tau)
        self.pose = p
        controller.pos.update(zip(AXES, p[:3] + list(map(math.degrees, p[3:]))))

    def fresh(self, now, limit=10.0):
        return self.sample_time is not None and 0 <= now - self.sample_time <= limit

    def set_origin(self, controller, now, response):
        if controller.armed:
            response.message = 'setorigin requires disarmed state'
        elif not self.fresh(now, 0.2):
            response.message = 'navigation or absolute depth invalid/stale'
        else:
            self.origin = self.raw[:3] + [0.0, 0.0, self.raw[5]]
            self.generation = (self.generation + 1) & 0xffffffff or 1
            self.apply_frame(controller)
            response.success = True
            response.message = 'ok'
            response.origin_nav = self.origin
            response.origin_generation = self.generation
            response.nav_timestamp_ms = self.timestamp
        return response

    @property
    def timestamp(self):
        return int((self.sample_time or 0) * 1000) & 0xffffffff

    def snapshot(self, now):
        msg = ZitOdom()
        if self.raw is not None:
            msg.pose_odom = self.pose
            msg.twist_body = self.twist
        msg.nav_timestamp_ms = self.timestamp
        msg.nav_valid = self.fresh(now)
        msg.origin_initialized = self.origin is not None
        msg.origin_generation = self.generation
        return msg
