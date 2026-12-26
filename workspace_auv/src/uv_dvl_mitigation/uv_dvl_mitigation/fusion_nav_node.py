"""Standalone fusion_nav ROS 2 node consuming nav_sim/odom_raw + down_cam + IMU.

Supports two modes:
- **Standalone / sidecar** (default ``closed_loop_odom=false``): subscribes to
  ``/zit6/state/{pos,vel,dvl_altitude,dvl_valid}`` + ``/auv/down_cam/{left,right}``
  and publishes ``/nav_opt/{pos,vel,dvl_valid,vision_valid,source}``.
- **Closed-loop guard** (``closed_loop_odom=true``): subscribes to
  ``/sim/sensor/odom_raw`` + ``/zit6/state/{dvl_altitude,dvl_valid}`` +
  ``/sim/sensor/imu`` + ``/auv/down_cam/stitched/compressed`` and publishes
  guarded ``nav_msgs/Odometry`` straight onto ``/sim/sensor/odom`` (plus
  ``/nav_opt/*`` and periodic ``[S5LightGuard stats]`` logs).
"""

from __future__ import annotations

from collections import Counter
import copy
import math
import time

import cv2
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image, Imu
from std_msgs.msg import Bool, Float32, Float32MultiArray, String

from uv_dvl_mitigation.estimators import (
    CameraIntrinsics,
    Observation,
    S0Baseline,
    S1GatingOnly,
    S2OpticalFlow,
    S3StereoVio,
    S4HybridFusion,
    S5LightGuard,
)
from uv_dvl_mitigation.estimators.base import default_seabed_mask


_ESTIMATORS = {
    "s0": S0Baseline,
    "s1": S1GatingOnly,
    "s2": S2OpticalFlow,
    "s3": S3StereoVio,
    "s4": S4HybridFusion,
    "s5": S5LightGuard,
    "light_guard": S5LightGuard,
}


def _quat_to_rpy(x: float, y: float, z: float, w: float) -> tuple[float, float, float]:
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (w * y - z * x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


class FusionNavNode(Node):
    def __init__(self) -> None:
        super().__init__("fusion_nav")

        self.declare_parameter("estimator", "s5")
        self.declare_parameter("closed_loop_odom", False)
        self.declare_parameter("image_width", 480)
        self.declare_parameter("image_height", 270)
        self.declare_parameter("hfov_deg", 87.19)
        self.declare_parameter("baseline_m", 0.10)
        self.declare_parameter("use_roi_mask", True)

        est_key = str(self.get_parameter("estimator").value).lower()
        if est_key not in _ESTIMATORS:
            raise ValueError(f"Unknown estimator {est_key!r}; choose from {list(_ESTIMATORS)}")
        self._closed_loop = bool(self.get_parameter("closed_loop_odom").value)
        if self._closed_loop and est_key in ("s5", "light_guard"):
            self.estimator = S5LightGuard(
                nav_gap_timeout_s=0.25,
                of_cross_check_max_age_s=0.25,
                of_cross_check_max_streak=6,
            )
        else:
            self.estimator = _ESTIMATORS[est_key]()

        self.target_w = int(self.get_parameter("image_width").value)
        self.target_h = int(self.get_parameter("image_height").value)
        hfov_deg = float(self.get_parameter("hfov_deg").value)
        baseline_m = float(self.get_parameter("baseline_m").value)
        fx = (self.target_w / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
        self.intrinsics = CameraIntrinsics(
            fx=fx,
            fy=fx,
            cx=self.target_w / 2.0,
            cy=self.target_h / 2.0,
            baseline_m=baseline_m,
        )
        self.use_roi_mask = bool(self.get_parameter("use_roi_mask").value)
        self.roi_mask = default_seabed_mask((self.target_h, self.target_w)) if self.use_roi_mask else None
        self.bridge = CvBridge()

        # Latest cached inputs
        self._pos = [0.0] * 6
        self._vel = [0.0] * 6
        self._dvl_alt: float = -1.0
        self._dvl_valid: bool = False
        self._imu_acc = (0.0, 0.0, 0.0)
        self._imu_gyro = (0.0, 0.0, 0.0)
        self._left_gray: np.ndarray | None = None
        self._right_gray: np.ndarray | None = None
        self._has_dvl = False
        self._dvl_seq = 0
        self._last_consumed_dvl_seq = 0
        self._last_dvl_mono: float | None = None
        self._t0 = time.monotonic()

        # Closed-loop state & stats
        self._spawn_xy: tuple[float, float] | None = None
        self._stat_total = 0
        self._stat_rejected = 0
        self._stat_down_frames = 0
        self._stat_sources: Counter = Counter()
        self._last_stat_log = time.monotonic()

        # Common sensor subscriptions
        self.create_subscription(Float32, "/zit6/state/dvl_altitude", self._alt_cb, 10)
        self.create_subscription(Bool, "/zit6/state/dvl_valid", self._valid_cb, 10)
        self.create_subscription(Imu, "/sim/sensor/imu", self._imu_cb, 10)

        # Publishers
        self._pos_pub = self.create_publisher(Float32MultiArray, "/nav_opt/pos", 10)
        self._vel_pub = self.create_publisher(Float32MultiArray, "/nav_opt/vel", 10)
        self._dvl_valid_pub = self.create_publisher(Bool, "/nav_opt/dvl_valid", 10)
        self._vis_valid_pub = self.create_publisher(Bool, "/nav_opt/vision_valid", 10)
        self._src_pub = self.create_publisher(String, "/nav_opt/source", 10)

        if self._closed_loop:
            self._odom_pub = self.create_publisher(Odometry, "/sim/sensor/odom", 10)
            self.create_subscription(Odometry, "/sim/sensor/odom_raw", self._odom_raw_cb, 10)
            compressed_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.create_subscription(
                CompressedImage,
                "/auv/down_cam/stitched/compressed",
                self._down_stitched_cb,
                compressed_qos,
            )
            self.get_logger().info(
                f"fusion_nav CLOSED-LOOP started: estimator={self.estimator.name} "
                f"(/sim/sensor/odom_raw -> /sim/sensor/odom, roi_mask={self.use_roi_mask})"
            )
        else:
            self._odom_pub = None
            self.create_subscription(Float32MultiArray, "/zit6/state/pos", self._pos_cb, 10)
            self.create_subscription(Float32MultiArray, "/zit6/state/vel", self._vel_cb, 10)
            self.create_subscription(Image, "/auv/down_cam/left", self._left_cb, 5)
            self.create_subscription(Image, "/auv/down_cam/right", self._right_cb, 5)
            self.create_timer(0.05, self._tick)  # 20 Hz fusion output
            self.get_logger().info(
                f"fusion_nav started: estimator={self.estimator.name}, "
                f"roi_mask={self.use_roi_mask}, img={self.target_w}x{self.target_h}"
            )

    def _pos_cb(self, msg: Float32MultiArray) -> None:
        if len(msg.data) >= 6:
            self._pos = list(msg.data[:6])

    def _vel_cb(self, msg: Float32MultiArray) -> None:
        if len(msg.data) >= 6:
            self._vel = list(msg.data[:6])

    def _alt_cb(self, msg: Float32) -> None:
        self._dvl_alt = float(msg.data)
        self._has_dvl = True
        self._dvl_seq += 1
        self._last_dvl_mono = time.monotonic()

    def _valid_cb(self, msg: Bool) -> None:
        self._dvl_valid = bool(msg.data)

    def _imu_cb(self, msg: Imu) -> None:
        ax = max(-0.5, min(0.5, float(msg.linear_acceleration.x)))
        ay = max(-0.5, min(0.5, float(msg.linear_acceleration.y)))
        self._imu_acc = (0.0 if abs(ax) > 0.35 else ax, 0.0 if abs(ay) > 0.35 else ay, 0.0)
        self._imu_gyro = (
            float(msg.angular_velocity.x),
            float(msg.angular_velocity.y),
            float(msg.angular_velocity.z),
        )

    def _left_cb(self, msg: Image) -> None:
        gray = self.bridge.imgmsg_to_cv2(msg, "mono8")
        self._left_gray = cv2.resize(gray, (self.target_w, self.target_h), interpolation=cv2.INTER_AREA)

    def _right_cb(self, msg: Image) -> None:
        gray = self.bridge.imgmsg_to_cv2(msg, "mono8")
        self._right_gray = cv2.resize(gray, (self.target_w, self.target_h), interpolation=cv2.INTER_AREA)

    def _down_stitched_cb(self, msg: CompressedImage) -> None:
        try:
            arr = np.frombuffer(msg.data, dtype=np.uint8)
            bgr = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if bgr is None or bgr.size == 0:
                return
            gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
            half = gray.shape[1] // 2
            if half < 16:
                return
            self._left_gray = cv2.resize(gray[:, :half], (self.target_w, self.target_h), interpolation=cv2.INTER_AREA)
            self._right_gray = cv2.resize(gray[:, half:], (self.target_w, self.target_h), interpolation=cv2.INTER_AREA)
            self._stat_down_frames += 1
        except Exception:
            pass

    def _record_stats(self, source: str, rejected: bool) -> None:
        self._stat_total += 1
        if rejected:
            self._stat_rejected += 1
        self._stat_sources[source] += 1
        now_m = time.monotonic()
        if now_m - self._last_stat_log >= 10.0:
            self._last_stat_log = now_m
            top = dict(self._stat_sources.most_common(6))
            self.get_logger().info(
                f"[S5LightGuard stats] total={self._stat_total} "
                f"rejected={self._stat_rejected} down_frames={self._stat_down_frames} "
                f"sources={top}"
            )

    def _odom_raw_cb(self, msg: Odometry) -> None:
        if self._odom_pub is None:
            return
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        z = float(msg.pose.pose.position.z)
        if self._spawn_xy is None:
            self._spawn_xy = (x, y)

        # Pass through unchanged before first DVL altitude packet so START never starves
        if not self._has_dvl:
            self._odom_pub.publish(msg)
            return

        q = msg.pose.pose.orientation
        roll, pitch, yaw = _quat_to_rpy(float(q.x), float(q.y), float(q.z), float(q.w))
        vx = float(msg.twist.twist.linear.x)
        vy = float(msg.twist.twist.linear.y)
        vz = float(msg.twist.twist.linear.z)
        stamp_t = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        t_s = stamp_t if stamp_t > 0.0 else (time.monotonic() - self._t0)
        new_dvl = self._dvl_seq != self._last_consumed_dvl_seq
        if new_dvl:
            self._last_consumed_dvl_seq = self._dvl_seq

        left_gray = self._left_gray
        right_gray = self._right_gray
        self._left_gray = None
        self._right_gray = None

        obs = Observation(
            t_s=t_s,
            dvl_vel_body=(vx, vy, vz),
            dvl_altitude_m=self._dvl_alt,
            dvl_valid=self._dvl_valid,
            imu_acc_body=self._imu_acc,
            imu_gyro_body=self._imu_gyro,
            yaw_rad=yaw,
            roll_rad=roll,
            pitch_rad=pitch,
            depth_m=z,
            has_dvl=new_dvl,
            down_left_gray=left_gray,
            down_right_gray=right_gray,
            roi_mask=self.roi_mask,
            intrinsics=self.intrinsics,
        )
        est = self.estimator.step(obs)
        vis_valid = bool(est.extra.get("vision_valid", 0.0) >= 0.5)
        self._record_stats(est.source, est.rejected_dvl)

        out = copy.deepcopy(msg)
        sx, sy = self._spawn_xy
        out.pose.pose.position.x = sx + float(est.pos_world[0])
        out.pose.pose.position.y = sy + float(est.pos_world[1])
        out.twist.twist.linear.x = float(est.vel_body[0])
        out.twist.twist.linear.y = float(est.vel_body[1])
        self._odom_pub.publish(out)

        self._pos_pub.publish(
            Float32MultiArray(
                data=[
                    out.pose.pose.position.x,
                    out.pose.pose.position.y,
                    z,
                    math.degrees(roll),
                    math.degrees(pitch),
                    math.degrees(yaw),
                ]
            )
        )
        self._vel_pub.publish(
            Float32MultiArray(
                data=[est.vel_body[0], est.vel_body[1], vz, self._imu_gyro[0], self._imu_gyro[1], self._imu_gyro[2]]
            )
        )
        self._dvl_valid_pub.publish(Bool(data=not est.rejected_dvl))
        self._vis_valid_pub.publish(Bool(data=vis_valid))
        self._src_pub.publish(String(data=est.source))

    def _tick(self) -> None:
        if not self._has_dvl:
            return
        now_mono = time.monotonic()
        t_s = now_mono - self._t0
        dvl_fresh = self._last_dvl_mono is not None and (now_mono - self._last_dvl_mono) <= 0.15
        left_gray = self._left_gray
        right_gray = self._right_gray
        self._left_gray = None
        self._right_gray = None
        obs = Observation(
            t_s=t_s,
            dvl_vel_body=(self._vel[0], self._vel[1], self._vel[2]),
            dvl_altitude_m=self._dvl_alt,
            dvl_valid=self._dvl_valid,
            imu_acc_body=self._imu_acc,
            imu_gyro_body=self._imu_gyro,
            yaw_rad=math.radians(self._pos[5]),
            roll_rad=math.radians(self._pos[3]),
            pitch_rad=math.radians(self._pos[4]),
            depth_m=float(self._pos[2]),
            has_dvl=dvl_fresh,
            down_left_gray=left_gray,
            down_right_gray=right_gray,
            roi_mask=self.roi_mask,
            intrinsics=self.intrinsics,
        )
        est = self.estimator.step(obs)
        vis_valid = bool(est.extra.get("vision_valid", 0.0) >= 0.5)

        self._pos_pub.publish(
            Float32MultiArray(
                data=[est.pos_world[0], est.pos_world[1], self._pos[2], self._pos[3], self._pos[4], self._pos[5]]
            )
        )
        self._vel_pub.publish(
            Float32MultiArray(
                data=[est.vel_body[0], est.vel_body[1], est.vel_body[2], self._imu_gyro[0], self._imu_gyro[1], self._imu_gyro[2]]
            )
        )
        self._dvl_valid_pub.publish(Bool(data=not est.rejected_dvl))
        self._vis_valid_pub.publish(Bool(data=vis_valid))
        self._src_pub.publish(String(data=est.source))


def main(args=None) -> int:
    rclpy.init(args=args)
    node = FusionNavNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
