"""Camera relay: Stonefish's four image topics -> the stack's ``/auv/*_cam/*``.

Two jobs, one node:

1. **Per-eye republish.**  ``/sim/{front,down}_cam/{left,right}/image_color`` go
   out unchanged as ``/auv/{front,down}_cam/{left,right}``.  Same message, same
   stamp: re-stamping would fake new samples (which is how the pre-T5 image-rate
   measurements became inconsistent, see ``workspace_sim/stonefish_notes.md``).
2. **Horizontal stitch.**  ``/auv/{front,down}_cam/stitched`` is the left+right
   pair hstacked (``2 x 单目宽``), which is what ``vision`` subscribes to in
   ``sim_mode``.

The stitch runs on a 100 Hz timer with a **dirty flag**, not inside the image
callbacks: before T5 both the left and the right callback stitched and published,
so every frame pair produced two identical stitched images (≈19 Hz for a ≈9.5 Hz
per-eye stream).  Now each new frame produces at most one stitch, so the *unique*
frame rate is unchanged while the stitching CPU and the topic rate are halved.
That is an intentional rate change on an existing topic -- names and types are
untouched (A5-2) -- and it is recorded in the devlog section 9.

``log_rates:=true`` prints a 1 Hz writer-side counter for all six published topics.
That is the second half of the camera-rate measurement problem: a Python
subscriber on a large RELIABLE image topic undercounts badly, so the number to
trust is the count on the publishing side (this log) or the minimum stamp interval.
"""

from __future__ import annotations

import array
import math
import random
import cv2
import numpy as np
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image

from uv_sim import runner
from uv_sim.underwater_optics import UnderwaterOpticsFilter

#: Stitch timer: fast enough that the camera frame rate is the limit, not this.
RELAY_PERIOD_SECONDS = 0.01
RATE_LOG_PERIOD_SECONDS = 1.0
#: Maximum allowed timestamp skew between left and right eyes for a synced stitch.
#: Real hardware stereo cameras capture both sensors simultaneously on one ISP chip;
#: in Stonefish, sequential OpenGL readback of two 1920x1080 cameras can introduce
#: 30-80ms skew under load (or 2x speed), so 0.12s prevents ping-pong drop deadlocks
#: while still rejecting stale multi-frame desyncs.
MAX_PAIR_STAMP_DIFF_SECONDS = 0.12

#: The two stereo pairs and their frame keys.
PAIRS = ('front', 'down')


def _stamp_seconds(msg: Image) -> float:
    return float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9


class CameraRelayNode(Node):
    def __init__(self, node_name: str = 'camera_relay', **kwargs) -> None:
        super().__init__(node_name, **kwargs)

        self.declare_parameter('log_rates', False)
        self._log_rates = bool(self.get_parameter('log_rates').value)
        # Per-eye output width in pixels for stitched images (0 = keep native size).
        # Setting 640 produces 1280x480 (front) / 1280x360 (down), matching YOLO imgsz=640
        # and cutting raw ROS 2 Image bandwidth by 4x (front) / 9x (down).
        self.declare_parameter('output_eye_width', 0)
        self._output_eye_width = max(0, int(self.get_parameter('output_eye_width').value))
        # Rate cap for stitched outputs in Hz (0 = unlimited).
        self.declare_parameter('max_stitched_fps', 0.0)
        self._max_stitched_fps = max(0.0, float(self.get_parameter('max_stitched_fps').value))
        self._last_stitched_pub: dict[str, float] = {}
        # Whether to republish the four individual /auv/*_cam/{left,right} topics.
        self.declare_parameter('publish_per_eye', True)
        self._publish_per_eye = bool(self.get_parameter('publish_per_eye').value)
        # Whether to publish uncompressed /auv/*_cam/stitched (Image).
        self.declare_parameter('publish_raw_stitched', True)
        self._publish_raw_stitched = bool(self.get_parameter('publish_raw_stitched').value)
        # Whether to publish JPEG /auv/*_cam/stitched/compressed (CompressedImage).
        # Cuts per-frame Wi-Fi payload from ~1.84 MB (1260 UDP frags) to ~60-100 KB.
        self.declare_parameter('publish_compressed', False)
        self._publish_compressed = bool(self.get_parameter('publish_compressed').value)
        self.declare_parameter('jpeg_quality', 75)
        self._jpeg_quality = max(10, min(95, int(self.get_parameter('jpeg_quality').value)))
        # Natural-light underwater optical degradation preset ('clean' = no-op).
        self.declare_parameter('optical_preset', 'clean')
        self.declare_parameter('sun_azimuth_deg', 30.0)
        self.declare_parameter('sun_elevation_deg', 65.0)
        self.declare_parameter('optical_seed', 0)
        self.declare_parameter('frame_drop_prob', 0.0)
        self._frame_drop_prob = max(0.0, min(0.8, float(self.get_parameter('frame_drop_prob').value)))
        self._drop_rng = random.Random(303000 + int(self.get_parameter('optical_seed').value))
        self._optics = UnderwaterOpticsFilter(
            str(self.get_parameter('optical_preset').value),
            sun_azimuth_deg=float(self.get_parameter('sun_azimuth_deg').value),
            sun_elevation_deg=float(self.get_parameter('sun_elevation_deg').value),
            seed=int(self.get_parameter('optical_seed').value),
        )
        self._robot_yaw_deg = 0.0
        self._robot_yaw_rate_rad_s = 0.0
        if self._optics.enabled:
            self.get_logger().info(
                f"camera_relay underwater optics enabled: preset={self._optics.profile.name}, "
                f"sun=(az={self._optics.sun_azimuth_deg:.1f}°, el={self._optics.sun_elevation_deg:.1f}°), "
                f"caustics={self._optics.profile.caustics_strength:.2f}, "
                f"glare={self._optics.profile.glare_strength:.2f}"
            )

        self.bridge = CvBridge()
        self._frames: dict[str, Image | None] = {
            'front_left': None, 'front_right': None,
            'down_left': None, 'down_right': None,
        }
        self._fresh_eyes: set[str] = set()
        self._counts: dict[str, int] = {}
        self._last_rate_log = self._now_seconds()

        # Publishers: the per-eye images keep the engine's frame, the stitched one
        # carries the left image's header (left is the reference eye).
        self.front_rect_left_pub = self.create_publisher(Image, "/auv/front_cam/left", 10)
        self.front_rect_right_pub = self.create_publisher(Image, "/auv/front_cam/right", 10)
        self.down_rect_left_pub = self.create_publisher(Image, "/auv/down_cam/left", 10)
        self.down_rect_right_pub = self.create_publisher(Image, "/auv/down_cam/right", 10)
        self.front_rect_pub = self.create_publisher(Image, "/auv/front_cam/stitched", 10)
        self.down_rect_pub = self.create_publisher(Image, "/auv/down_cam/stitched", 10)
        compressed_qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.front_compressed_pub = self.create_publisher(
            CompressedImage, "/auv/front_cam/stitched/compressed", compressed_qos)
        self.down_compressed_pub = self.create_publisher(
            CompressedImage, "/auv/down_cam/stitched/compressed", compressed_qos)

        # Subscriptions: literal topic strings on purpose (the docs contract
        # checker matches them in the AST, so an f-string would hide them).
        self.create_subscription(
            Image, "/sim/front_cam/left/image_color", self._front_left_img_cb, 10)
        self.create_subscription(
            Image, "/sim/front_cam/right/image_color", self._front_right_img_cb, 10)
        self.create_subscription(
            Image, "/sim/down_cam/left/image_color", self._down_left_img_cb, 10)
        self.create_subscription(
            Image, "/sim/down_cam/right/image_color", self._down_right_img_cb, 10)
        if self._optics.enabled:
            self.create_subscription(
                Odometry, "/sim/sensor/odom", self._odom_cb, 10)

        self.create_timer(RELAY_PERIOD_SECONDS, self._relay_tick)
        if self._log_rates:
            self.create_timer(RATE_LOG_PERIOD_SECONDS, self._log_publish_rates)

    # ── inputs ──────────────────────────────────────────────────────────────

    def _odom_cb(self, msg: Odometry) -> None:
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self._robot_yaw_deg = math.degrees(math.atan2(siny, cosy))
        self._robot_yaw_rate_rad_s = float(msg.twist.twist.angular.z)

    def _front_left_img_cb(self, msg: Image) -> None:
        if self._publish_per_eye:
            self._publish_image(self.front_rect_left_pub, '/auv/front_cam/left', msg)
        self._note_frame('front_left', 'front', msg)

    def _front_right_img_cb(self, msg: Image) -> None:
        if self._publish_per_eye:
            self._publish_image(self.front_rect_right_pub, '/auv/front_cam/right', msg)
        self._note_frame('front_right', 'front', msg)

    def _down_left_img_cb(self, msg: Image) -> None:
        if self._publish_per_eye:
            self._publish_image(self.down_rect_left_pub, '/auv/down_cam/left', msg)
        self._note_frame('down_left', 'down', msg)

    def _down_right_img_cb(self, msg: Image) -> None:
        if self._publish_per_eye:
            self._publish_image(self.down_rect_right_pub, '/auv/down_cam/right', msg)
        self._note_frame('down_right', 'down', msg)

    def _note_frame(self, key: str, pair: str, msg: Image) -> None:
        del pair
        self._frames[key] = msg
        self._fresh_eyes.add(key)

    # ── output ──────────────────────────────────────────────────────────────

    def _relay_tick(self) -> None:
        """Stitch a pair only when BOTH eyes have delivered a fresh, synced frame."""
        for pair in PAIRS:
            lkey = f'{pair}_left'
            rkey = f'{pair}_right'
            if lkey in self._fresh_eyes and rkey in self._fresh_eyes:
                left = self._frames[lkey]
                right = self._frames[rkey]
                if left is None or right is None:
                    continue
                if abs(_stamp_seconds(left) - _stamp_seconds(right)) > MAX_PAIR_STAMP_DIFF_SECONDS:
                    # Wait for the lagging eye to catch up to the newer eye's timestamp.
                    if _stamp_seconds(left) < _stamp_seconds(right):
                        self._fresh_eyes.discard(lkey)
                    else:
                        self._fresh_eyes.discard(rkey)
                    continue
                self._fresh_eyes.discard(lkey)
                self._fresh_eyes.discard(rkey)
                self._stitch_pair(pair)

    def _resize_eye(self, img: np.ndarray) -> np.ndarray:
        target_w = self._output_eye_width
        if target_w <= 0 or img.shape[1] <= target_w:
            return img
        h, w = img.shape[:2]
        target_h = max(2, int(round(h * (target_w / float(w)))))
        if target_h % 2 != 0:
            target_h += 1
        return cv2.resize(img, (target_w, target_h), interpolation=cv2.INTER_AREA)

    def _stitch_pair(self, pair: str) -> None:
        left = self._frames[f'{pair}_left']
        right = self._frames[f'{pair}_right']
        if left is None or right is None:
            return  # wait for both eyes
        if self._max_stitched_fps > 0.0:
            now_s = self._now_seconds()
            min_interval = 1.0 / self._max_stitched_fps
            last_s = self._last_stitched_pub.get(pair, -1e9)
            if now_s - last_s < min_interval:
                return
            self._last_stitched_pub[pair] = now_s
        if self._frame_drop_prob > 0.0 and self._drop_rng.random() < self._frame_drop_prob:
            return
        try:
            left_array = self._resize_eye(self.bridge.imgmsg_to_cv2(left, "bgr8"))
            right_array = self._resize_eye(self.bridge.imgmsg_to_cv2(right, "bgr8"))
            if self._optics.enabled:
                t_s = _stamp_seconds(left)
                left_array = self._optics.apply(
                    left_array,
                    t_s=t_s,
                    pair=pair,
                    eye='left',
                    robot_yaw_deg=self._robot_yaw_deg,
                    yaw_rate_rad_s=self._robot_yaw_rate_rad_s,
                )
                right_array = self._optics.apply(
                    right_array,
                    t_s=t_s,
                    pair=pair,
                    eye='right',
                    robot_yaw_deg=self._robot_yaw_deg,
                    yaw_rate_rad_s=self._robot_yaw_rate_rad_s,
                )
            stitched = np.hstack((left_array, right_array))
            if self._publish_raw_stitched:
                out = self.bridge.cv2_to_imgmsg(stitched, "bgr8")
                out.header = left.header
                self._publish_image(self._stitched_publisher(pair),
                                    f'/auv/{pair}_cam/stitched', out)
            if self._publish_compressed:
                ok, encoded = cv2.imencode(
                    '.jpg', stitched, [int(cv2.IMWRITE_JPEG_QUALITY), self._jpeg_quality])
                if ok:
                    cmsg = CompressedImage()
                    cmsg.header = left.header
                    cmsg.format = 'jpeg'
                    cmsg.data = array.array('B', encoded.tobytes())
                    pub = self.front_compressed_pub if pair == 'front' else self.down_compressed_pub
                    self._publish_image(pub, f'/auv/{pair}_cam/stitched/compressed', cmsg)
        except Exception as error:
            self.get_logger().error(f"{pair.capitalize()} stitch failed: {error}")

    def _stitched_publisher(self, pair: str):
        return self.front_rect_pub if pair == 'front' else self.down_rect_pub

    def _publish_image(self, publisher, topic: str, msg: Image) -> None:
        publisher.publish(msg)
        self._counts[topic] = self._counts.get(topic, 0) + 1

    # ── optional rate instrumentation ───────────────────────────────────────

    def _log_publish_rates(self) -> None:
        now = self._now_seconds()
        elapsed = now - self._last_rate_log
        self._last_rate_log = now
        if elapsed <= 0.0:
            return
        rates = ", ".join(
            f"{topic}={count / elapsed:.2f}Hz"
            for topic, count in sorted(self._counts.items())
        )
        self.get_logger().info(f"camera relay publish rates (writer side): {rates}")
        self._counts = {topic: 0 for topic in self._counts}

    def _now_seconds(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9


def main(args=None) -> int:
    return runner.run(CameraRelayNode, args)


if __name__ == "__main__":
    raise SystemExit(main())
