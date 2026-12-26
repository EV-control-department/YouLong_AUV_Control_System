"""Drive a low-speed, low-altitude Stonefish cruise and benchmark S0-S4 on real imagery."""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import time

import cv2
from cv_bridge import CvBridge
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import UInt32
from uv_msgs.msg import Dvl
from zit6_interfaces.msg import ZitSetpoint

from uv_dvl_mitigation.ablation_runner import run_ablation
from uv_dvl_mitigation.estimators import CameraIntrinsics
from uv_dvl_mitigation.estimators.base import default_seabed_mask
from uv_dvl_mitigation.estimators.s2_optical_flow import DownwardOpticalFlow
from uv_dvl_mitigation.metrics import write_reports


def _quat_to_rot(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """Return 3x3 body->world rotation matrix."""
    return np.array(
        [
            [1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
            [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
            [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)],
        ],
        dtype=float,
    )


def _quat_to_yaw(qx: float, qy: float, qz: float, qw: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


class StonefishCruiseRecorder(Node):
    """Records synchronized real Stonefish down_cam + DVL + IMU + GT odometry."""

    def __init__(
        self,
        duration_s: float = 28.0,
        target_w: int = 480,
        target_h: int = 270,
        drive: bool = True,
        target_alt_m: float = 0.85,
    ) -> None:
        super().__init__("stonefish_dvl_eval")
        self.duration_s = duration_s
        self.target_w = target_w
        self.target_h = target_h
        self.drive = drive
        self.target_alt_m = target_alt_m
        self.bridge = CvBridge()

        # Stonefish down_cam_left/right: 1920x1080, hfov=87.19 deg, baseline=0.10 m
        scale = float(target_w) / 1920.0
        fx_full = (1920.0 / 2.0) / math.tan(math.radians(87.19) / 2.0)
        self.intrinsics = CameraIntrinsics(
            fx=fx_full * scale,
            fy=fx_full * scale,
            cx=target_w / 2.0,
            cy=target_h / 2.0,
            baseline_m=0.10,
        )

        self._latest_right: np.ndarray | None = None
        self._latest_dvl: Dvl | None = None
        self._latest_imu: Imu | None = None
        self._latest_odom: Odometry | None = None
        self._origin_xy: tuple[float, float] | None = None
        self._t0: float | None = None
        self._seq: int = 0
        self.samples: list[dict] = []
        self.done: bool = False

        self.create_subscription(Image, "/auv/down_cam/left", self._left_cb, 10)
        self.create_subscription(Image, "/auv/down_cam/right", self._right_cb, 10)
        self.create_subscription(Dvl, "/sim/sensor/dvl", self._dvl_cb, 10)
        self.create_subscription(Imu, "/sim/sensor/imu", self._imu_cb, 10)
        self.create_subscription(Odometry, "/sim/sensor/odom", self._odom_cb, 10)

        self._sp_pub = self.create_publisher(ZitSetpoint, "/zit6/cmd/setpoint", 10)
        self._hb_pub = self.create_publisher(UInt32, "/zit6/cmd/agxhbt", 10)
        if self.drive:
            self.create_timer(0.10, self._cmd_tick)

    def _right_cb(self, msg: Image) -> None:
        gray = self.bridge.imgmsg_to_cv2(msg, "mono8")
        self._latest_right = cv2.resize(gray, (self.target_w, self.target_h), interpolation=cv2.INTER_AREA)

    def _dvl_cb(self, msg: Dvl) -> None:
        self._latest_dvl = msg

    def _imu_cb(self, msg: Imu) -> None:
        self._latest_imu = msg

    def _odom_cb(self, msg: Odometry) -> None:
        self._latest_odom = msg

    def _cmd_tick(self) -> None:
        if self.done or self._latest_dvl is None:
            return
        # Constant heartbeat value 3 arms mcu_sim in force mode after >=10 msgs & >=1.0s
        hb = UInt32()
        hb.data = 3
        self._hb_pub.publish(hb)

        if self._t0 is None:
            return
        now = time.monotonic()
        t = now - self._t0
        if t < 1.5:
            # Give mcu_sim time to finish arming before issuing force commands
            return

        alt = float(self._latest_dvl.altitude)
        # Stronger gentle proportional vertical force to reach low altitude (~0.75-1.0 m)
        alt_err = (alt - self.target_alt_m) if alt > 0.0 else 0.0
        fz = float(np.clip(0.80 * alt_err, -0.30, 0.55))

        if t < 8.0:
            fx = 0.05
        elif t < self.duration_s - 3.0:
            fx = 0.40
        else:
            fx = -0.10

        sp = ZitSetpoint()
        sp.control_key = 0x12  # Force mode (2) + body frame (0x10)
        sp.type_mask = 0x00
        sp.x = fx
        sp.y = 0.0
        sp.z = fz
        sp.yaw = 0.0
        sp.seq = self._seq
        self._sp_pub.publish(sp)
        self._seq += 1

    def _left_cb(self, msg: Image) -> None:
        if self.done:
            return
        if self._latest_dvl is None or self._latest_imu is None or self._latest_odom is None:
            return

        now = time.monotonic()
        if self._t0 is None:
            self._t0 = now
        t = now - self._t0
        if t > self.duration_s:
            if self.drive:
                stop = ZitSetpoint()
                stop.control_key = 0x12
                stop.type_mask = 0x00
                self._sp_pub.publish(stop)
            self.done = True
            return

        gray = self.bridge.imgmsg_to_cv2(msg, "mono8")
        left = cv2.resize(gray, (self.target_w, self.target_h), interpolation=cv2.INTER_AREA)
        right = self._latest_right.copy() if self._latest_right is not None else None

        odom = self._latest_odom
        p = odom.pose.pose.position
        q = odom.pose.pose.orientation
        if self._origin_xy is None:
            self._origin_xy = (float(p.x), float(p.y))

        rot = _quat_to_rot(q.x, q.y, q.z, q.w)
        yaw = _quat_to_yaw(q.x, q.y, q.z, q.w)

        # World velocity -> body velocity? Use Stonefish DVL clean velocity as gt_vel
        # (already body frame at DVL center, low angular rate during straight cruise).
        dvl = self._latest_dvl
        gt_vel = (float(dvl.velocity.x), float(dvl.velocity.y), float(dvl.velocity.z))
        alt_m = float(dvl.altitude)

        # Store raw IMU linear acceleration; exact gravity/bias vector is calibrated
        # from the stationary warm-up window right after recording finishes.
        imu = self._latest_imu
        acc_raw = np.array(
            [imu.linear_acceleration.x, imu.linear_acceleration.y, imu.linear_acceleration.z],
            dtype=float,
        )

        self.samples.append(
            {
                "t_s": t,
                "gt_pos": (float(p.x) - self._origin_xy[0], float(p.y) - self._origin_xy[1], float(p.z)),
                "gt_vel": gt_vel,
                "alt_m": alt_m,
                "acc_raw": acc_raw,
                "rot": rot,
                "imu_acc": (0.0, 0.0, 0.0),
                "imu_gyro": (
                    float(imu.angular_velocity.x),
                    float(imu.angular_velocity.y),
                    float(imu.angular_velocity.z),
                ),
                "yaw_rad": yaw,
                "left": left,
                "right": right,
                "roi_mask": default_seabed_mask(left.shape),
                "intrinsics": self.intrinsics,
            }
        )


def _calibrate_imu_gravity(samples: list[dict]) -> None:
    """Estimate static world gravity/bias from initial stationary frames and subtract."""
    n_cal = min(20, max(5, len(samples) // 10))
    g_world_samples = [s["rot"] @ s["acc_raw"] for s in samples[:n_cal]]
    g_world_est = np.median(np.stack(g_world_samples, axis=0), axis=0)
    res_norms = []
    for s in samples:
        acc_lin = s["acc_raw"] - s["rot"].T @ g_world_est
        acc_lin = np.clip(acc_lin, -2.0, 2.0)
        s["imu_acc"] = (float(acc_lin[0]), float(acc_lin[1]), float(acc_lin[2]))
        if abs(s["gt_vel"][0]) < 0.01 and abs(s["gt_vel"][1]) < 0.01:
            res_norms.append(float(np.linalg.norm(acc_lin)))
    print(
        f"[IMU Gravity Cal] g_world_est={np.round(g_world_est, 3).tolist()}, "
        f"static |acc_lin| med={np.median(res_norms) if res_norms else -1:.4f} m/s^2"
    )


def _print_flow_check(samples: list[dict]) -> None:
    of = DownwardOpticalFlow(method="lk")
    errs_x = []
    errs_y = []
    confs = []
    for f in samples:
        v_xy, conf = of.estimate_velocity(
            f["left"],
            f["t_s"],
            max(f["alt_m"], 0.1),
            f["imu_gyro"],
            f["intrinsics"],
            roi_mask=f.get("roi_mask"),
        )
        if v_xy is not None and conf > 0.15 and abs(f["gt_vel"][0]) > 0.03:
            errs_x.append(v_xy[0] - f["gt_vel"][0])
            errs_y.append(v_xy[1] - f["gt_vel"][1])
            confs.append(conf)
    if errs_x:
        print(
            f"[OF Raw Check] n={len(errs_x)}/{len(samples)}, "
            f"median_conf={np.median(confs):.3f}, "
            f"med_err_x={np.median(errs_x):+.4f} m/s, "
            f"med_err_y={np.median(errs_y):+.4f} m/s, "
            f"rmse_xy={np.sqrt(np.mean(np.square(errs_x) + np.square(errs_y))):.4f} m/s"
        )
    else:
        print("[OF Raw Check] insufficient moving frames with valid optical flow")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Record Stonefish low-speed low-altitude cruise and run S0-S4 ablation.")
    parser.add_argument("--duration", type=float, default=26.0)
    parser.add_argument("--target-alt", type=float, default=0.85)
    parser.add_argument("--no-drive", action="store_true")
    parser.add_argument("--out", type=Path, default=Path("/home/origin/YouLong_AUV_Control_System/runs/dvl_ablation_stonefish"))
    args = parser.parse_args(argv)

    rclpy.init()
    node = StonefishCruiseRecorder(
        duration_s=args.duration,
        drive=not args.no_drive,
        target_alt_m=args.target_alt,
    )
    print(f"Recording Stonefish cruise for {args.duration:.1f}s (target_alt={args.target_alt:.2f}m, drive={not args.no_drive})...")
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        samples = node.samples
        node.destroy_node()
        rclpy.shutdown()

    if len(samples) < 20:
        print(f"Too few samples captured: {len(samples)}")
        return 1

    alts = [s["alt_m"] for s in samples if s["alt_m"] > 0]
    spds = [math.hypot(s["gt_vel"][0], s["gt_vel"][1]) for s in samples]
    stds = [float(s["left"].std()) for s in samples]
    dx = samples[-1]["gt_pos"][0] - samples[0]["gt_pos"][0]
    dy = samples[-1]["gt_pos"][1] - samples[0]["gt_pos"][1]
    print(
        f"Captured {len(samples)} frames over {samples[-1]['t_s']:.2f}s "
        f"(~{len(samples) / max(samples[-1]['t_s'], 0.1):.1f} Hz)"
    )
    print(
        f"Displacement: {math.hypot(dx, dy):.3f} m | "
        f"Altitude: min={min(alts):.3f}m med={np.median(alts):.3f}m max={max(alts):.3f}m | "
        f"Speed: med={np.median(spds):.3f} max={max(spds):.3f} m/s | "
        f"Image std: med={np.median(stds):.1f}"
    )

    _calibrate_imu_gravity(samples)
    _print_flow_check(samples)

    results = run_ablation(samples)
    csv_path, md_path = write_reports(results, args.out)
    print(f"Wrote {csv_path} and {md_path} ({len(results)} trials)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
