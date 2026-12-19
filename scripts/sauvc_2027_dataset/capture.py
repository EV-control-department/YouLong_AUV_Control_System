#!/usr/bin/env python3
"""Capture matched Stonefish RGB + segmentation frames and export YOLO detect labels."""

from __future__ import annotations

import argparse
from collections import Counter, deque
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time

import cv2
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Image

from labels import CLASS_NAMES, extract_yolo_boxes

REPO = Path(__file__).resolve().parents[2]
BIN = REPO / "workspace_sim" / "install" / "stonefish_ros2" / "lib" / "stonefish_ros2" / "stonefish_simulator"
DATA_DIR = REPO / "workspace_sim" / "src" / "stonefish_ros2" / "Data"


def image_array(msg: Image) -> np.ndarray:
    is_mask = msg.encoding in ("mono16", "16UC1")
    dtype = np.dtype(">u2" if msg.is_bigendian else "<u2") if is_mask else np.uint8
    channels = 1 if is_mask else 3
    itemsize = np.dtype(dtype).itemsize
    rows = np.frombuffer(msg.data, dtype=dtype).reshape(msg.height, msg.step // itemsize)
    arr = rows[:, : msg.width * channels].reshape(
        (msg.height, msg.width) if is_mask else (msg.height, msg.width, 3)
    ).copy()
    return cv2.cvtColor(arr, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else arr


def stamp_s(msg: Image) -> float:
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class RigCamera(Node):
    def __init__(self):
        super().__init__("sauvc_2027_dataset_capture")
        self.rgb: deque[tuple[float, Image]] = deque(maxlen=24)
        self.masks: deque[tuple[float, Image]] = deque(maxlen=24)
        self.pub = self.create_publisher(Odometry, "/dataset/pose", 10)
        self.create_subscription(
            Image, "/dataset/rgb/image_color",
            lambda m: self.rgb.append((time.monotonic(), m)), qos_profile_sensor_data
        )
        self.create_subscription(
            Image, "/dataset/instance/image_raw",
            lambda m: self.masks.append((time.monotonic(), m)), qos_profile_sensor_data
        )

    def move_and_grab(self, eye: np.ndarray, target: np.ndarray, rng: np.random.Generator):
        forward = np.array(target, dtype=float) - np.array(eye, dtype=float)
        nrm = np.linalg.norm(forward)
        if nrm < 1e-4:
            forward = np.array([0.0, -1.0, 0.0])
        else:
            forward /= nrm
        right = np.cross(forward, [0.0, 0.0, -1.0])
        if np.linalg.norm(right) < 0.02:
            right = np.array([1.0, 0.0, 0.0])
        right /= np.linalg.norm(right)
        down = np.cross(forward, right)
        rot = Rotation.from_matrix(np.column_stack([right, down, forward]))
        rot = rot * Rotation.from_euler("z", float(rng.uniform(-0.10, 0.10)))
        q = rot.as_quat()

        msg = Odometry()
        msg.header.frame_id = "world_ned"
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = map(float, eye)
        msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = map(float, q)

        for attempt in range(2):
            t0 = time.monotonic()
            while time.monotonic() - t0 < 0.14:
                self.pub.publish(msg)
                rclpy.spin_once(self, timeout_sec=0.01)
            after = time.monotonic()
            deadline = after + 8.0
            while time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.02)
                cands = [
                    (a, b)
                    for ta, a in self.rgb
                    for tb, b in self.masks
                    if ta > after and tb > after and abs(stamp_s(a) - stamp_s(b)) < 0.08
                ]
                if cands:
                    rgb, mask = cands[-1]
                    return image_array(rgb), image_array(mask), rot.as_matrix()
        raise TimeoutError("No synchronized RGB/instance camera pair")


def sample_view(inst: dict, rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray]:
    target = np.array(inst["center"], dtype=float)
    cid = int(inst["class_id"])

    if cid in (0, 4):  # blue_drump, red_drump -> oblique + downward views
        angle = float(rng.uniform(0, 2 * math.pi))
        dist = float(rng.uniform(0.35, 3.2))
        dz = -float(rng.uniform(0.45, 1.35))
        eye = target + np.array([dist * math.cos(angle), dist * math.sin(angle), dz])
    elif cid in (2, 3, 6):  # gate posts & orange obstacle -> wide range (1..8.5m)
        angle = float(rng.uniform(0, 2 * math.pi))
        dist = float(rng.uniform(1.0, 8.5))
        eye = target + np.array([dist * math.cos(angle), dist * math.sin(angle), float(rng.uniform(-0.45, 0.45))])
    else:  # 1: blue_stick, 5: red_stick, 7: yellow_stick
        angle = float(rng.uniform(0, 2 * math.pi))
        dist = float(rng.uniform(0.8, 5.5))
        eye = target + np.array([dist * math.cos(angle), dist * math.sin(angle), float(rng.uniform(-0.45, 0.35))])

    # Clip inside 50x25m pool (X in [1.0, 49.0], Y in [-11.8, 11.8], Z in [0.18, 1.75])
    eye = np.clip(eye, [1.0, -11.8, 0.18], [49.0, 11.8, 1.75])
    target = target + rng.normal(0.0, max(0.02, float(np.linalg.norm(eye - target)) * 0.10), 3)
    return eye, target


def sample_background_view(rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray]:
    # Look toward pool walls / floor / ceiling away from props
    eye = np.array([rng.uniform(3.0, 47.0), rng.uniform(-11.0, 11.0), rng.uniform(0.3, 1.5)])
    yaw = rng.uniform(0, 2 * math.pi)
    pitch = rng.uniform(-0.4, 0.5)
    target = eye + np.array([3.0 * math.cos(yaw), 3.0 * math.sin(yaw), 3.0 * math.sin(pitch)])
    return eye, target


def draw_qa(img: np.ndarray, lines: list[str], out_path: Path) -> None:
    vis = img.copy()
    h, w = vis.shape[:2]
    for ln in lines:
        parts = ln.split()
        cid = int(parts[0])
        cx, cy, bw, bh = map(float, parts[1:5])
        x0, y0 = int((cx - bw / 2) * w), int((cy - bh / 2) * h)
        x1, y1 = int((cx + bw / 2) * w), int((cy + bh / 2) * h)
        cv2.rectangle(vis, (x0, y0), (x1, y1), (0, 255, 255), 2)
        cv2.putText(vis, f"{cid}:{CLASS_NAMES[cid]}", (x0, max(14, y0 - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 255), 1, cv2.LINE_AA)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out_path), vis)


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dataset", type=Path, default=REPO / "datasets" / "sauvc_2027_blender_v1")
    parser.add_argument("--per-layout", type=int, default=65)
    parser.add_argument("--backgrounds-per-layout", type=int, default=6)
    parser.add_argument("--domain", type=int, default=166)
    args = parser.parse_args()

    os.environ["ROS_DOMAIN_ID"] = str(args.domain)
    rclpy.init(args=None)
    cam = RigCamera()

    scene_dirs = sorted((args.dataset / "scenes").glob("layout_*"))
    class_counts: Counter[str] = Counter()
    total_saved = 0
    total_bg = 0

    try:
        for sdir in scene_dirs:
            info = json.loads((sdir / "instances.json").read_text(encoding="utf-8"))
            split = info["split"]
            instances = info["instances"]
            lid = int(info["layout"])
            rng = np.random.default_rng(20270500 + lid)

            proc = subprocess.Popen(
                [
                    str(BIN),
                    str(DATA_DIR),
                    str((sdir / "capture.scn").resolve()),
                    "60.0", "640", "480", "high",
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                env=dict(os.environ),
            )
            time.sleep(3.5)
            saved_here = 0
            bg_here = 0
            try:
                # Focus views cycling through all 8 target classes
                weighted = list(instances)
                for inst in instances:
                    if inst["class_id"] in (0, 2, 3, 4, 6):
                        weighted.append(inst)

                for k in range(args.per_layout):
                    inst = weighted[k % len(weighted)]
                    eye, target = sample_view(inst, rng)
                    try:
                        rgb, mask, _ = cam.move_and_grab(eye, target, rng)
                    except TimeoutError:
                        continue
                    lines = extract_yolo_boxes(mask, instances)
                    if not lines:
                        continue
                    stem = f"l{lid:02d}_{k:04d}"
                    cv2.imwrite(str(args.dataset / "images" / split / f"{stem}.jpg"), rgb,
                                [int(cv2.IMWRITE_JPEG_QUALITY), 95])
                    (args.dataset / "labels" / split / f"{stem}.txt").write_text(
                        "\n".join(lines) + "\n", encoding="utf-8"
                    )
                    for ln in lines:
                        class_counts[CLASS_NAMES[int(ln.split()[0])]] += 1
                    if lid == 0 and saved_here < 8:
                        draw_qa(rgb, lines, args.dataset / "qa" / f"{stem}.jpg")
                    saved_here += 1
                    total_saved += 1

                # Verified negative backgrounds (0 target pixels in mask)
                for b_idx in range(args.backgrounds_per_layout * 3):
                    if bg_here >= args.backgrounds_per_layout:
                        break
                    eye, target = sample_background_view(rng)
                    try:
                        rgb, mask, _ = cam.move_and_grab(eye, target, rng)
                    except TimeoutError:
                        continue
                    if extract_yolo_boxes(mask, instances, min_pixels=8, min_side_px=2):
                        continue
                    stem = f"l{lid:02d}_bg_{bg_here:03d}"
                    cv2.imwrite(str(args.dataset / "images" / split / f"{stem}.jpg"), rgb,
                                [int(cv2.IMWRITE_JPEG_QUALITY), 95])
                    (args.dataset / "labels" / split / f"{stem}.txt").write_text("", encoding="utf-8")
                    bg_here += 1
                    total_bg += 1
            finally:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
            print(f"[capture] layout_{lid:02d} ({split}): {saved_here} fg + {bg_here} bg", flush=True)
    finally:
        cam.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

    summary = {
        "total_fg": total_saved,
        "total_bg": total_bg,
        "total_images": total_saved + total_bg,
        "class_instances": dict(class_counts),
    }
    (args.dataset / "capture_summary.json").write_text(
        json.dumps(summary, indent=2) + "\n", encoding="utf-8"
    )
    print("Capture complete:", json.dumps(summary, ensure_ascii=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
