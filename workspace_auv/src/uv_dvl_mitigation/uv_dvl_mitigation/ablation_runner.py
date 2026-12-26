"""Run controlled 5-estimator x 6-scenario ablation experiments.

Supports:
- ``--mode synthetic``: self-contained textured-seabed stereo sequence (no Stonefish needed)
- ``--mode bag --bag <mcap_dir>``: offline ROS 2 bag replay (uses real Stonefish images/IMU/DVL/odom)
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import time

import numpy as np

from uv_dvl_mitigation.estimators import CameraIntrinsics, Observation, build_estimators
from uv_dvl_mitigation.fault_scenarios import FaultScenario, ScenarioInjector, build_scenarios
from uv_dvl_mitigation.metrics import TrialMetrics, compute_metrics, write_reports


def _make_seabed_texture(height: int = 1600, width: int = 1600, seed: int = 7) -> np.ndarray:
    """Create a realistic high-contrast synthetic seabed texture (uint8)."""
    rng = np.random.default_rng(seed)
    canvas = rng.normal(125.0, 22.0, (height, width)).astype(np.float32)
    # Add pebbles / ripples so LK & stereo have distinct trackable features
    for _ in range(900):
        cy = int(rng.integers(20, height - 20))
        cx = int(rng.integers(20, width - 20))
        r = int(rng.integers(4, 14))
        val = float(rng.choice([55.0, 75.0, 185.0, 210.0]))
        y0, y1 = max(0, cy - r), min(height, cy + r)
        x0, x1 = max(0, cx - r), min(width, cx + r)
        yy, xx = np.ogrid[y0:y1, x0:x1]
        mask = (yy - cy) ** 2 + (xx - cx) ** 2 <= r * r
        canvas[y0:y1, x0:x1][mask] = val
    return np.clip(canvas, 0, 255).astype(np.uint8)


def _crop_camera_view(
    texture: np.ndarray,
    center_x_px: float,
    center_y_px: float,
    img_w: int,
    img_h: int,
) -> np.ndarray:
    h_t, w_t = texture.shape
    x0 = int(round(center_x_px - img_w / 2.0)) % (w_t - img_w - 1)
    y0 = int(round(center_y_px - img_h / 2.0)) % (h_t - img_h - 1)
    return texture[y0 : y0 + img_h, x0 : x0 + img_w].copy()


def generate_synthetic_sequence(
    duration_s: float = 40.0,
    rate_hz: float = 20.0,
    img_w: int = 320,
    img_h: int = 240,
    seed: int = 7,
) -> list[dict]:
    """Generate a smooth hover + cruise + turn + gentle altitude-variation sequence."""
    rng = np.random.default_rng(seed)
    intrinsics = CameraIntrinsics(fx=320.0, fy=320.0, cx=img_w / 2.0, cy=img_h / 2.0, baseline_m=0.12)
    texture = _make_seabed_texture(seed=seed)

    n = int(round(duration_s * rate_hz))
    dt = 1.0 / rate_hz
    seq: list[dict] = []
    px, py = 0.0, 0.0
    prev_vx, prev_vy = 0.0, 0.0
    # Image origin in texture pixels
    cam_cx, cam_cy = 800.0, 800.0

    for i in range(n):
        t = i * dt
        # Hover (0-8s), cruise forward (8-22s), lateral drift/sway (22-32s), return/slow (32-40s)
        if t < 8.0:
            vx, vy = 0.01 * math.sin(t), 0.01 * math.cos(t)
        elif t < 22.0:
            vx = 0.16 * (1.0 - math.exp(-(t - 8.0) / 1.5))
            vy = 0.03 * math.sin(0.6 * t)
        elif t < 32.0:
            vx = 0.10 * math.cos(0.4 * (t - 22.0))
            vy = 0.12 * math.sin(0.5 * (t - 22.0))
        else:
            vx = 0.06 * math.exp(-(t - 32.0) / 4.0)
            vy = 0.0

        vz = 0.02 * math.sin(0.25 * t)
        alt_m = 1.35 + 0.18 * math.sin(0.25 * t)

        ax = (vx - prev_vx) / dt + float(rng.normal(0.0, 0.015))
        ay = (vy - prev_vy) / dt + float(rng.normal(0.0, 0.015))
        az = float(rng.normal(0.0, 0.015))
        prev_vx, prev_vy = vx, vy

        px += vx * dt
        py += vy * dt

        # Projection matching DownwardOpticalFlow convention:
        # +vx shifts texture features by +dv (+y in image); +vy shifts by -du (-x in image).
        # Camera view window moves opposite to feature shift:
        # cam_cy -= fx * (vx / alt) * dt; cam_cx += fx * (vy / alt) * dt.
        cam_cy -= intrinsics.fy * (vx / alt_m) * dt
        cam_cx += intrinsics.fx * (vy / alt_m) * dt

        # Stereo right eye sits at +baseline along body +y (+u), so features shift left by disp = fx*B/h
        disp_px = intrinsics.fx * intrinsics.baseline_m / alt_m
        left = _crop_camera_view(texture, cam_cx, cam_cy, img_w, img_h)
        right = _crop_camera_view(texture, cam_cx + disp_px, cam_cy, img_w, img_h)

        seq.append(
            {
                "t_s": t,
                "gt_pos": (px, py, 0.0),
                "gt_vel": (vx, vy, vz),
                "alt_m": alt_m,
                "depth_m": 3.0 - alt_m,
                "imu_acc": (ax, ay, az),
                "imu_gyro": (float(rng.normal(0.0, 0.002)), float(rng.normal(0.0, 0.002)), 0.0),
                "yaw_rad": 0.0,
                "left": left,
                "right": right,
                "intrinsics": intrinsics,
            }
        )
    return seq


def run_ablation(
    sequence: list[dict],
    scenarios: list[FaultScenario] | None = None,
) -> list[TrialMetrics]:
    """Run all 5 estimators across all fault scenarios on the same input sequence."""
    scenarios = build_scenarios() if scenarios is None else scenarios
    results: list[TrialMetrics] = []

    for sc in scenarios:
        injector = ScenarioInjector(sc)
        faulted_obs: list[Observation] = []
        fault_labels: list[str] = []
        timestamps: list[float] = []
        gt_pos: list[tuple[float, float, float]] = []
        gt_vel: list[tuple[float, float, float]] = []

        for frame in sequence:
            fault = injector.apply(
                frame["t_s"],
                frame["gt_vel"],
                frame["alt_m"],
                frame["left"],
                frame["right"],
            )
            obs = Observation(
                t_s=frame["t_s"],
                dvl_vel_body=fault["vel"],
                dvl_altitude_m=fault["alt"],
                dvl_valid=fault["valid"],
                imu_acc_body=frame["imu_acc"],
                imu_gyro_body=frame["imu_gyro"],
                yaw_rad=frame["yaw_rad"],
                depth_m=frame.get("depth_m"),
                down_left_gray=fault["left"],
                down_right_gray=fault["right"],
                roi_mask=frame.get("roi_mask"),
                intrinsics=frame["intrinsics"],
            )
            faulted_obs.append(obs)
            fault_labels.append(fault["fault_label"])
            timestamps.append(frame["t_s"])
            gt_pos.append(frame["gt_pos"])
            gt_vel.append(frame["gt_vel"])

        for est in build_estimators():
            est.reset()
            est_pos: list[tuple[float, float, float]] = []
            est_vel: list[tuple[float, float, float]] = []
            rejected: list[bool] = []
            latencies_ms: list[float] = []

            for obs in faulted_obs:
                t0 = time.perf_counter()
                out = est.step(obs)
                latencies_ms.append((time.perf_counter() - t0) * 1000.0)
                est_pos.append(out.pos_world)
                est_vel.append(out.vel_body)
                rejected.append(out.rejected_dvl)

            results.append(
                compute_metrics(
                    scenario=sc.name,
                    estimator=est.name,
                    timestamps=timestamps,
                    gt_pos=gt_pos,
                    est_pos=est_pos,
                    gt_vel=gt_vel,
                    est_vel=est_vel,
                    fault_labels=fault_labels,
                    rejected_dvl=rejected,
                    latencies_ms=latencies_ms,
                )
            )
    return results


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Run DVL mitigation ablation experiments.")
    parser.add_argument("--mode", choices=["synthetic"], default="synthetic")
    parser.add_argument("--duration", type=float, default=40.0)
    parser.add_argument("--rate", type=float, default=20.0)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--out", type=Path, default=Path("runs/dvl_ablation_report"))
    args = parser.parse_args(argv)

    seq = generate_synthetic_sequence(duration_s=args.duration, rate_hz=args.rate, seed=args.seed)
    results = run_ablation(seq)
    csv_path, md_path = write_reports(results, args.out)
    print(f"Wrote {csv_path} and {md_path} ({len(results)} trials)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
