"""Unit tests for individual DVL mitigation estimators."""

from __future__ import annotations

import numpy as np
import pytest

from uv_dvl_mitigation.ablation_runner import generate_synthetic_sequence
from uv_dvl_mitigation.estimators import (
    Observation,
    PoolFloorMap,
    S0Baseline,
    S1GatingOnly,
    S2OpticalFlow,
    S3StereoVio,
    S4HybridFusion,
    S5LightGuard,
    build_estimators,
)
from uv_dvl_mitigation.estimators.s2_optical_flow import DownwardOpticalFlow
from uv_dvl_mitigation.estimators.s3_stereo_vio import StereoDepthEstimator


def test_all_estimators_track_clean_sequence() -> None:
    seq = generate_synthetic_sequence(duration_s=10.0, rate_hz=20.0, seed=3)
    for est in build_estimators():
        est.reset()
        last = None
        for f in seq:
            obs = Observation(
                t_s=f["t_s"],
                dvl_vel_body=f["gt_vel"],
                dvl_altitude_m=f["alt_m"],
                dvl_valid=True,
                imu_acc_body=f["imu_acc"],
                imu_gyro_body=f["imu_gyro"],
                yaw_rad=f["yaw_rad"],
                down_left_gray=f["left"],
                down_right_gray=f["right"],
                intrinsics=f["intrinsics"],
            )
            last = est.step(obs)
        assert last is not None
        gt = seq[-1]["gt_pos"]
        err = np.hypot(last.pos_world[0] - gt[0], last.pos_world[1] - gt[1])
        assert err < 0.15, f"{est.name} clean drift too high: {err:.3f} m"


def test_optical_flow_velocity_sign_and_scale() -> None:
    seq = generate_synthetic_sequence(duration_s=14.0, rate_hz=20.0, seed=5)
    of = DownwardOpticalFlow(method="lk")
    errs = []
    for f in seq:
        vel_xy, conf = of.estimate_velocity(
            f["left"], f["t_s"], f["alt_m"], (0.0, 0.0, 0.0), f["intrinsics"]
        )
        if f["t_s"] >= 10.0 and vel_xy is not None and conf > 0.3:
            errs.append(np.hypot(vel_xy[0] - f["gt_vel"][0], vel_xy[1] - f["gt_vel"][1]))
    assert len(errs) > 10
    assert float(np.median(errs)) < 0.08


def test_stereo_depth_recovers_altitude_without_dvl() -> None:
    seq = generate_synthetic_sequence(duration_s=2.0, rate_hz=10.0, seed=9)
    est = StereoDepthEstimator()
    alt_errs = []
    for f in seq:
        alt, conf = est.estimate_altitude(f["left"], f["right"], f["intrinsics"])
        assert alt is not None and conf > 0.2
        alt_errs.append(abs(alt - f["alt_m"]))
    assert float(np.median(alt_errs)) < 0.15


def test_hybrid_voting_rejects_false_lock_spike_even_at_normal_altitude() -> None:
    seq = generate_synthetic_sequence(duration_s=6.0, rate_hz=20.0, seed=11)
    est = S4HybridFusion()
    # Warm up on clean frames
    for f in seq[:40]:
        est.step(
            Observation(
                t_s=f["t_s"],
                dvl_vel_body=f["gt_vel"],
                dvl_altitude_m=f["alt_m"],
                dvl_valid=True,
                imu_acc_body=f["imu_acc"],
                imu_gyro_body=f["imu_gyro"],
                down_left_gray=f["left"],
                down_right_gray=f["right"],
                intrinsics=f["intrinsics"],
            )
        )
    # Inject a 0x0f false-lock spike at normal altitude (alt gate alone won't catch alt!)
    f = seq[40]
    out = est.step(
        Observation(
            t_s=f["t_s"],
            dvl_vel_body=(0.75, -0.45, 0.0),
            dvl_altitude_m=f["alt_m"],
            dvl_valid=True,
            imu_acc_body=f["imu_acc"],
            imu_gyro_body=f["imu_gyro"],
            down_left_gray=f["left"],
            down_right_gray=f["right"],
            intrinsics=f["intrinsics"],
        )
    )
    assert out.rejected_dvl is True
    assert np.hypot(out.vel_body[0] - f["gt_vel"][0], out.vel_body[1] - f["gt_vel"][1]) < 0.12


def test_stereo_vio_returns_invalid_without_right_image() -> None:
    seq = generate_synthetic_sequence(duration_s=1.0, rate_hz=10.0, seed=17)
    vio = S3StereoVio()
    for f in seq[:5]:
        vel, alt, conf = vio.estimate_vo_velocity(
            Observation(
                t_s=f["t_s"],
                dvl_vel_body=f["gt_vel"],
                dvl_altitude_m=f["alt_m"],
                dvl_valid=True,
                down_left_gray=f["left"],
                down_right_gray=None,
                intrinsics=f["intrinsics"],
            )
        )
        assert vel is None and alt is None and conf == 0.0
        assert vio.last_vision_reason == "no_right_image"


def test_pool_floor_map_learns_spatial_bathymetry_and_rejects_clamp() -> None:
    fmap = PoolFloorMap(cell_size_m=1.0)
    # Shallow zone around (0, 0): floor at 2.0 m
    for i in range(15):
        depth = 0.8 + 0.01 * i
        assert fmap.update(0.2, 0.2, depth, 2.0 - depth)
    # Clamped 1.00 m sentinel must be ignored
    assert fmap.update(0.2, 0.2, 0.5, 1.00) is False
    # Deeper zone around (3, 0): floor at 2.4 m (first step skips single-frame alt jump, rest accepted)
    accepted_deep = 0
    for i in range(15):
        depth = 1.0 + 0.01 * i
        if fmap.update(3.2, 0.2, depth, 2.4 - depth):
            accepted_deep += 1
    assert accepted_deep >= 14

    h_shallow = fmap.predict_altitude(0.2, 0.2, depth_m=0.9)
    h_deep = fmap.predict_altitude(3.2, 0.2, depth_m=1.1)
    assert h_shallow is not None and abs(h_shallow - 1.1) < 0.03
    assert h_deep is not None and abs(h_deep - 1.3) < 0.03


def test_light_guard_passes_healthy_dvl_and_catches_map_mismatch_without_lockout() -> None:
    seq = generate_synthetic_sequence(duration_s=14.0, rate_hz=20.0, seed=19)
    guard = S5LightGuard()

    # Warm up on clean frames -> 100% pass-through (zero perturbation of healthy DVL)
    for f in seq[:80]:
        out = guard.step(
            Observation(
                t_s=f["t_s"],
                dvl_vel_body=f["gt_vel"],
                dvl_altitude_m=f["alt_m"],
                dvl_valid=True,
                depth_m=f["depth_m"],
                imu_gyro_body=f["imu_gyro"],
                down_left_gray=f["left"],
                down_right_gray=None,
                intrinsics=f["intrinsics"],
            )
        )
        assert out.rejected_dvl is False
        assert out.vel_body == f["gt_vel"]

    assert guard.floor_map.has_map is True

    # Inject a 0x0f false-lock spike at alt=0.45 m (above 0.30 m blind zone, caught by PoolFloorMap!)
    f_spike = seq[80]
    out_spike = guard.step(
        Observation(
            t_s=f_spike["t_s"],
            dvl_vel_body=(0.75, -0.40, 0.0),
            dvl_altitude_m=0.45,
            dvl_valid=True,
            depth_m=f_spike["depth_m"],
            imu_gyro_body=f_spike["imu_gyro"],
            down_left_gray=f_spike["left"],
            down_right_gray=None,
            intrinsics=f_spike["intrinsics"],
        )
    )
    assert out_spike.rejected_dvl is True
    assert "alt_map_mismatch" in out_spike.source
    assert np.hypot(out_spike.vel_body[0] - f_spike["gt_vel"][0], out_spike.vel_body[1] - f_spike["gt_vel"][1]) < 0.12

    # Smooth recovery at higher cruise speed (0.45 m/s) must re-lock within 2 frames (zero lockout!)
    t_base = f_spike["t_s"]
    for k in range(1, 5):
        out_rec = guard.step(
            Observation(
                t_s=t_base + 0.05 * k,
                dvl_vel_body=(0.45, 0.0, 0.0),
                dvl_altitude_m=f_spike["alt_m"],
                dvl_valid=True,
                depth_m=f_spike["depth_m"],
            )
        )
    assert out_rec.rejected_dvl is False
    assert out_rec.source == "dvl_pass"
    assert out_rec.vel_body == (0.45, 0.0, 0.0)


def test_light_guard_bridges_nav_gap_using_floor_map_optical_flow() -> None:
    seq = generate_synthetic_sequence(duration_s=15.0, rate_hz=20.0, seed=23)
    guard = S5LightGuard()
    # Warm up until cruise segment (t=10s, vx ~ 0.12 m/s)
    for f in seq[:200]:
        guard.step(
            Observation(
                t_s=f["t_s"],
                dvl_vel_body=f["gt_vel"],
                dvl_altitude_m=f["alt_m"],
                dvl_valid=True,
                depth_m=f["depth_m"],
                imu_gyro_body=f["imu_gyro"],
                down_left_gray=f["left"],
                down_right_gray=None,
                intrinsics=f["intrinsics"],
            )
        )

    # Simulate 2.0 s INS nav_gap (has_dvl=False) while monocular camera keeps arriving
    p_start = guard._pos
    gt_start = seq[199]["gt_pos"]
    bridged_steps = 0
    for f in seq[200:240]:
        out = guard.step(
            Observation(
                t_s=f["t_s"],
                dvl_vel_body=(0.0, 0.0, 0.0),
                dvl_altitude_m=0.0,
                dvl_valid=False,
                has_dvl=False,
                depth_m=f["depth_m"],
                imu_gyro_body=f["imu_gyro"],
                down_left_gray=f["left"],
                down_right_gray=None,
                intrinsics=f["intrinsics"],
            )
        )
        if out.source == "of_bridge:nav_gap":
            bridged_steps += 1
    assert bridged_steps >= 30
    dx_est = guard._pos[0] - p_start[0]
    dx_gt = seq[239]["gt_pos"][0] - gt_start[0]
    assert abs(dx_est - dx_gt) < 0.08


def test_light_guard_rejects_sustained_midwater_false_lock_spike_at_10hz() -> None:
    # Generate 20 Hz synthetic sequence (16 s) and subsample to 10 Hz DVL + 5 Hz camera
    seq = generate_synthetic_sequence(duration_s=16.0, rate_hz=20.0, seed=31)
    guard = S5LightGuard(nav_gap_timeout_s=0.28)

    # Warm up for 10 s (frames 0..200)
    for i in range(0, 200, 2):
        f = seq[i]
        cam = f["left"] if (i % 4 == 0) else None
        guard.step(
            Observation(
                t_s=f["t_s"],
                dvl_vel_body=f["gt_vel"],
                dvl_altitude_m=f["alt_m"],
                dvl_valid=True,
                has_dvl=True,
                depth_m=f["depth_m"],
                imu_gyro_body=f["imu_gyro"],
                down_left_gray=cam,
                down_right_gray=None,
                intrinsics=f["intrinsics"],
            )
        )

    p_start = guard._pos
    gt_start = seq[198]["gt_pos"]

    # Inject a 0.5 s (+0.70 m/s) mid-water false-lock spike (5 consecutive 10 Hz ticks)
    spike_indices = [200, 202, 204, 206, 208]
    spike_rejected = []
    for i in range(200, 218, 2):
        f = seq[i]
        cam = f["left"] if (i % 4 == 0) else None
        vx, vy, vz = f["gt_vel"]
        if i in spike_indices:
            vx += 0.70
        out = guard.step(
            Observation(
                t_s=f["t_s"],
                dvl_vel_body=(vx, vy, vz),
                dvl_altitude_m=f["alt_m"],
                dvl_valid=True,
                has_dvl=True,
                depth_m=f["depth_m"],
                imu_gyro_body=f["imu_gyro"],
                down_left_gray=cam,
                down_right_gray=None,
                intrinsics=f["intrinsics"],
            )
        )
        if i in spike_indices:
            spike_rejected.append(out.rejected_dvl)
        last_out = out

    assert all(spike_rejected), f"Some spike ticks leaked: {spike_rejected}"
    assert last_out.rejected_dvl is False and last_out.source == "dvl_pass"
    dx_est = guard._pos[0] - p_start[0]
    dx_gt = seq[216]["gt_pos"][0] - gt_start[0]
    assert abs(dx_est - dx_gt) < 0.15


def test_light_guard_rejects_full_midwater_false_lock_spike_at_10hz_dvl_30hz_odom() -> None:
    seq = generate_synthetic_sequence(duration_s=13.0, rate_hz=30.0, seed=29)
    guard = S5LightGuard(nav_gap_timeout_s=0.28)

    # Warm up for 10.0 s (300 frames at 30 Hz; DVL & down_cam arrive at 10 Hz every 3rd frame)
    for i, f in enumerate(seq[:300]):
        is_10hz = (i % 3) == 0
        guard.step(
            Observation(
                t_s=f["t_s"],
                dvl_vel_body=f["gt_vel"],
                dvl_altitude_m=f["alt_m"],
                dvl_valid=True,
                has_dvl=is_10hz,
                depth_m=f["depth_m"],
                imu_gyro_body=f["imu_gyro"],
                down_left_gray=f["left"] if is_10hz else None,
                down_right_gray=None,
                intrinsics=f["intrinsics"],
            )
        )

    # Inject a 0.45 s mid-water 0.70 m/s false-lock spike (14 frames @ 30 Hz, 5 DVL ticks)
    spike_dvl_rejected = []
    for i in range(300, 314):
        f = seq[i]
        is_10hz = (i % 3) == 0
        spiked_vel = (f["gt_vel"][0] + 0.70, f["gt_vel"][1], f["gt_vel"][2])
        out = guard.step(
            Observation(
                t_s=f["t_s"],
                dvl_vel_body=spiked_vel,
                dvl_altitude_m=f["alt_m"],
                dvl_valid=True,
                has_dvl=is_10hz,
                depth_m=f["depth_m"],
                imu_gyro_body=f["imu_gyro"],
                down_left_gray=f["left"] if is_10hz else None,
                down_right_gray=None,
                intrinsics=f["intrinsics"],
            )
        )
        if is_10hz:
            spike_dvl_rejected.append((i, out.rejected_dvl, out.source))
        assert out.vel_body[0] < f["gt_vel"][0] + 0.25, f"spike leaked at frame {i}: {out}"

    assert len(spike_dvl_rejected) >= 4
    assert all(rej for _, rej, _ in spike_dvl_rejected), f"not all spike ticks rejected: {spike_dvl_rejected}"

    # After spike ends, DVL must re-lock cleanly to dvl_pass within 2 DVL ticks
    rec_dvl_outs = []
    for i in range(314, 327):
        f = seq[i]
        is_10hz = (i % 3) == 0
        out = guard.step(
            Observation(
                t_s=f["t_s"],
                dvl_vel_body=f["gt_vel"],
                dvl_altitude_m=f["alt_m"],
                dvl_valid=True,
                has_dvl=is_10hz,
                depth_m=f["depth_m"],
                imu_gyro_body=f["imu_gyro"],
                down_left_gray=f["left"] if is_10hz else None,
                down_right_gray=None,
                intrinsics=f["intrinsics"],
            )
        )
        if is_10hz:
            rec_dvl_outs.append((out.rejected_dvl, out.source))

    assert len(rec_dvl_outs) >= 2
    assert rec_dvl_outs[1] == (False, "dvl_pass"), f"did not recover within 2 DVL ticks: {rec_dvl_outs}"


def test_light_guard_rejects_sustained_false_lock_spike_even_without_camera() -> None:
    guard = S5LightGuard(
        nav_gap_timeout_s=0.25,
        of_cross_check_max_age_s=0.25,
        of_cross_check_max_streak=6,
    )
    dt = 0.10
    # Warm up 20 frames @ 10 Hz hovering with no camera
    for k in range(20):
        out = guard.step(
            Observation(
                t_s=k * dt,
                dvl_vel_body=(0.0, 0.0, 0.0),
                dvl_altitude_m=1.1,
                dvl_valid=True,
                has_dvl=True,
                depth_m=0.9,
                down_left_gray=None,
            )
        )
        assert out.rejected_dvl is False

    # Inject 5 ticks (0.5 s) of +0.78 m/s false-lock spike (no camera)
    spike_outs = []
    for k in range(20, 25):
        out = guard.step(
            Observation(
                t_s=k * dt,
                dvl_vel_body=(0.78, 0.0, 0.0),
                dvl_altitude_m=1.1,
                dvl_valid=True,
                has_dvl=True,
                depth_m=0.9,
                down_left_gray=None,
            )
        )
        spike_outs.append(out)
    assert all(o.rejected_dvl for o in spike_outs), f"spike leaked without camera: {spike_outs}"

    # Immediately followed by 15 ticks (1.5 s) of 0x0d dropout
    for k in range(25, 40):
        out = guard.step(
            Observation(
                t_s=k * dt,
                dvl_vel_body=(0.78, 0.0, 0.0),
                dvl_altitude_m=1.1,
                dvl_valid=False,
                has_dvl=True,
                depth_m=0.9,
                down_left_gray=None,
            )
        )
        assert out.rejected_dvl is True

    # Total XY drift across spike + dropout must stay negligible
    assert np.hypot(guard._pos[0], guard._pos[1]) < 0.10

    # Recovery with 5 clean hovering ticks returns to dvl_pass
    for k in range(40, 45):
        out = guard.step(
            Observation(
                t_s=k * dt,
                dvl_vel_body=(0.0, 0.0, 0.0),
                dvl_altitude_m=1.1,
                dvl_valid=True,
                has_dvl=True,
                depth_m=0.9,
                down_left_gray=None,
            )
        )
    assert out.rejected_dvl is False and out.source == "dvl_pass"

