"""Simulation lifecycle & scenario/seed/task manager for YouLong AUV Workbench.

Lets the Workbench act as a true standalone host station:
- Launch Workbench UI alone (no Stonefish started until user clicks Start Sim).
- Select scenario, optional randomization seed, turbidity/lighting preset, speed, and ROS domain.
- Safely sweep stray workspace ROS 2 nodes before starting so zombie mcu_sim conflicts cannot happen.
- Read/save tasks.json right from the browser UI (works immediately with --symlink-install on next Run).
"""

from __future__ import annotations

from datetime import datetime
import json
import os
from pathlib import Path
import random
import signal
import subprocess
import threading
import time
from typing import Any, Optional
import xml.etree.ElementTree as ET


HERE = Path(__file__).resolve().parent
REPO_ROOT = HERE.parent
DATA_DIR = REPO_ROOT / "workspace_sim" / "src" / "stonefish_ros2" / "Data"
RUNS_ROOT = REPO_ROOT / "youlong" / "runs"
TASKS_JSON = REPO_ROOT / "workspace_auv" / "src" / "uv_task" / "config" / "tasks.json"
ACTIVE_SCN_NAME = "sauvc_2027_wb_active.scn"
ACTIVE_SCN_PATH = DATA_DIR / ACTIVE_SCN_NAME

# Robot include / temp files hidden from the scenario dropdown
_HIDDEN_PREFIXES = ("xunyun_", "sauv2026_robot")
_HIDDEN_SUBSTRS = ("_bench_tmp", "_wb_active")

ENV_PRESETS: dict[str, dict[str, Any]] = {
    "clear_default": {
        "label": "清澈默认 (jerlov=0.00)",
        "jerlov": 0.0, "waves": 0.0, "particles": False,
        "illuminance": 1200, "light_rgb": "1 .97 .91",
        "sun_az": 30, "sun_el": 65,
        "optical_preset": "clean",
    },
    "light_turbid": {
        "label": "轻度浑浊 (jerlov=0.20)",
        "jerlov": 0.20, "waves": 0.0, "particles": False,
        "illuminance": 1200, "light_rgb": "1 .97 .91",
        "sun_az": 30, "sun_el": 65,
        "optical_preset": "clean",
    },
    "mid_turbid": {
        "label": "中度浑浊 (jerlov=0.45)",
        "jerlov": 0.45, "waves": 0.0, "particles": False,
        "illuminance": 1200, "light_rgb": "1 .97 .91",
        "sun_az": 30, "sun_el": 65,
        "optical_preset": "clean",
    },
    "heavy_turbid": {
        "label": "重度浑浊+颗粒 (jerlov=0.70)",
        "jerlov": 0.70, "waves": 0.0, "particles": True,
        "illuminance": 1200, "light_rgb": "1 .97 .91",
        "sun_az": 30, "sun_el": 65,
        "optical_preset": "clean",
    },
    "dim_cool_turbid": {
        "label": "暗冷光+浑浊 (jerlov=0.35, 250lx)",
        "jerlov": 0.35, "waves": 0.0, "particles": False,
        "illuminance": 250, "light_rgb": "0.72 0.90 1.0",
        "sun_az": 140, "sun_el": 25,
        "optical_preset": "clean",
    },
    "bright_warm_turbid": {
        "label": "强暖光+浑浊 (jerlov=0.35, 2600lx)",
        "jerlov": 0.35, "waves": 0.0, "particles": False,
        "illuminance": 2600, "light_rgb": "1.0 0.84 0.62",
        "sun_az": 210, "sun_el": 82,
        "optical_preset": "clean",
    },
    "pool_daylight": {
        "label": "自然光泳池+焦散散射 (jerlov=0.22, waves=0.06)",
        "jerlov": 0.22, "waves": 0.06, "particles": True,
        "illuminance": 950, "light_rgb": "0.96 0.99 1.0",
        "sun_az": 25, "sun_el": 52,
        "randomize_sun": True,
        "optical_preset": "pool_daylight",
    },
    "outdoor_sun_glare": {
        "label": "室外强日照+强焦散+逆光雾化 (jerlov=0.28, waves=0.12)",
        "jerlov": 0.28, "waves": 0.12, "particles": True,
        "illuminance": 700, "light_rgb": "1.0 0.97 0.90",
        "sun_az": 15, "sun_el": 36,
        "randomize_sun": True,
        "optical_preset": "harsh_glare",
    },
    "murky_pool_dr": {
        "label": "泳池自然光域随机化 DR (浑浊/波纹/焦散/色偏/噪点)",
        "jerlov": 0.28, "waves": 0.09, "particles": True,
        "illuminance": 850, "light_rgb": "0.95 0.99 0.98",
        "sun_az": 60, "sun_el": 45,
        "domain_rand": True,
        "optical_preset": "domain_rand",
    },
    "outdoor_real_stress": {
        "label": "室外实机极限压力 (强眩光+洋流+DVL漂移/丢帧+推力器失配+掉帧)",
        "jerlov": 0.30, "waves": 0.12, "particles": True,
        "illuminance": 650, "light_rgb": "1.0 0.97 0.90",
        "sun_az": 20, "sun_el": 34,
        "randomize_sun": True,
        "optical_preset": "harsh_glare",
        "current_xyz": "0.03 0.03 0.0",
        "frame_drop_prob": 0.12,
        "dvl_scale_error": 0.015,
        "dvl_dropout_prob": 0.03,
        "thruster_gain_jitter": 0.10,
    },
    "outdoor_extreme_murky": {
        "label": "室外重度浑浊+强洋流+真实里程计漂移",
        "jerlov": 0.48, "waves": 0.18, "particles": True,
        "illuminance": 450, "light_rgb": "0.95 1.0 0.88",
        "sun_az": 15, "sun_el": 24,
        "randomize_sun": True,
        "optical_preset": "extreme_murky",
        "current_xyz": "0.04 0.04 0.0",
        "frame_drop_prob": 0.20,
        "dvl_scale_error": 0.025,
        "dvl_dropout_prob": 0.08,
        "thruster_gain_jitter": 0.15,
        "odom_xy_drift_mps": 0.0018,
        "odom_scale_error": 0.020,
        "odom_xy_noise_std": 0.010,
    },
    "outdoor_nightmare": {
        "label": "地狱级全链路劣化 (重浑浊+强逆光+猛流+强漂移+28%掉帧+22%失配)",
        "jerlov": 0.62, "waves": 0.22, "particles": True,
        "illuminance": 350, "light_rgb": "0.90 1.0 0.82",
        "sun_az": 10, "sun_el": 20,
        "randomize_sun": True,
        "optical_preset": "extreme_murky",
        "current_xyz": "0.05 0.05 0.0",
        "frame_drop_prob": 0.28,
        "dvl_scale_error": 0.040,
        "dvl_dropout_prob": 0.15,
        "thruster_gain_jitter": 0.22,
        "odom_xy_drift_mps": 0.0032,
        "odom_scale_error": 0.035,
        "odom_xy_noise_std": 0.015,
    },
    "outdoor_real_ins_raw": {
        "label": "实机混合惯导未标定+室外强眩光 (002003: scale=0.9464, yaw=-1.7°, lag=180ms)",
        "jerlov": 0.30, "waves": 0.12, "particles": True,
        "illuminance": 650, "light_rgb": "1.0 0.97 0.90",
        "sun_az": 20, "sun_el": 34,
        "randomize_sun": True,
        "optical_preset": "harsh_glare",
        "current_xyz": "0.03 0.03 0.0",
        "frame_drop_prob": 0.12,
        "thruster_gain_jitter": 0.10,
        "odom_xy_drift_mps": 0.0010,
        "odom_dvl_scale": 0.9464,
        "odom_dvl_yaw_offset_deg": -1.70,
        "odom_dvl_rate_hz": 10.0,
        "odom_dvl_vel_noise_std": 0.010,
        "odom_dvl_min_altitude_m": 0.40,
        "odom_dvl_dropout_prob": 0.015,
        "odom_depth_quant_m": 0.01,
        "odom_xy_att_lag_s": 0.18,
        "odom_depth_lag_s": 0.06,
    },
    "outdoor_real_ins_calibrated": {
        "label": "实机混合惯导已标定+室外强眩光 (残差 scale=0.990, yaw=-0.3°, lag=180ms)",
        "jerlov": 0.30, "waves": 0.12, "particles": True,
        "illuminance": 650, "light_rgb": "1.0 0.97 0.90",
        "sun_az": 20, "sun_el": 34,
        "randomize_sun": True,
        "optical_preset": "harsh_glare",
        "current_xyz": "0.03 0.03 0.0",
        "frame_drop_prob": 0.12,
        "thruster_gain_jitter": 0.10,
        "odom_xy_drift_mps": 0.0010,
        "odom_dvl_scale": 0.990,
        "odom_dvl_yaw_offset_deg": -0.30,
        "odom_dvl_rate_hz": 10.0,
        "odom_dvl_vel_noise_std": 0.010,
        "odom_dvl_min_altitude_m": 0.40,
        "odom_dvl_dropout_prob": 0.015,
        "odom_depth_quant_m": 0.01,
        "odom_xy_att_lag_s": 0.18,
        "odom_depth_lag_s": 0.06,
    },
    "outdoor_ins_glitches_no_guard": {
        "label": "A/B 对照[关防护]: 实机混合惯导+偶发DVL故障(假锁尖峰/丢底)",
        "jerlov": 0.30, "waves": 0.12, "particles": True,
        "illuminance": 650, "light_rgb": "1.0 0.97 0.90",
        "sun_az": 20, "sun_el": 34,
        "randomize_sun": True,
        "optical_preset": "harsh_glare",
        "current_xyz": "0.03 0.03 0.0",
        "frame_drop_prob": 0.12,
        "thruster_gain_jitter": 0.10,
        "odom_xy_drift_mps": 0.0010,
        "odom_dvl_scale": 0.990,
        "odom_dvl_yaw_offset_deg": -0.30,
        "odom_dvl_rate_hz": 10.0,
        "odom_dvl_vel_noise_std": 0.010,
        "odom_dvl_min_altitude_m": 0.40,
        "odom_dvl_dropout_prob": 0.015,
        "odom_depth_quant_m": 0.01,
        "odom_xy_att_lag_s": 0.18,
        "odom_depth_lag_s": 0.06,
        "odom_dvl_fault_enabled": True,
        "odom_midwater_spike_rate_hz": 0.035,
        "enable_dvl_guard": False,
    },
    "outdoor_ins_glitches_s5_guard": {
        "label": "A/B 对照[S5LightGuard闭环]: 实机混合惯导+偶发DVL故障",
        "jerlov": 0.30, "waves": 0.12, "particles": True,
        "illuminance": 650, "light_rgb": "1.0 0.97 0.90",
        "sun_az": 20, "sun_el": 34,
        "randomize_sun": True,
        "optical_preset": "harsh_glare",
        "current_xyz": "0.03 0.03 0.0",
        "frame_drop_prob": 0.12,
        "thruster_gain_jitter": 0.10,
        "odom_xy_drift_mps": 0.0010,
        "odom_dvl_scale": 0.990,
        "odom_dvl_yaw_offset_deg": -0.30,
        "odom_dvl_rate_hz": 10.0,
        "odom_dvl_vel_noise_std": 0.010,
        "odom_dvl_min_altitude_m": 0.40,
        "odom_dvl_dropout_prob": 0.015,
        "odom_depth_quant_m": 0.01,
        "odom_xy_att_lag_s": 0.18,
        "odom_depth_lag_s": 0.06,
        "odom_dvl_fault_enabled": True,
        "odom_midwater_spike_rate_hz": 0.035,
        "enable_dvl_guard": True,
    },
}


def list_scenarios() -> list[str]:
    if not DATA_DIR.is_dir():
        return []
    out = []
    for p in sorted(DATA_DIR.glob("*.scn")):
        name = p.name
        if name.startswith(_HIDDEN_PREFIXES):
            continue
        if any(s in name for s in _HIDDEN_SUBSTRS):
            continue
        out.append(name)
    # Put the latest SAUVC 2027 scenes first for convenience
    preferred = [
        "sauvc_2027_finals_sauv2026.scn",
        "sauvc_2027_finals_dropper.scn",
        "sauvc_2027_finals.scn",
        "sauvc_2027_qualification.scn",
    ]
    ordered = [n for n in preferred if n in out]
    ordered.extend(n for n in out if n not in ordered)
    return ordered


def list_env_presets() -> list[dict[str, Any]]:
    return [{"id": k, "label": v["label"]} for k, v in ENV_PRESETS.items()]


def prepare_scenario(
    base_scenario: str,
    seed: Optional[int] = None,
    env_name: str = "clear_default",
) -> tuple[str, Path, dict[str, Any]]:
    """Return (filename, full_path, info_dict) for Stonefish to launch."""
    base_path = DATA_DIR / base_scenario
    if not base_path.is_file():
        raise FileNotFoundError(f"Scenario not found: {base_path}")

    env_cfg = ENV_PRESETS.get(env_name) if env_name else None
    if seed is None and (not env_name or env_name == "clear_default"):
        return base_scenario, base_path, {"base": base_scenario, "seed": None, "env": "clear_default"}

    root = ET.parse(base_path).getroot()
    info: dict[str, Any] = {"base": base_scenario, "seed": seed, "env": env_name or "clear_default"}

    if seed is not None:
        rng = random.Random(20271000 + int(seed))
        if int(seed) == 0:
            gate_x, gate_y = 27.0, 0.5
            orange_x, orange_y = 31.8, 6.5
        elif int(seed) % 2 == 1:
            gate_x = round(rng.uniform(33.5, 37.0), 2)
            gate_y = round(rng.uniform(-0.3, 0.8), 2)
            orange_x = round(rng.uniform(30.5, 33.2), 2)
            orange_y = round(rng.uniform(5.2, 7.8), 2)
        else:
            gate_x = round(rng.uniform(26.5, 30.5), 2)
            gate_y = round(rng.uniform(-0.3, 0.8), 2)
            orange_x = round(rng.uniform(29.5, 33.0), 2)
            orange_y = round(rng.uniform(5.2, 7.8), 2)

        drum_xs = [22.0, 24.0, 26.0, 28.0]
        blue_x = round(rng.choice([22.0, 24.0]), 2)
        other_xs = [x for x in drum_xs if x != blue_x]
        rng.shuffle(other_xs)
        drum_map = {
            "drum_01_blue": blue_x,
            "drum_02_red": other_xs[0],
            "pinger_housing": other_xs[0],
            "drum_03_red": other_xs[1],
            "drum_04_red": other_xs[2],
        }
        flares = {
            "flare_red": [round(36.0 + rng.uniform(-0.9, 0.9), 2), round(-5.0 + rng.uniform(-0.9, 0.9), 2)],
            "flare_yellow": [round(23.0 + rng.uniform(-0.9, 0.9), 2), round(-4.0 + rng.uniform(-0.9, 0.9), 2)],
            "flare_blue": [round(44.0 + rng.uniform(-0.9, 0.9), 2), round(-2.0 + rng.uniform(-0.9, 0.9), 2)],
        }
        apriltag_orders = {
            0: ["red", "yellow", "blue"],
            1: ["red", "blue", "yellow"],
            2: ["yellow", "red", "blue"],
            3: ["yellow", "blue", "red"],
            4: ["blue", "red", "yellow"],
            5: ["blue", "yellow", "red"],
        }
        apriltag_id = rng.randrange(6)
        for elem in list(root.findall(".//static")) + list(root.findall(".//dynamic")):
            name = elem.get("name", "")
            wt = elem.find("world_transform")
            if wt is None:
                continue
            xyz = wt.get("xyz", "0 0 0").split()
            if name == "navigation_gate":
                wt.set("xyz", f"{gate_x} {gate_y} {xyz[2]}")
            elif name == "orange_obstacle":
                wt.set("xyz", f"{orange_x} {orange_y} {xyz[2]}")
            elif name in drum_map:
                wt.set("xyz", f"{drum_map[name]} {xyz[1]} {xyz[2]}")
            elif name in flares:
                fx, fy = flares[name]
                wt.set("xyz", f"{fx} {fy} {xyz[2]}")
            elif name == "apriltag_order_board":
                look = elem.find("look")
                if look is not None:
                    look.set("name", f"sauvc_apriltag_{apriltag_id}")
        info.update({
            "gate": [gate_x, gate_y],
            "orange": [orange_x, orange_y],
            "blue_drum": [blue_x, -10.0],
            "flares": flares,
            "apriltag_id": apriltag_id,
            "flare_order": apriltag_orders[apriltag_id],
        })

    if env_cfg:
        env_rng = random.Random(505000 + int(seed if seed is not None else 0))
        resolved_jerlov = float(env_cfg["jerlov"])
        resolved_waves = float(env_cfg.get("waves", 0.0))
        resolved_particles = bool(env_cfg["particles"])
        resolved_sun_az = float(env_cfg["sun_az"])
        resolved_sun_el = float(env_cfg["sun_el"])
        resolved_illum = float(env_cfg["illuminance"])
        resolved_rgb = str(env_cfg["light_rgb"])
        resolved_opt = str(env_cfg.get("optical_preset", "clean"))

        if env_cfg.get("domain_rand"):
            resolved_jerlov = round(env_rng.uniform(0.18, 0.42), 2)
            resolved_waves = round(env_rng.uniform(0.04, 0.14), 3)
            resolved_sun_az = round(env_rng.uniform(0.0, 360.0), 1)
            resolved_sun_el = round(env_rng.uniform(28.0, 68.0), 1)
            resolved_illum = round(env_rng.uniform(500.0, 1400.0), 0)
        elif env_cfg.get("randomize_sun") and seed is not None:
            resolved_sun_az = round((resolved_sun_az + env_rng.uniform(-45.0, 45.0)) % 360.0, 1)
            resolved_sun_el = round(max(18.0, min(75.0, resolved_sun_el + env_rng.uniform(-8.0, 8.0))), 1)

        water = root.find(".//ocean/water")
        if water is not None:
            water.set("jerlov", f"{resolved_jerlov:.2f}")
        waves = root.find(".//ocean/waves")
        if waves is not None:
            waves.set("height", f"{resolved_waves:.3f}")
        particles = root.find(".//ocean/particles")
        if particles is not None:
            particles.set("enabled", "true" if resolved_particles else "false")
        ocean = root.find(".//ocean")
        resolved_current_xyz: Optional[str] = None
        if env_cfg.get("current_xyz") and ocean is not None:
            parts = [float(v) for v in str(env_cfg["current_xyz"]).split()]
            if len(parts) == 3:
                cx = parts[0] * (-1.0 if env_rng.random() < 0.5 else 1.0)
                cy = parts[1] * (-1.0 if env_rng.random() < 0.5 else 1.0)
                cz = parts[2]
                resolved_current_xyz = f"{cx:.3f} {cy:.3f} {cz:.3f}"
                cur_el = ocean.find("current")
                if cur_el is None:
                    cur_el = ET.SubElement(ocean, "current")
                vel_el = cur_el.find("velocity")
                if vel_el is None:
                    vel_el = ET.SubElement(cur_el, "velocity")
                vel_el.set("xyz", resolved_current_xyz)
        sun = root.find(".//atmosphere/sun")
        if sun is not None:
            sun.set("azimuth", f"{resolved_sun_az:.1f}")
            sun.set("elevation", f"{resolved_sun_el:.1f}")
        for light in root.findall(".//light"):
            if not light.get("name", "").startswith("ceiling_"):
                continue
            specs = light.find("specs")
            if specs is not None:
                specs.set("illuminance", f"{resolved_illum:.0f}")
            color = light.find("color")
            if color is not None:
                color.set("rgb", resolved_rgb)

        info["env_resolved"] = {
            "jerlov": resolved_jerlov,
            "waves": resolved_waves,
            "particles": resolved_particles,
            "sun_az": resolved_sun_az,
            "sun_el": resolved_sun_el,
            "illuminance": resolved_illum,
            "optical_preset": resolved_opt,
            "current_xyz": resolved_current_xyz,
            "frame_drop_prob": float(env_cfg.get("frame_drop_prob", 0.0)),
            "dvl_scale_error": float(env_cfg.get("dvl_scale_error", 0.0)),
            "dvl_dropout_prob": float(env_cfg.get("dvl_dropout_prob", 0.0)),
            "thruster_gain_jitter": float(env_cfg.get("thruster_gain_jitter", 0.0)),
            "odom_xy_drift_mps": float(env_cfg.get("odom_xy_drift_mps", 0.0)),
            "odom_scale_error": float(env_cfg.get("odom_scale_error", 0.0)),
            "odom_xy_noise_std": float(env_cfg.get("odom_xy_noise_std", 0.0)),
            "odom_dvl_scale": float(env_cfg.get("odom_dvl_scale", 1.0)),
            "odom_dvl_yaw_offset_deg": float(env_cfg.get("odom_dvl_yaw_offset_deg", 0.0)),
            "odom_dvl_rate_hz": float(env_cfg.get("odom_dvl_rate_hz", 0.0)),
            "odom_dvl_vel_noise_std": float(env_cfg.get("odom_dvl_vel_noise_std", 0.0)),
            "odom_dvl_min_altitude_m": float(env_cfg.get("odom_dvl_min_altitude_m", 0.0)),
            "odom_dvl_dropout_prob": float(env_cfg.get("odom_dvl_dropout_prob", 0.0)),
            "odom_depth_quant_m": float(env_cfg.get("odom_depth_quant_m", 0.0)),
            "odom_xy_att_lag_s": float(env_cfg.get("odom_xy_att_lag_s", 0.0)),
            "odom_depth_lag_s": float(env_cfg.get("odom_depth_lag_s", 0.0)),
            "odom_dvl_fault_enabled": bool(env_cfg.get("odom_dvl_fault_enabled", False)),
            "odom_midwater_spike_rate_hz": float(env_cfg.get("odom_midwater_spike_rate_hz", 0.0)),
            "enable_dvl_guard": bool(env_cfg.get("enable_dvl_guard", False)),
        }

    ET.ElementTree(root).write(ACTIVE_SCN_PATH, encoding="utf-8", xml_declaration=True)
    return ACTIVE_SCN_NAME, ACTIVE_SCN_PATH, info


def _reap_zombies() -> None:
    """Reap orphaned child zombies when running as PID 1 inside Docker."""
    while True:
        try:
            pid, _ = os.waitpid(-1, os.WNOHANG)
            if pid <= 0:
                break
        except ChildProcessError:
            break
        except Exception:
            break


def _cleanup_stale_fastrtps_shm(min_age_s: float = 10.0) -> int:
    """Remove orphaned /dev/shm/fastrtps_* files owned by this UID when no ROS sim is active."""
    shm = Path("/dev/shm")
    if not shm.is_dir():
        return 0
    active_pat = r"stonefish_simulator|ros2 launch|workspace_(sim|auv)/install(_foxy)?/"
    r = subprocess.run(["pgrep", "-f", active_pat], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    if r.returncode == 0:
        return 0
    uid = os.getuid()
    now = time.time()
    removed = 0
    for p in shm.glob("fastrtps_*"):
        try:
            st = p.stat()
            if st.st_uid == uid and (now - st.st_mtime) >= min_age_s:
                p.unlink()
                removed += 1
        except OSError:
            pass
    return removed


def sweep_stray_nodes() -> None:
    pattern = f"{REPO_ROOT}/workspace_(sim|auv)/install(_foxy)?/"
    try:
        r = subprocess.run(["pgrep", "-f", pattern], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if r.returncode == 0:
            subprocess.run(["pkill", "-TERM", "-f", pattern], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            time.sleep(0.8)
            subprocess.run(["pkill", "-KILL", "-f", pattern], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except Exception:
        pass
    _reap_zombies()
    _cleanup_stale_fastrtps_shm()


def sync_tasks_priors_to_scene(
    scn_path: Path,
    *,
    seed: Optional[int] = None,
    prior_noise_scale: float = 1.0,
) -> dict[str, Any]:
    """Sync SAUVC finals prior waypoints in tasks.json to the active scenario layout
    with realistic poolside measurement noise (not exact ground truth).

    Noise ranges (scaled by ``prior_noise_scale``):
      - pre-gate (``field_navigate`` / ``fallback_gate_y``): ±0.4 m X, ±0.6 m Y
      - ``approach_blue_drum``: ±1.0 m X/Y (requires visual lock + down align)
      - ``bump_flare`` (red/yellow/blue): ±0.9 m X/Y (requires visual yaw align)
      - ``surface_in_square``: ±0.25 m X/Y (within 2×2 m square)
    """
    if not scn_path.is_file() or not TASKS_JSON.is_file():
        return {}
    if "qualification" in scn_path.name.lower():
        return {}
    try:
        root = ET.parse(scn_path).getroot()
    except Exception:
        return {}

    # Detect start origin from robot include (defaults to SAUVC 2027 finals start)
    sx, sy, syaw_deg = 32.0, 11.7, -90.0
    for inc in root.findall(".//include"):
        pos_arg = inc.find("./arg[@name='position']")
        if pos_arg is not None and pos_arg.get("value"):
            parts = pos_arg.get("value").split()
            if len(parts) >= 2:
                sx, sy = float(parts[0]), float(parts[1])
        ori_arg = inc.find("./arg[@name='orientation']")
        if ori_arg is not None and ori_arg.get("value"):
            parts = ori_arg.get("value").split()
            if len(parts) >= 3:
                syaw_deg = float(parts[2]) * 180.0 / 3.141592653589793

    import math
    rad = math.radians(syaw_deg)
    c, s = math.cos(rad), math.sin(rad)

    def to_odom(wx: float, wy: float) -> tuple[float, float]:
        dx, dy = wx - sx, wy - sy
        return round(c * dx + s * dy, 2), round(-s * dx + c * dy, 2)

    props: dict[str, tuple[float, float]] = {}
    for elem in list(root.findall(".//static")) + list(root.findall(".//dynamic")):
        nm = elem.get("name", "")
        if nm in ("navigation_gate", "orange_obstacle", "drum_01_blue", "flare_red", "flare_yellow", "flare_blue", "square_frame"):
            wt = elem.find("world_transform")
            if wt is not None and wt.get("xyz"):
                xyz = wt.get("xyz").split()
                if len(xyz) >= 2:
                    props[nm] = to_odom(float(xyz[0]), float(xyz[1]))

    if not props:
        return {}

    try:
        cfg = json.loads(TASKS_JSON.read_text(encoding="utf-8"))
    except Exception:
        return {}

    prng = random.Random(900100 + int(seed if seed is not None else 0))

    def jitter(val: float, mag: float) -> float:
        m = max(0.0, mag * prior_noise_scale)
        if m <= 1e-6:
            return round(val, 2)
        # Keep non-trivial offset (at least 35% of mag) so priors are genuinely imperfect
        sign = -1.0 if prng.random() < 0.5 else 1.0
        return round(val + sign * prng.uniform(0.35 * m, m), 2)

    gate_noisy_y = (
        jitter(props["navigation_gate"][1], 0.65)
        if "navigation_gate" in props else None
    )

    # Compute odom-frame pool inner bounds so noisy priors never land outside physical pool walls
    _corners_odom = [
        to_odom(0.0, -12.5),
        to_odom(0.0, 12.5),
        to_odom(50.0, -12.5),
        to_odom(50.0, 12.5),
    ]
    _ox_min = min(pt[0] for pt in _corners_odom)
    _ox_max = max(pt[0] for pt in _corners_odom)
    _oy_min = min(pt[1] for pt in _corners_odom)
    _oy_max = max(pt[1] for pt in _corners_odom)

    def clamp_in_pool(x: float, y: float, margin: float = 1.0) -> tuple[float, float]:
        lo_x, hi_x = _ox_min + margin, _ox_max - margin
        lo_y, hi_y = _oy_min + margin, _oy_max - margin
        if lo_x < hi_x:
            x = max(lo_x, min(hi_x, x))
        if lo_y < hi_y:
            y = max(lo_y, min(hi_y, y))
        return round(x, 2), round(y, 2)

    updated: dict[str, Any] = {}
    flare_class_ids = {"blue": 1, "red": 5, "yellow": 7}
    flare_targets_noisy: dict[str, dict[str, Any]] = {}
    for col, cid in flare_class_ids.items():
        key = f"flare_{col}"
        if key in props:
            fx, fy = props[key]
            nx, ny = clamp_in_pool(jitter(fx, 0.9), jitter(fy, 0.9), margin=1.0)
            flare_targets_noisy[col] = {
                "flare_class_id": cid,
                "target_x": nx,
                "target_y": ny,
            }
            updated[key] = [nx, ny]

    orange_noisy = None
    if "orange_obstacle" in props:
        ox, oy = props["orange_obstacle"]
        orange_noisy = (jitter(ox, 0.5), jitter(oy, 0.5))

    for t in cfg.get("tasks", []):
        name = t.get("name", "")
        p = t.setdefault("params", {})
        if name == "field_navigate" and "navigation_gate" in props:
            gx, _ = props["navigation_gate"]
            p["target_x"] = round(max(4.0, jitter(gx - 3.8, 0.45)), 2)
            p["target_y"] = gate_noisy_y
            p["obstacle_max_age_s"] = 60.0
            if orange_noisy is not None:
                p["prior_obstacles"] = [
                    {
                        "class_id": 6,
                        "x": orange_noisy[0],
                        "y": orange_noisy[1],
                        "radius": 2.25,
                        "keep_with_visual": True,
                    }
                ]
            updated["pre_gate"] = [p["target_x"], p["target_y"]]
        elif name == "pass_gate" and gate_noisy_y is not None:
            p["fallback_gate_y"] = gate_noisy_y
            updated["gate_y"] = gate_noisy_y
        elif name == "read_apriltag_order":
            if orange_noisy is not None:
                p["orange_flag_x"] = orange_noisy[0]
                p["orange_flag_y"] = orange_noisy[1]
            updated["apriltag_target"] = [p.get("tag_x", 0.4), p.get("tag_y", 0.0)]
        elif name == "approach_blue_drum" and "drum_01_blue" in props:
            bx, by = props["drum_01_blue"]
            p["target_x"], p["target_y"] = clamp_in_pool(jitter(bx, 1.0), jitter(by, 1.0), margin=1.0)
            if orange_noisy is not None:
                p["field_prior_obstacles"] = [
                    {
                        "class_id": 6,
                        "x": orange_noisy[0],
                        "y": orange_noisy[1],
                        "radius": 2.25,
                        "keep_with_visual": True,
                    }
                ]
            updated["blue_drum"] = [p["target_x"], p["target_y"]]
        elif name == "bump_flare":
            if flare_targets_noisy:
                p["flare_targets"] = flare_targets_noisy
            col = str(p.get("flare_color", "")).strip().lower()
            if col in flare_targets_noisy:
                ft = flare_targets_noisy[col]
                p["target_x"], p["target_y"] = ft["target_x"], ft["target_y"]
        elif name == "surface_in_square" and "square_frame" in props:
            qx, qy = props["square_frame"]
            sq_mag = min(0.45, 0.25 * max(0.0, prior_noise_scale))
            if sq_mag <= 1e-6:
                p["target_x"], p["target_y"] = round(qx, 2), round(qy, 2)
            else:
                sx_sign = -1.0 if prng.random() < 0.5 else 1.0
                sy_sign = -1.0 if prng.random() < 0.5 else 1.0
                p["target_x"] = round(qx + sx_sign * prng.uniform(0.35 * sq_mag, sq_mag), 2)
                p["target_y"] = round(qy + sy_sign * prng.uniform(0.35 * sq_mag, sq_mag), 2)
            updated["square_frame"] = [p["target_x"], p["target_y"]]

    payload = json.dumps(cfg, indent=2, ensure_ascii=False) + "\n"
    TASKS_JSON.write_text(payload, encoding="utf-8")
    for inst_dir in ("install_foxy", "install"):
        dst = REPO_ROOT / "workspace_auv" / inst_dir / "uv_task" / "share" / "uv_task" / "config" / "tasks.json"
        if dst.parent.is_dir() and not dst.is_symlink():
            try:
                dst.write_text(payload, encoding="utf-8")
            except OSError:
                pass
    return updated


def default_model_path() -> str:
    datas = REPO_ROOT / "workspace_auv" / "src" / "datas"
    for name in ("SAUVC_2027_yolo11n.pt", "SAUVC_sim52.pt"):
        p = datas / name
        if p.is_file():
            return str(p)
    return ""


class SimManager:
    """Thread-safe controller for the Stonefish + ROS 2 simulation subprocess."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._proc: Optional[subprocess.Popen] = None
        self._meta: dict[str, Any] = {
            "running": False,
            "pid": None,
            "scenario": None,
            "base_scenario": None,
            "seed": None,
            "env": "clear_default",
            "speed": 1.0,
            "domain": int(os.environ.get("ROS_DOMAIN_ID", "44")),
            "run_dir": None,
            "log_path": None,
            "started_at": None,
        }

    def status(self) -> dict[str, Any]:
        with self._lock:
            if self._proc is not None and self._proc.poll() is not None:
                self._proc = None
                self._meta["running"] = False
                self._meta["pid"] = None
            return dict(self._meta)

    def start(
        self,
        *,
        base_scenario: str,
        seed: Optional[int] = None,
        env_name: str = "clear_default",
        speed: float = 1.0,
        domain: Optional[int] = None,
        auto_run: bool = False,
        sim_rate: float = 240.0,
        model_path: str = "",
        mode: str = "local",
        remote_host: str = "192.168.10.63",
        max_cam_fps: float = 5.0,
        prior_noise_scale: float = 1.0,
    ) -> dict[str, Any]:
        with self._lock:
            if self._proc is not None and self._proc.poll() is None:
                self._stop_locked()
            else:
                sweep_stray_nodes()

            scn_name, scn_path, info = prepare_scenario(base_scenario, seed=seed, env_name=env_name)
            p_scale = max(0.0, float(prior_noise_scale))
            synced_priors = sync_tasks_priors_to_scene(
                scn_path, seed=seed, prior_noise_scale=p_scale
            )
            info["prior_noise_scale"] = p_scale
            if synced_priors:
                info["synced_priors"] = synced_priors
            run_dir = RUNS_ROOT / f"workbench_{datetime.now().strftime('%Y%m%d_%H%M%S')}"
            run_dir.mkdir(parents=True, exist_ok=True)
            log_path = run_dir / "sim_launch.log"

            dom = int(domain) if domain is not None else int(os.environ.get("ROS_DOMAIN_ID", "44"))
            spd = max(0.1, min(10.0, float(speed)))
            mdl = model_path.strip() or default_model_path()
            debug_mode = "false" if auto_run else "true"
            run_mode = "distributed" if str(mode).strip().lower() == "distributed" else "local"
            agx_ip = str(remote_host or "192.168.10.63").strip()

            env_res = info.get("env_resolved", {})
            opt_preset = str(env_res.get("optical_preset", "clean"))
            sun_az = float(env_res.get("sun_az", 30.0))
            sun_el = float(env_res.get("sun_el", 65.0))
            opt_seed = int(seed) if seed is not None else 0
            frame_drop = float(env_res.get("frame_drop_prob", 0.0))
            dvl_scale = float(env_res.get("dvl_scale_error", 0.0))
            dvl_drop = float(env_res.get("dvl_dropout_prob", 0.0))
            thr_jitter = float(env_res.get("thruster_gain_jitter", 0.0))
            odom_drift = float(env_res.get("odom_xy_drift_mps", 0.0))
            odom_scale = float(env_res.get("odom_scale_error", 0.0))
            odom_noise = float(env_res.get("odom_xy_noise_std", 0.0))
            optical_launch_args = [
                f"camera_optical_preset:={opt_preset}",
                f"camera_sun_azimuth_deg:={sun_az:.1f}",
                f"camera_sun_elevation_deg:={sun_el:.1f}",
                f"camera_optical_seed:={opt_seed}",
                f"camera_frame_drop_prob:={frame_drop:.3f}",
                f"dvl_scale_error:={dvl_scale:.4f}",
                f"dvl_dropout_prob:={dvl_drop:.3f}",
                f"mcu_thruster_jitter:={thr_jitter:.3f}",
                f"sim_disturb_seed:={opt_seed}",
                f"odom_xy_drift_mps:={odom_drift:.5f}",
                f"odom_scale_error:={odom_scale:.4f}",
                f"odom_xy_noise_std:={odom_noise:.4f}",
                f"odom_dvl_scale:={float(env_res.get('odom_dvl_scale', 1.0)):.4f}",
                f"odom_dvl_yaw_offset_deg:={float(env_res.get('odom_dvl_yaw_offset_deg', 0.0)):.2f}",
                f"odom_dvl_rate_hz:={float(env_res.get('odom_dvl_rate_hz', 0.0)):.1f}",
                f"odom_dvl_vel_noise_std:={float(env_res.get('odom_dvl_vel_noise_std', 0.0)):.4f}",
                f"odom_dvl_min_altitude_m:={float(env_res.get('odom_dvl_min_altitude_m', 0.0)):.2f}",
                f"odom_dvl_dropout_prob:={float(env_res.get('odom_dvl_dropout_prob', 0.0)):.3f}",
                f"odom_depth_quant_m:={float(env_res.get('odom_depth_quant_m', 0.0)):.3f}",
                f"odom_xy_att_lag_s:={float(env_res.get('odom_xy_att_lag_s', 0.0)):.3f}",
                f"odom_depth_lag_s:={float(env_res.get('odom_depth_lag_s', 0.0)):.3f}",
                f"odom_dvl_fault_enabled:={'true' if env_res.get('odom_dvl_fault_enabled') else 'false'}",
                f"odom_midwater_spike_rate_hz:={float(env_res.get('odom_midwater_spike_rate_hz', 0.0)):.4f}",
                f"enable_dvl_guard:={'true' if env_res.get('enable_dvl_guard') else 'false'}",
            ]

            if run_mode == "distributed":
                launch_args = [
                    f"scenario_desc:={scn_name}",
                    f"simulation_rate:={sim_rate}",
                    "enable_mcu:=true",
                    "enable_motion:=false",
                    "enable_ai:=false",
                    "enable_nav:=false",
                    "enable_task:=false",
                    *optical_launch_args,
                ]
            else:
                launch_args = [
                    f"scenario_desc:={scn_name}",
                    f"simulation_rate:={sim_rate}",
                    "enable_ai:=true",
                    "enable_task:=true",
                    f"debug_mode:={debug_mode}",
                    *optical_launch_args,
                ]
                if mdl:
                    launch_args.append(f"perception_model_path:={mdl}")
                if "sauv2026" in base_scenario.lower():
                    launch_args.append("perception_down_camera_offset_z:=0.185")

            distro = os.environ.get("ROS_DISTRO", "").strip()
            if not distro:
                distro = "foxy" if Path("/opt/ros/foxy/setup.bash").exists() else "jazzy"
            install_dir = "install_foxy" if (
                distro == "foxy" and (REPO_ROOT / "workspace_auv" / "install_foxy" / "setup.bash").exists()
            ) else "install"

            bridge_prefix = ""
            if run_mode == "distributed":
                cam_fps = max(1.0, min(15.0, float(max_cam_fps)))
                bridge_prefix = (
                    f"python3 -u {REPO_ROOT}/scripts/distributed_sim_bridge.py "
                    f"--role sim --cam-only --bind 0.0.0.0 "
                    f"--jpeg-quality 82 --max-cam-fps {cam_fps:.1f} & "
                    f"BRIDGE_PID=$!; trap 'kill $BRIDGE_PID 2>/dev/null || true' EXIT; "
                )

            cmd_str = (
                f"source /opt/ros/{distro}/setup.bash && "
                f"source {REPO_ROOT}/workspace_auv/{install_dir}/setup.bash && "
                f"source {REPO_ROOT}/workspace_sim/{install_dir}/setup.bash && "
                f"{bridge_prefix}"
                f"ros2 launch uv_sim_bringup sim_bringup.py {' '.join(launch_args)}"
            )
            env = dict(os.environ)
            env.setdefault("DISPLAY", ":1")
            env["ROS_DOMAIN_ID"] = str(dom)
            env["STONEFISH_REALTIME_FACTOR"] = str(spd)

            log_fh = log_path.open("wb")
            self._proc = subprocess.Popen(
                ["bash", "-lc", cmd_str],
                stdout=log_fh,
                stderr=subprocess.STDOUT,
                env=env,
                start_new_session=True,
            )
            self._meta = {
                "running": True,
                "pid": self._proc.pid,
                "scenario": scn_name,
                "scenario_path": str(scn_path),
                "base_scenario": base_scenario,
                "seed": seed,
                "env": env_name or "clear_default",
                "speed": spd,
                "domain": dom,
                "auto_run": auto_run,
                "mode": run_mode,
                "remote_host": agx_ip if run_mode == "distributed" else "",
                "vision_host": agx_ip if run_mode == "distributed" else "127.0.0.1",
                "run_dir": str(run_dir),
                "log_path": str(log_path),
                "started_at": datetime.now().strftime("%H:%M:%S"),
                "info": info,
            }
            return dict(self._meta)

    def _stop_locked(self) -> None:
        proc = self._proc
        self._proc = None
        if proc is not None and proc.poll() is None:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                proc.wait(timeout=3.0)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except ProcessLookupError:
                    pass
                proc.wait(timeout=2.0)
        sweep_stray_nodes()
        self._meta["running"] = False
        self._meta["pid"] = None

    def stop(self) -> dict[str, Any]:
        with self._lock:
            self._stop_locked()
            return dict(self._meta)


def read_tasks_config(path: Path = TASKS_JSON) -> dict[str, Any]:
    raw = path.read_text(encoding="utf-8")
    data = json.loads(raw)
    return {"path": str(path), "raw": raw, "tasks": data.get("tasks", [])}


def write_tasks_config(raw_text: str, path: Path = TASKS_JSON) -> dict[str, Any]:
    parsed = json.loads(raw_text)
    if not isinstance(parsed, dict) or not isinstance(parsed.get("tasks"), list):
        raise ValueError("JSON must be an object containing a 'tasks' list")
    pretty = json.dumps(parsed, indent=2, ensure_ascii=False) + "\n"
    path.write_text(pretty, encoding="utf-8")
    return {"ok": True, "path": str(path), "count": len(parsed["tasks"]), "raw": pretty}
