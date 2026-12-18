"""Unit tests for :mod:`uv_agent.observation` (pure structured-observation builder)."""

from __future__ import annotations

import json
from types import SimpleNamespace

from uv_agent.observation import (
    DEFAULT_LIMITS,
    ObservationConfig,
    build_observation,
    detections_from_detection_array,
    line_state_from_line_state,
    mcu_state_from_zit_status,
    objects_from_object_array,
    observation_digest,
    pose_state_from_pose_info,
    task_state_from_task_status,
)

NOW = 1_000_000.0


def build(state=None, **overrides):
    merged = dict(state or {})
    merged.update(overrides)
    return build_observation(merged, now=NOW)


# ---------------------------------------------------------------------------
# Overall shape / defaults
# ---------------------------------------------------------------------------

def test_empty_state_has_stable_shape_and_is_json_safe():
    obs = build({})
    assert list(obs) == [
        "t", "mission", "pose", "velocity", "mcu", "task", "objects",
        "detection_stamps", "detections", "line", "aruco_ids", "last_skill", "memory", "safety", "camera_ok",
    ]
    assert obs["t"] == NOW
    assert obs["pose"]["valid"] is False
    assert obs["mission"] == {"id": "", "step": 0, "goal": "", "plan": []}
    assert obs["objects"] == [] and obs["detections"] == {}
    assert obs["safety"]["limits"] == DEFAULT_LIMITS
    assert obs["safety"]["estop"] is False
    assert obs["safety"]["actuation_enabled"] is False
    assert obs["camera_ok"] is None
    # allow_nan=False to guarantee the observation is valid JSON for the VLM
    for allow_nan in (False,):
        json.dumps(obs, allow_nan=allow_nan)


def test_non_finite_values_are_sanitized():
    obs = build({"pose": {"x": float("nan"), "y": float("inf"),
                          "z": 1.0, "yaw": 0.0}})
    assert obs["pose"]["x"] is None and obs["pose"]["y"] is None
    assert obs["pose"]["z"] == 1.0
    json.dumps(obs, allow_nan=False)


def test_mission_normalization():
    obs = build({"mission": {"id": "run1", "step": "3", "goal": "过门",
                             "plan": ["a", 2]}})
    assert obs["mission"] == {"id": "run1", "step": 3, "goal": "过门",
                              "plan": ["a", "2"]}
    assert build({"mission": {"step": None}})["mission"]["step"] == 0


# ---------------------------------------------------------------------------
# Pose freshness / origins
# ---------------------------------------------------------------------------

def test_pose_fresh_valid_and_stale_invalid():
    fresh = build({"pose": {"x": 1.0, "y": -0.5, "z": 0.2, "roll": 1.2345,
                            "pitch": -2.3456, "yaw": 45.6789,
                            "origin": [10.0, 20.0, 6.9, 15.0],
                            "stamp_age_s": 0.2}})
    pose = fresh["pose"]
    assert pose["valid"] is True
    assert pose["x"] == 1.0 and pose["z"] == 0.2
    assert pose["roll"] == 1.23 and pose["yaw"] == 45.68
    assert pose["origin"] == [10.0, 20.0, 6.9, 15.0]
    assert pose["stamp_age_s"] == 0.2

    stale = build({"pose": {"x": 1.0, "stamp_age_s": 0.6}})
    assert stale["pose"]["valid"] is False

    explicit_false = build({"pose": {"x": 1.0, "valid": False}})
    assert explicit_false["pose"]["valid"] is False


def test_pose_age_from_stamp_and_flat_origin():
    obs = build({"pose": {"x": 1, "y": 2, "z": 3, "yaw": 4,
                          "stamp": NOW - 0.25,
                          "origin_x": 1.0, "origin_y": 2.0,
                          "origin_z": 3.0, "origin_yaw": 4.0}})
    assert obs["pose"]["stamp_age_s"] == 0.25
    assert obs["pose"]["valid"] is True
    assert obs["pose"]["origin"] == [1.0, 2.0, 3.0, 4.0]


def test_pose_sequence_shorthand():
    obs = build({"pose": [1.0, 2.0, 3.0, 90.0]})
    assert (obs["pose"]["x"], obs["pose"]["y"], obs["pose"]["z"],
            obs["pose"]["yaw"]) == (1.0, 2.0, 3.0, 90.0)


# ---------------------------------------------------------------------------
# MCU / task / velocity
# ---------------------------------------------------------------------------

def test_velocity_normalization():
    velocity = build({"velocity": {"vx": 0.12, "vy": 0.01, "vz": 0.0,
                                   "vyaw": 2.0}})["velocity"]
    assert velocity == {"vx": 0.12, "vy": 0.01, "vz": 0.0, "vyaw": 2.0}
    tup = build({"velocity": (1, 2, 3, 4)})["velocity"]
    assert tup == {"vx": 1.0, "vy": 2.0, "vz": 3.0, "vyaw": 4.0}


def test_mcu_aliases_and_staleness():
    mcu = build({"mcu": {"is_armed": True, "control_level": 1,
                         "navigation_ready": True, "battery_voltage": 16.23,
                         "error_flags": 0, "stamp_age_s": 0.2}})["mcu"]
    assert mcu["armed"] is True
    assert mcu["battery_v"] == 16.23
    assert mcu["stale"] is False

    stale = build({"mcu": {"armed": True, "stamp_age_s": 2.0}})["mcu"]
    assert stale["stale"] is True


def test_task_aliases():
    task = build({"task": {"status": 1, "current_task_index": 3,
                           "total_tasks": 9,
                           "current_task_name": "follow_line"}})["task"]
    assert task == {"status": 1, "index": 3, "total": 9, "name": "follow_line"}


# ---------------------------------------------------------------------------
# Objects / detections freshness
# ---------------------------------------------------------------------------

def test_objects_freshness_and_normalization():
    obs = build({"objects": [
        {"class": "triangle", "class_id": 7, "instance": 0,
         "world": [2.1, -1.4, 2.0], "confidence": 0.834,
         "num_obs": 14, "age_s": 0.4},
        {"class_name": "gate", "world_x": 1.0, "world_y": 2.0, "world_z": 3.0,
         "age_s": 5.0},                      # stale -> dropped
        {"class_id": 3},                     # no world -> dropped
        {"class": "arrow", "class_id": 5, "world": [0, 0, 1]},  # no age -> kept
    ]})
    objects = obs["objects"]
    assert len(objects) == 2
    assert objects[0]["class"] == "triangle"
    assert objects[0]["world"] == [2.1, -1.4, 2.0]
    assert objects[0]["age_s"] == 0.4
    assert objects[1]["class"] == "arrow"
    assert objects[1]["age_s"] is None


def test_objects_stamp_based_age_and_custom_config():
    obs = build({"objects": [{"class": "x", "world": [0, 0, 0],
                              "stamp": NOW - 3.0}]})
    assert obs["objects"] == []
    cfg = ObservationConfig(objects_max_age_s=5.0)
    obs2 = build_observation({"objects": [{"class": "x", "world": [0, 0, 0],
                                           "stamp": NOW - 3.0}]},
                             now=NOW, config=cfg)
    assert len(obs2["objects"]) == 1


def test_detections_normalized_bbox_with_image_size():
    obs = build({
        "image_size": {"front": (1280, 960)},
        "detections": {"front": [
            {"class": "start", "class_id": 0, "confidence": 0.91,
             "bbox": [256, 288, 768, 672]},
        ]},
    })
    assert obs["detections"]["front"][0]["bbox"] == [0.2, 0.3, 0.6, 0.7]
    assert obs["detections"]["front"][0]["conf"] == 0.91


def test_detections_pixel_bbox_without_image_size_is_omitted():
    obs = build({"detections": {"front": [
        {"class_id": 1, "confidence": 0.5, "bbox": [10, 20, 30, 40]}]}})
    assert "bbox" not in obs["detections"]["front"][0]


def test_detections_stale_camera_is_emptied():
    obs = build({"detections": {
        "front": {"stamp": NOW - 0.5, "detections": [
            {"class_id": 1, "confidence": 0.5, "bbox": [0.1, 0.1, 0.2, 0.2]}]},
        "down": {"stamp": NOW - 10.0, "detections": [
            {"class_id": 2, "confidence": 0.5}]},
    }})
    assert len(obs["detections"]["front"]) == 1
    assert obs["detections"]["down"] == []


def test_detections_plain_list_payload():
    obs = build({"detections": {"down_left": [{"class_id": 3,
                                               "confidence": 1.0,
                                               "bbox": [0.0, 0.0, 1.0, 1.0]}]}})
    assert obs["detections"]["down_left"][0]["class_id"] == 3


# ---------------------------------------------------------------------------
# Line / aruco / last_skill / safety / camera
# ---------------------------------------------------------------------------

def test_line_freshness():
    obs = build({"line": {
        "down_left": {"detected": True, "center_error": 0.1234,
                      "stamp_age_s": 0.5},
        "down_right": {"detected": True, "center_error": 0.5,
                       "stamp_age_s": 9.0},
    }})
    assert obs["line"]["down_left"]["detected"] is True
    assert obs["line"]["down_left"]["center_error"] == 0.123
    assert obs["line"]["down_right"]["detected"] is False
    assert obs["line"]["down_right"]["stale"] is True


def test_aruco_ids_shapes():
    assert build({"aruco_ids": [3, 1, 3]})["aruco_ids"] == [3, 1]
    assert build({"aruco_ids": {"front": [2, 5], "down": [5, 7]}})["aruco_ids"] == [2, 5, 7]
    assert build({"aruco_ids": {"ids": [4]}})["aruco_ids"] == [4]
    assert build({"aruco_ids": None})["aruco_ids"] == []


def test_last_skill_and_safety():
    obs = build({
        "last_skill": {"name": "move_to_point", "success": False,
                       "message": "timeout", "elapsed_s": 6.44},
        "safety": {"estop": False, "actuation_enabled": True,
                   "limits": {"max_depth_m": 3.5, "fence_radius_m": 10.0,
                              "unknown_limit": 1}},
    })
    assert obs["last_skill"] == {"name": "move_to_point", "ok": False,
                                 "message": "timeout", "elapsed_s": 6.44}
    limits = obs["safety"]["limits"]
    assert limits["max_depth_m"] == 3.5
    assert limits["fence_radius_m"] == 10.0
    assert "unknown_limit" not in limits
    assert obs["safety"]["actuation_enabled"] is True

    none_skill = build({})["last_skill"]
    assert none_skill["name"] == "" and none_skill["ok"] is None


def test_camera_ok_forms():
    assert build({"camera_ok": True})["camera_ok"] is True
    assert build({"camera_ok": {"front": True, "down": False}})["camera_ok"] == {
        "front": True, "down": False}
    assert build({"camera_ok": None})["camera_ok"] is None


# ---------------------------------------------------------------------------
# Digest
# ---------------------------------------------------------------------------

def test_observation_digest():
    obs = build({
        "pose": {"x": 1.2345, "y": -0.4, "z": 1.0, "yaw": -12.0,
                 "stamp_age_s": 0.12},
        "mcu": {"stamp_age_s": 0.3},
        "objects": [{"class": "a", "world": [0, 0, 0], "age_s": 0.4},
                    {"class": "b", "world": [0, 0, 0], "age_s": 0.9}],
    })
    digest = observation_digest(obs, front_image="images/00017_front.jpg")
    assert digest["pose"] == [1.234, -0.4, 1.0, -12.0]
    assert digest["objects"] == 2
    assert digest["front_image"] == "images/00017_front.jpg"
    assert digest["stale"] == {"pose_age_s": 0.12, "objects_age_s": 0.4,
                               "mcu_age_s": 0.3}
    json.dumps(digest, allow_nan=False)


def test_observation_digest_empty():
    digest = observation_digest({})
    assert digest["objects"] == 0
    assert digest["stale"]["pose_age_s"] is None


# ---------------------------------------------------------------------------
# ROS-message adapters (duck-typed fakes; no ROS import)
# ---------------------------------------------------------------------------

def _stamp(seconds):
    return SimpleNamespace(sec=int(seconds),
                           nanosec=int((seconds - int(seconds)) * 1e9))


def test_pose_state_from_pose_info():
    msg = SimpleNamespace(
        stamp=_stamp(NOW - 0.1),
        origin_x=10.0, origin_y=20.0, origin_z=6.9, origin_yaw=15.0,
        robot_x=1.2345, robot_y=-0.4, robot_z=1.0,
        robot_roll=0.1234, robot_pitch=-0.5, robot_yaw=-12.345,
        target_x=2.0, target_y=0.0, target_z=0.0, target_yaw=0.0)
    state = pose_state_from_pose_info(msg)
    obs = build_observation({"pose": state}, now=NOW)
    assert obs["pose"]["valid"] is True
    assert obs["pose"]["x"] == 1.234
    assert obs["pose"]["roll"] == 0.12
    assert obs["pose"]["origin"] == [10.0, 20.0, 6.9, 15.0]
    assert obs["pose"]["stamp_age_s"] == 0.1


def test_task_state_from_task_status():
    msg = SimpleNamespace(status=1, current_task_index=3, total_tasks=9,
                          current_task_name="follow_line", error_message="")
    assert task_state_from_task_status(msg) == {
        "status": 1, "index": 3, "total": 9, "name": "follow_line"}


def test_objects_from_object_array():
    obj = SimpleNamespace(class_id=7, instance_id=0, class_name="triangle",
                          world_x=2.1, world_y=-1.4, world_z=2.0,
                          confidence=0.83, num_observations=14)
    msg = SimpleNamespace(header=SimpleNamespace(stamp=_stamp(NOW - 0.4)),
                          objects=[obj])
    objects = objects_from_object_array(msg, now=NOW)
    assert len(objects) == 1
    assert objects[0]["class"] == "triangle"
    assert objects[0]["world"] == [2.1, -1.4, 2.0]
    assert objects[0]["age_s"] == 0.4
    obs = build_observation({"objects": objects}, now=NOW)
    assert obs["objects"][0]["class_id"] == 7


def test_detections_from_detection_array():
    detection = SimpleNamespace(class_id=3, confidence=0.9,
                                bbox_x1=256, bbox_y1=288,
                                bbox_x2=768, bbox_y2=672)
    msg = SimpleNamespace(camera_name="front",
                          header=SimpleNamespace(stamp=_stamp(NOW - 0.2)),
                          detections=[detection])
    detections = detections_from_detection_array(msg, class_names={3: "arrow"})
    assert "front" in detections
    obs = build_observation({"detections": detections,
                             "image_size": {"front": (1280, 960)}}, now=NOW)
    entry = obs["detections"]["front"][0]
    assert entry["class"] == "arrow"
    assert entry["bbox"] == [0.2, 0.3, 0.6, 0.7]
    assert entry["conf"] == 0.9


def test_mcu_state_from_zit_status():
    msg = SimpleNamespace(is_armed=True, control_level=1,
                          navigation_ready=True, battery_voltage=16.2,
                          error_flags=0)
    state = mcu_state_from_zit_status(msg)
    assert state["armed"] is True
    assert state["battery_v"] == 16.2


def test_line_state_from_line_state():
    msg = SimpleNamespace(camera_name="down_left", detected=True,
                          center_error=0.05, heading_error_deg=-2.5,
                          area_ratio=0.13, stamp=_stamp(NOW - 0.3))
    line = line_state_from_line_state(msg)
    assert "down_left" in line
    obs = build_observation({"line": line}, now=NOW)
    assert obs["line"]["down_left"]["detected"] is True


def test_safety_accepts_flat_limit_fields():
    # agent_node passes safety.max_depth_m at the top level, not under limits
    obs = build({"safety": {"estop": True, "actuation_enabled": False,
                            "max_depth_m": 3.0}})
    assert obs["safety"]["limits"]["max_depth_m"] == 3.0
    assert obs["safety"]["estop"] is True


def test_mission_retains_remaining_budget():
    obs = build({"mission": {"step": 9, "remaining_steps": 31,
                              "remaining_time_s": 45.678}})
    assert obs["mission"]["remaining_steps"] == 31
    assert obs["mission"]["remaining_time_s"] == 45.7


def test_localization_evidence_survives_adapter_and_observation():
    obj = SimpleNamespace(class_id=2, instance_id=0, class_name='gate_red_stick',
                          world_x=16., world_y=1., world_z=1., confidence=.99,
                          num_observations=30, last_observed=_stamp(NOW-.25),
                          localization_quality=.62, baseline_m=1.2,
                          effective_baseline_m=.8, parallax_deg=24.,
                          independent_views=5, observation_frames=14,
                          ray_residual_m=.02, support_ratio=.9)
    msg = SimpleNamespace(header=SimpleNamespace(stamp=_stamp(NOW)), objects=[obj])
    entries = objects_from_object_array(msg, now=NOW)
    entry = build({'objects': entries})['objects'][0]
    assert entry['confidence'] == .99
    assert entry['age_s'] == .25  # measurement, not the array broadcast
    assert entry['localization'] == {
        'localization_quality': .62, 'baseline_m': 1.2,
        'effective_baseline_m': .8, 'parallax_deg': 24.,
        'independent_views': 5, 'observation_frames': 14,
        'ray_residual_m': .02, 'support_ratio': .9}
    obj.last_observed = _stamp(NOW-10.)
    assert build({'objects': objects_from_object_array(msg, now=NOW)})['objects'] == []


def test_geometry_absent_is_unknown_and_nonfinite_is_json_safe():
    entry = build({'objects': [{'class': 'x', 'world': [1, 2, 3],
                               'confidence': .99}]})['objects'][0]
    assert all(v is None for v in entry['localization'].values())
    entry = build({'objects': [{'world': [1, 2, 3], 'localization': {
        'localization_quality': float('nan'), 'baseline_m': float('inf')}}]})['objects'][0]
    assert entry['localization']['localization_quality'] is None
    json.dumps(entry, allow_nan=False)


def test_measurement_stamp_fixes_saturated_ray_count_without_refreshing_cache():
    from uv_agent.observation import track_object_updates
    seen = {}
    def receive(stamp, now):
        entries = [{'class_id': 2, 'instance': 0, 'world': [16., 1., 1.],
                    'num_obs': 30, 'last_seen_epoch': stamp}]
        return track_object_updates(entries, seen, now, now-100.)[0]
    assert receive(NOW-.2, NOW)['last_seen_monotonic'] == NOW-100.2
    # Same point and same capped ray count, but a genuinely new measurement.
    assert receive(NOW+.8, NOW+1)['last_seen_monotonic'] == NOW-99.2
    # Republishing the old point must not make it fresh.
    cached = receive(NOW-.2, NOW+10)
    assert build_observation({'objects': [cached]}, now=NOW+10)['objects'] == []
    assert cached['last_seen_monotonic'] == NOW-100.2


def test_legacy_object_freshness_fallback_remains_conservative():
    from uv_agent.observation import track_object_updates
    seen = {}
    old = {'class_id': 2, 'instance': 0, 'world': [16., 1., 1.], 'num_obs': 30}
    track_object_updates([dict(old)], seen, NOW, 100.)
    cached = track_object_updates([dict(old)], seen, NOW+5., 105.)[0]
    assert cached['last_seen_epoch'] == NOW
    assert cached['last_seen_monotonic'] == 100.


def test_duplicate_point_prefers_geometry_over_detector_confidence():
    obs = build({'objects': [
        {'class': 'pole', 'world': [16., 1., 1.], 'instance': 0,
         'confidence': .99, 'localization': {'localization_quality': .1}},
        {'class': 'pole', 'world': [16.01, 1., 1.], 'instance': 1,
         'confidence': .8, 'localization': {'localization_quality': .8}}]})
    assert len(obs['objects']) == 1
    assert obs['objects'][0]['instance'] == 1


def test_image_gate_evidence_is_timestamped_bounded_and_not_a_yolo_relabel():
    evidence={'source':'red_anchor_green_pixels_black_bands',
              'red_bbox':[.28,.2,.32,.8],'green_bbox':[.68,.2,.72,.8],
              'dark_bands':3,'green_row_fraction':.7,'green_detector_class':'yellow_stick'}
    state={'gate_evidence':{'front_left':{'stamp':NOW-.2,'evidence':evidence}}}
    result=build(state)['gate_evidence']['front_left']
    assert result['green_detector_class']=='yellow_stick'
    assert result['center_error']==0
    assert result['stamp']==NOW-.2
    state['gate_evidence']['front_left']['stamp']=NOW-1.
    assert build(state)['gate_evidence']=={}
    state['gate_evidence']['front_left']['stamp']=NOW+.1
    assert build(state)['gate_evidence']=={}
    state['gate_evidence']['front_left']['stamp']=NOW
    evidence['green_bbox']=[float('nan'),.2,.72,.8]
    assert build(state)['gate_evidence']=={}
