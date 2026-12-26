"""Simulation bringup (SIL by default) -- the simulated counterpart of real_bringup.

This preset declares **no nodes**: it orchestrates the entry points owned by each
package (``uv_sim``, ``uv_control``, ``uv_perception``, ``uv_nav``, ``uv_task``,
``uv_hm``) plus the Stonefish engine, which is included through its own launch
file.  Adding or splitting a node therefore never means editing this file.

The retired ``uv_bringup sim_core.py`` (engine + simulated MCU, nothing else) is
now the same entry point with the upper layers switched off::

    ros2 launch uv_sim_bringup sim_bringup.py enable_motion:=false enable_ai:=false

``workspace_auv`` no longer ships any simulation entry point at all.
"""

from launch import LaunchDescription
from launch.actions import LogInfo
from launch.substitutions import LaunchConfiguration, PythonExpression

from uv_bringup.launch_common import arg, include
from uv_sim_bringup.stonefish_common import (
    engine,
    resolve_simulation_data,
    scenario_check,
)


def generate_launch_description():
    data_dir, warnings = resolve_simulation_data()

    return LaunchDescription([
        arg('scenario_desc', 'wuurc_murc_2026_auv.scn',
            'Stonefish scenario file name (in the Data/ directory)'),
        arg('headless', 'false',
            'Use the console simulator: no rendering window, and no camera images '
            '(the console engine rejects camera sensors)'),
        arg('simulation_rate', '100.0',
            'Physics rate in steps/s (fixed step). Keep it positive: 0 stops the '
            'simulation loop and nothing is published (see stonefish_notes.md)'),
        arg('window_res_x', '2560', 'Simulator window width (GPU mode only)'),
        arg('window_res_y', '1440', 'Simulator window height (GPU mode only)'),
        arg('rendering_quality', 'high',
            'Rendering quality low/medium/high (GPU mode only)'),

        arg('enable_mcu', 'true',
            'Enable the simulated MCU side (uv_sim: sensor relays + nav_sim + '
            'mcu_sim + camera_relay)'),
        arg('enable_motion', 'true',
            'Enable basic_motion (the motion action server)'),
        arg('enable_ai', 'true', 'Enable AI perception nodes'),
        arg('perception_model_path', '',
            'YOLO weights for perception (empty = repo default WUURC model; '
            'SAUVC finals: workspace_auv/src/datas/SAUVC_sim52.pt)'),
        arg('perception_class_names_json', '',
            'JSON class-id -> name mapping consumed by uv_perception/position'),
        arg('perception_down_camera_offset_z', '0.0645',
            'Actual down-camera lens body-z offset for the selected simulation model'),
        arg('enable_nav', 'false', 'Enable navigation node'),
        arg('enable_task', 'false', 'Enable task runner'),
        arg('debug_mode', 'false',
            'Enable the task_runner debug mode: the /task/exec service, which '
            'runs a single task by name with JSON params (how a human drives the '
            'vehicle step by step). Only forwarded to uv_task/task_launch.py'),
        arg('laser_attenuation_c', '0.0',
            'Water attenuation coefficient [1/m] for the line laser (laser_sim): '
            '0 disables it, ~0.05 clear ocean, ~0.2 coastal, ~0.5 turbid harbour, '
            '>=1 muddy. Limits the effective range of the laser stripe'),
        arg('camera_optical_preset', 'clean',
            'Underwater optical degradation preset in camera_relay: '
            'clean | pool_daylight | harsh_glare | domain_rand'),
        arg('camera_sun_azimuth_deg', '30.0',
            'Sun azimuth angle [deg] for directional solar veiling glare in camera_relay'),
        arg('camera_sun_elevation_deg', '65.0',
            'Sun elevation angle [deg] for directional solar veiling glare in camera_relay'),
        arg('camera_optical_seed', '0',
            'Deterministic RNG seed for camera_relay underwater optical domain randomization'),
        arg('camera_frame_drop_prob', '0.0',
            'Probability [0..0.8] of dropping a stitched camera frame in camera_relay'),
        arg('dvl_scale_error', '0.0',
            'Max per-run fractional DVL velocity scale bias in dvl_sim'),
        arg('dvl_dropout_prob', '0.0',
            'Probability [0..0.8] of marking a DVL velocity sample invalid in dvl_sim'),
        arg('mcu_thruster_jitter', '0.0',
            'Max per-thruster fractional gain asymmetry in mcu_sim'),
        arg('sim_disturb_seed', '0',
            'Deterministic RNG seed for dvl_sim/mcu_sim/odom_sim disturbance models'),
        arg('odom_xy_drift_mps', '0.0',
            'Constant random-direction XY drift rate [m/s] in odom_sim'),
        arg('odom_scale_error', '0.0',
            'Max per-axis fractional XY scale bias in odom_sim'),
        arg('odom_xy_noise_std', '0.0',
            'Per-sample Gaussian XY jitter std [m] in odom_sim'),
        arg('odom_dvl_scale', '1.0', 'Multiplicative DVL XY velocity scale in odom_sim'),
        arg('odom_dvl_yaw_offset_deg', '0.0', 'DVL installation yaw misalignment [deg] in odom_sim'),
        arg('odom_dvl_rate_hz', '0.0', 'DVL ZOH update rate [Hz] in odom_sim'),
        arg('odom_dvl_vel_noise_std', '0.0', 'DVL velocity white noise std [m/s] in odom_sim'),
        arg('odom_dvl_min_altitude_m', '0.0', 'Min bottom-lock altitude [m] in odom_sim'),
        arg('odom_dvl_dropout_prob', '0.0', 'Per-update DVL dropout hold prob in odom_sim'),
        arg('odom_depth_quant_m', '0.0', 'Depth quantization step [m] in odom_sim'),
        arg('odom_xy_att_lag_s', '0.0', 'External INS XY/attitude transport lag [s] in odom_sim'),
        arg('odom_depth_lag_s', '0.0', 'Pressure depth transport lag [s] in odom_sim'),
        arg('odom_dvl_fault_enabled', 'false', 'Enable empirical occasional DVL fault injector in odom_sim'),
        arg('odom_midwater_spike_rate_hz', '0.0', 'Mid-water false-lock spike rate [Hz] in odom_sim'),
        arg('enable_dvl_guard', 'false', 'Route odom_sim through uv_dvl_mitigation S5LightGuard closed-loop'),

        # ── uv_agent (camera-LLM agent, MVP) ──────────────────────────────
        arg('enable_llm_agent', 'false',
            'Enable the camera-LLM agent stack (uv_agent: agent + skill_server + '
            'agent_supervisor). Default off; actuation is a second explicit gate'),
        arg('llm_backend', 'auto',
            'LLM backend: auto | online | local | mock (online uses env '
            'AGENT_LLM_*; local = llama.cpp at 127.0.0.1:8080)'),
        arg('llm_mission', '',
            'Mission description passed to the agent (empty = no auto start)'),
        arg('llm_auto_start', 'false', 'Start the mission as soon as the agent is ready'),
        arg('llm_actuation_enabled', 'false',
            'Allow motion skills from the agent (shadow mode if false)'),
        arg('llm_image_source', 'none',
            'Agent camera source: none | mock | mjpeg | ros'),
        arg('llm_online_base_url', '',
            'OpenAI-compatible base URL for backend:=online (empty = config/env)'),
        arg('llm_online_model', '', 'Model name for backend:=online'),
        arg('llm_online_api_key_env', 'AGENT_LLM_API_KEY',
            'Env var holding the online API key'),
        arg('llm_mock_script', '',
            'JSON list of scripted decisions for backend:=mock (key-less E2E)'),
        arg('llm_mock_script_file', '',
            'File containing the mock decision script (alternative to llm_mock_script)'),

        LogInfo(msg=['Stonefish asset directory: ', data_dir]),
        *[LogInfo(msg=['[sim] ', warning]) for warning in warnings],
        scenario_check(data_dir),

        engine(data_dir),
        include('uv_sim', 'bridge_launch.py',
                arguments={
                    'laser_attenuation_c': LaunchConfiguration('laser_attenuation_c'),
                    'camera_optical_preset': LaunchConfiguration('camera_optical_preset'),
                    'camera_sun_azimuth_deg': LaunchConfiguration('camera_sun_azimuth_deg'),
                    'camera_sun_elevation_deg': LaunchConfiguration('camera_sun_elevation_deg'),
                    'camera_optical_seed': LaunchConfiguration('camera_optical_seed'),
                    'camera_frame_drop_prob': LaunchConfiguration('camera_frame_drop_prob'),
                    'dvl_scale_error': LaunchConfiguration('dvl_scale_error'),
                    'dvl_dropout_prob': LaunchConfiguration('dvl_dropout_prob'),
                    'mcu_thruster_jitter': LaunchConfiguration('mcu_thruster_jitter'),
                    'sim_disturb_seed': LaunchConfiguration('sim_disturb_seed'),
                    'odom_xy_drift_mps': LaunchConfiguration('odom_xy_drift_mps'),
                    'odom_scale_error': LaunchConfiguration('odom_scale_error'),
                    'odom_xy_noise_std': LaunchConfiguration('odom_xy_noise_std'),
                    'odom_dvl_scale': LaunchConfiguration('odom_dvl_scale'),
                    'odom_dvl_yaw_offset_deg': LaunchConfiguration('odom_dvl_yaw_offset_deg'),
                    'odom_dvl_rate_hz': LaunchConfiguration('odom_dvl_rate_hz'),
                    'odom_dvl_vel_noise_std': LaunchConfiguration('odom_dvl_vel_noise_std'),
                    'odom_dvl_min_altitude_m': LaunchConfiguration('odom_dvl_min_altitude_m'),
                    'odom_dvl_dropout_prob': LaunchConfiguration('odom_dvl_dropout_prob'),
                    'odom_depth_quant_m': LaunchConfiguration('odom_depth_quant_m'),
                    'odom_xy_att_lag_s': LaunchConfiguration('odom_xy_att_lag_s'),
                    'odom_depth_lag_s': LaunchConfiguration('odom_depth_lag_s'),
                    'odom_dvl_fault_enabled': LaunchConfiguration('odom_dvl_fault_enabled'),
                    'odom_midwater_spike_rate_hz': LaunchConfiguration('odom_midwater_spike_rate_hz'),
                    'enable_dvl_guard': LaunchConfiguration('enable_dvl_guard'),
                },
                when='enable_mcu'),
        include('uv_control', 'control_launch.py', when='enable_motion'),
        include('uv_hm','hm_launch.py',arguments={'enable_agent':'false'},when='enable_motion'),
        include('uv_perception', 'perception_launch.py',
                arguments={
                    'sim_mode': 'true',
                    'model_path': LaunchConfiguration('perception_model_path'),
                    'class_names_json': LaunchConfiguration(
                        'perception_class_names_json'),
                    'down_camera_offset_z': LaunchConfiguration('perception_down_camera_offset_z'),
                },
                when='enable_ai'),
        include('uv_nav', 'nav_launch.py', when='enable_nav'),
        include('uv_task', 'task_launch.py',
                arguments={'debug_mode': PythonExpression([
                    "'true' if ('", LaunchConfiguration('debug_mode'),
                    "'.lower() == 'true' or '", LaunchConfiguration('enable_llm_agent'),
                    "'.lower() == 'true') else 'false'"
                ])},
                when='enable_task'),
        include('uv_agent', 'agent_launch.py',
                arguments={
                    'backend': LaunchConfiguration('llm_backend'),
                    'mission': LaunchConfiguration('llm_mission'),
                    'auto_start': LaunchConfiguration('llm_auto_start'),
                    'actuation_enabled': LaunchConfiguration('llm_actuation_enabled'),
                    'image_source': LaunchConfiguration('llm_image_source'),
                    'online_base_url': LaunchConfiguration('llm_online_base_url'),
                    'online_model': LaunchConfiguration('llm_online_model'),
                    'online_api_key_env': LaunchConfiguration('llm_online_api_key_env'),
                    'mock_script': LaunchConfiguration('llm_mock_script'),
                    'mock_script_file': LaunchConfiguration('llm_mock_script_file'),
                },
                when='enable_llm_agent'),
    ])
