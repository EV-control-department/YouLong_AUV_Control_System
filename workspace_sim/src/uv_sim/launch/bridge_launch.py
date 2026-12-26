"""uv_sim entry point: the simulation-side nodes that stand in for hardware.

Eight nodes, one responsibility each (T5's seven, plus ``laser_sim`` for the
line laser in the vehicle scene):

=====================================  ==========================================
``odom_sim`` / ``imu_sim``             ``/auv/*`` -> ``/sim/sensor/*`` relays
``dvl_sim`` / ``pressure_sim``         (the DVL one is AQUA-SLAM's adapter)
``nav_sim``                            ``/sim/sensor/*`` -> ``/zit6/state/{pos,vel}``
                                       (SIL) or ``/zit6/sim/nav`` (HIL)
``mcu_sim``                            setpoints -> PID -> mixing -> thrusters,
                                       plus ``/zit6/state/{status,thr,zithbt}``
``camera_relay``                       images -> ``/auv/*_cam/*`` (+ stitching)
``laser_sim``                          line-laser ``LaserScan`` -> stripe points
=====================================  ==========================================

``hil_mode`` is the **single** knob for the SIL/HIL switch (there used to be one
``sim_bridge`` with an internal branch; now the mode is composed from the nodes):

* ``hil_mode:=false`` (default, the acceptance path) starts all eight.
* ``hil_mode:=true`` starts six: ``dvl_sim``/``pressure_sim`` are skipped because
  the real MCU subscribes ``/auv/*`` directly, and ``nav_sim`` is started with
  ``publish_sim_nav:=true, publish_state:=false`` so the MCU keeps ownership of
  ``/zit6/state/*`` (invariant I2).  ``mcu_sim`` becomes a thrust relay.
  ``laser_sim`` runs in both modes -- like ``camera_relay`` it adapts a
  *simulated* sensor, not part of the MCU contract, and nothing on the real
  vehicle owns it.

``nav_sim``'s two roles are derived from ``hil_mode`` here rather than exposed as
extra launch arguments: two knobs that must agree is exactly the failure mode I2
is about.  The node also refuses to start if both are true (direct ``ros2 run``).

Lives here rather than in the preset so that the node set stays owned by the
package; the presets only decide whether to include this file.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

HIL = LaunchConfiguration('hil_mode')


def generate_launch_description():
    # launch_ros coerces a substitution's text to the declared parameter type, so
    # 'True'/'False' become booleans (the same mechanism the pre-T5 single-node
    # launch relied on for hil_mode).
    publish_state = PythonExpression(["'", HIL, "' == 'false'"])

    return LaunchDescription([
        DeclareLaunchArgument(
            'hil_mode', default_value='false',
            description=(
                'true: a real MCU owns PID, mixing and /zit6/state/* -- only the '
                'sensor relays needed for the sim/nav injection, the thrust relay '
                'and the camera relay start; false: simulate the MCU'
            )),
        DeclareLaunchArgument(
            'pid_config_file', default_value='',
            description=(
                'YAML file with the PID gains for the simulated MCU; empty means '
                'the packaged uv_sim/config/sim_pid.yaml'
            )),
        DeclareLaunchArgument(
            'laser_attenuation_c', default_value='0.0',
            description=(
                'Water attenuation coefficient [1/m] for the line laser '
                '(laser_sim). 0 disables the model; ~0.05 clear ocean, ~0.2 '
                'coastal, ~0.5 turbid harbour, >=1 muddy. The far end of the '
                'stripe thins out instead of stopping at a hard cutoff'
            )),

        DeclareLaunchArgument(
            'camera_eye_width', default_value='640',
            description=(
                'Per-eye output width [px] for stitched /auv/*_cam/stitched images '
                '(640 -> 1280x480 front / 1280x360 down, matching YOLO imgsz=640; '
                '0 keeps native Stonefish resolution)'
            )),
        DeclareLaunchArgument(
            'camera_max_fps', default_value='15.0',
            description=(
                'Rate cap [Hz] per camera for stitched /auv/*_cam/stitched* topics '
                '(0 = unlimited; 15.0 Hz JPEG keeps Wi-Fi load light while smooth)'
            )),
        DeclareLaunchArgument(
            'camera_publish_per_eye', default_value='false',
            description=(
                'Republish the four unresized /auv/*_cam/{left,right} topics '
                '(off by default; stack nodes subscribe to /auv/*_cam/stitched*)'
            )),
        DeclareLaunchArgument(
            'camera_publish_raw_stitched', default_value='false',
            description=(
                'Publish uncompressed sensor_msgs/Image on /auv/*_cam/stitched '
                '(off by default when compressed JPEG transport is enabled)'
            )),
        DeclareLaunchArgument(
            'camera_publish_compressed', default_value='true',
            description=(
                'Publish JPEG sensor_msgs/CompressedImage on /auv/*_cam/stitched/compressed'
            )),
        DeclareLaunchArgument(
            'camera_jpeg_quality', default_value='75',
            description='JPEG quality (10-95) for compressed stitched topics',
        ),
        DeclareLaunchArgument(
            'camera_optical_preset', default_value='clean',
            description=(
                'Underwater optical degradation preset for camera_relay '
                '(clean | pool_daylight | harsh_glare | domain_rand)'
            ),
        ),
        DeclareLaunchArgument(
            'camera_sun_azimuth_deg', default_value='30.0',
            description='Sun azimuth [deg] used for directional solar glare in camera_relay',
        ),
        DeclareLaunchArgument(
            'camera_sun_elevation_deg', default_value='65.0',
            description='Sun elevation [deg] used for directional solar glare in camera_relay',
        ),
        DeclareLaunchArgument(
            'camera_optical_seed', default_value='0',
            description='Deterministic RNG seed for camera_relay optical randomization',
        ),
        DeclareLaunchArgument(
            'camera_frame_drop_prob', default_value='0.0',
            description='Probability [0..0.8] of dropping a stitched camera frame in camera_relay',
        ),
        DeclareLaunchArgument(
            'dvl_scale_error', default_value='0.0',
            description='Max per-run fractional DVL velocity scale bias [0..0.2] in dvl_sim',
        ),
        DeclareLaunchArgument(
            'dvl_dropout_prob', default_value='0.0',
            description='Probability [0..0.8] of marking a DVL velocity sample invalid in dvl_sim',
        ),
        DeclareLaunchArgument(
            'mcu_thruster_jitter', default_value='0.0',
            description='Max per-thruster fractional gain asymmetry [0..0.4] in mcu_sim',
        ),
        DeclareLaunchArgument(
            'sim_disturb_seed', default_value='0',
            description='Deterministic RNG seed for dvl_sim/mcu_sim/odom_sim disturbance models',
        ),
        DeclareLaunchArgument(
            'odom_xy_drift_mps', default_value='0.0',
            description='Constant random-direction XY drift rate [m/s] in odom_sim',
        ),
        DeclareLaunchArgument(
            'odom_scale_error', default_value='0.0',
            description='Max per-axis fractional XY scale bias in odom_sim',
        ),
        DeclareLaunchArgument(
            'odom_xy_noise_std', default_value='0.0',
            description='Per-sample Gaussian XY jitter std [m] in odom_sim',
        ),
        DeclareLaunchArgument('odom_dvl_scale', default_value='1.0', description='Multiplicative DVL XY velocity scale in odom_sim'),
        DeclareLaunchArgument('odom_dvl_yaw_offset_deg', default_value='0.0', description='DVL installation yaw misalignment [deg] in odom_sim'),
        DeclareLaunchArgument('odom_dvl_rate_hz', default_value='0.0', description='DVL ZOH update rate [Hz] in odom_sim (0=passthrough)'),
        DeclareLaunchArgument('odom_dvl_vel_noise_std', default_value='0.0', description='DVL velocity white noise std [m/s] in odom_sim'),
        DeclareLaunchArgument('odom_dvl_min_altitude_m', default_value='0.0', description='Min bottom-lock altitude [m] in odom_sim'),
        DeclareLaunchArgument('odom_dvl_dropout_prob', default_value='0.0', description='Per-update DVL dropout hold prob in odom_sim'),
        DeclareLaunchArgument('odom_depth_quant_m', default_value='0.0', description='Depth quantization step [m] in odom_sim'),
        DeclareLaunchArgument('odom_xy_att_lag_s', default_value='0.0', description='External INS XY/attitude transport lag [s] in odom_sim'),
        DeclareLaunchArgument('odom_depth_lag_s', default_value='0.0', description='Pressure depth transport lag [s] in odom_sim'),
        DeclareLaunchArgument('odom_dvl_fault_enabled', default_value='false', description='Enable empirical occasional DVL fault injector in odom_sim'),
        DeclareLaunchArgument('odom_midwater_spike_rate_hz', default_value='0.0', description='Mid-water false-lock spike rate [Hz] in odom_sim'),
        DeclareLaunchArgument('enable_dvl_guard', default_value='false', description='Route odom_sim through uv_dvl_mitigation S5LightGuard closed-loop'),

        Node(package='uv_sim',executable='flare_contact_sim',name='flare_contact_sim',output='screen'),
        Node(package='uv_sim',executable='indicator_sim',name='indicator_sim',output='screen'),
        Node(
            package='uv_sim',
            executable='odom_sim',
            name='odom_sim',
            output='screen',
            parameters=[{
                'output_topic': PythonExpression([
                    "'/sim/sensor/odom_raw' if '",
                    LaunchConfiguration('enable_dvl_guard'),
                    "'.lower() == 'true' else '/sim/sensor/odom'"
                ]),
                'xy_drift_rate_mps': LaunchConfiguration('odom_xy_drift_mps'),
                'scale_error': LaunchConfiguration('odom_scale_error'),
                'xy_noise_std': LaunchConfiguration('odom_xy_noise_std'),
                'noise_seed': LaunchConfiguration('sim_disturb_seed'),
                'dvl_scale': LaunchConfiguration('odom_dvl_scale'),
                'dvl_yaw_offset_deg': LaunchConfiguration('odom_dvl_yaw_offset_deg'),
                'dvl_rate_hz': LaunchConfiguration('odom_dvl_rate_hz'),
                'dvl_vel_noise_std': LaunchConfiguration('odom_dvl_vel_noise_std'),
                'dvl_min_altitude_m': LaunchConfiguration('odom_dvl_min_altitude_m'),
                'dvl_dropout_prob': LaunchConfiguration('odom_dvl_dropout_prob'),
                'depth_quant_m': LaunchConfiguration('odom_depth_quant_m'),
                'xy_att_lag_s': LaunchConfiguration('odom_xy_att_lag_s'),
                'depth_lag_s': LaunchConfiguration('odom_depth_lag_s'),
                'dvl_fault_enabled': LaunchConfiguration('odom_dvl_fault_enabled'),
                'dvl_midwater_spike_rate_hz': LaunchConfiguration('odom_midwater_spike_rate_hz'),
            }],
        ),
        Node(
            package='uv_dvl_mitigation',
            executable='fusion_nav',
            name='fusion_nav',
            output='screen',
            condition=IfCondition(LaunchConfiguration('enable_dvl_guard')),
            parameters=[{
                'estimator': 's5',
                'closed_loop_odom': True,
            }],
        ),
        Node(
            package='uv_sim',
            executable='imu_sim',
            name='imu_sim',
            output='screen',
        ),
        Node(
            package='uv_sim',
            executable='dvl_sim',
            name='dvl_sim',
            output='screen',
            condition=UnlessCondition(HIL),
            parameters=[{
                'scale_error': LaunchConfiguration('dvl_scale_error'),
                'dropout_prob': LaunchConfiguration('dvl_dropout_prob'),
                'noise_seed': LaunchConfiguration('sim_disturb_seed'),
            }],
        ),
        Node(
            package='uv_sim',
            executable='pressure_sim',
            name='pressure_sim',
            output='screen',
            condition=UnlessCondition(HIL),
        ),
        Node(
            package='uv_sim',
            executable='nav_sim',
            name='nav_sim',
            output='screen',
            parameters=[{
                'publish_state': publish_state,
                'publish_sim_nav': HIL,
            }],
        ),
        Node(
            package='uv_sim',
            executable='mcu_sim',
            name='mcu_sim',
            output='screen',
            parameters=[{
                'hil_mode': HIL,
                'heartbeat_timeout': 1.0,
                'pid_config_file': LaunchConfiguration('pid_config_file'),
                'thruster_gain_jitter': LaunchConfiguration('mcu_thruster_jitter'),
                'noise_seed': LaunchConfiguration('sim_disturb_seed'),
            }],
        ),
        Node(
            package='uv_sim',
            executable='camera_relay',
            name='camera_relay',
            output='screen',
            parameters=[{
                'output_eye_width': LaunchConfiguration('camera_eye_width'),
                'max_stitched_fps': LaunchConfiguration('camera_max_fps'),
                'publish_per_eye': LaunchConfiguration('camera_publish_per_eye'),
                'publish_raw_stitched': LaunchConfiguration('camera_publish_raw_stitched'),
                'publish_compressed': LaunchConfiguration('camera_publish_compressed'),
                'jpeg_quality': LaunchConfiguration('camera_jpeg_quality'),
                'optical_preset': LaunchConfiguration('camera_optical_preset'),
                'sun_azimuth_deg': LaunchConfiguration('camera_sun_azimuth_deg'),
                'sun_elevation_deg': LaunchConfiguration('camera_sun_elevation_deg'),
                'optical_seed': LaunchConfiguration('camera_optical_seed'),
                'frame_drop_prob': LaunchConfiguration('camera_frame_drop_prob'),
            }],
        ),
        Node(
            package='uv_sim',
            executable='laser_sim',
            name='laser_sim',
            output='screen',
            parameters=[{
                'attenuation_c': LaunchConfiguration('laser_attenuation_c'),
            }],
        ),
    ])
