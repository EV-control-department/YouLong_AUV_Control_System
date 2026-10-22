"""uv_agent entry point: agent / skill_server / agent_supervisor.

The system presets (sim_bringup.py / real_bringup.py) only include this file and
gate it with ``enable_llm_agent``; they do not declare nodes themselves.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _config_dir():
    try:
        return os.path.join(get_package_share_directory('uv_agent'), 'config')
    except Exception:  # running from source tree before install
        here = os.path.dirname(os.path.abspath(__file__))
        return os.path.abspath(os.path.join(here, '..', 'config'))


def generate_launch_description():
    share = _config_dir()
    default_safety = os.path.join(share, 'safety_limits.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('backend', default_value='auto',
                              description='LLM backend: auto | online | local | mock'),
        DeclareLaunchArgument('mission', default_value='',
                              description='Mission description (natural language or JSON steps)'),
        DeclareLaunchArgument('mission_profile', default_value='',
                              description='Opt-in YAML phase constraints + pre-launch survey'),
        DeclareLaunchArgument('auto_start', default_value='false'),
        DeclareLaunchArgument('actuation_enabled', default_value='false'),
        DeclareLaunchArgument('mode', default_value='llm_driven',
                              description='llm_driven | hybrid (hybrid lands later)'),
        DeclareLaunchArgument('image_source', default_value='none',
                              description='none | mock | mjpeg | ros'),
        DeclareLaunchArgument('mjpeg_front_url', default_value='http://127.0.0.1:8090/front'),
        DeclareLaunchArgument('mjpeg_down_url', default_value='http://127.0.0.1:8090/down'),
        DeclareLaunchArgument('online_base_url', default_value=''),
        DeclareLaunchArgument('online_model', default_value=''),
        DeclareLaunchArgument('online_api_key_env', default_value='AGENT_LLM_API_KEY'),
        DeclareLaunchArgument('online_timeout_s', default_value='60.0',
                              description='Backend HTTP timeout [s]; the agent watchdog uses '
                                          'timeout+15 for its thinking-phase limit'),
        DeclareLaunchArgument('youlong_root', default_value=''),
        DeclareLaunchArgument('store_images', default_value='false'),
        DeclareLaunchArgument('max_steps', default_value='40'),
        DeclareLaunchArgument('mission_timeout_s', default_value='300.0'),
        DeclareLaunchArgument('loop_period_s', default_value='0.2'),
        DeclareLaunchArgument('mock_script', default_value='',
                              description='JSON list of scripted decisions for backend:=mock'),
        DeclareLaunchArgument('mock_script_file', default_value='',
                              description='File with the mock decision script (backend:=mock)'),
        DeclareLaunchArgument('safety_config', default_value=default_safety,
                              description='Safety-limit YAML shared by skill_server and agent '
                                          '(override for a different pool/fence)'),

        Node(
            package='uv_agent', executable='skill_server', name='skill_server',
            output='screen',
            parameters=[{
                'actuation_enabled': LaunchConfiguration('actuation_enabled'),
                'safety_config': ParameterValue(LaunchConfiguration('safety_config'),
                                                value_type=str),
                'mission_profile': ParameterValue(LaunchConfiguration('mission_profile'),value_type=str),
                'max_goal_timeout_s': 180.0,
                'pose_max_age_s': 0.5,
                'macro_dir': os.path.join(share, 'skills'),
            }],
        ),
        Node(
            package='uv_agent', executable='agent', name='agent',
            output='screen',
            parameters=[{
                'backend': ParameterValue(LaunchConfiguration('backend'),
                                          value_type=str),
                'mission': ParameterValue(LaunchConfiguration('mission'),
                                          value_type=str),
                'mission_profile': ParameterValue(LaunchConfiguration('mission_profile'),
                                                  value_type=str),
                'auto_start': LaunchConfiguration('auto_start'),
                'actuation_enabled': LaunchConfiguration('actuation_enabled'),
                'mode': ParameterValue(LaunchConfiguration('mode'),
                                          value_type=str),
                'image_source': ParameterValue(LaunchConfiguration('image_source'),
                                          value_type=str),
                'mjpeg_front_url': ParameterValue(LaunchConfiguration('mjpeg_front_url'),
                                          value_type=str),
                'mjpeg_down_url': ParameterValue(LaunchConfiguration('mjpeg_down_url'),
                                          value_type=str),
                'online_base_url': ParameterValue(LaunchConfiguration('online_base_url'),
                                          value_type=str),
                'online_model': ParameterValue(LaunchConfiguration('online_model'),
                                          value_type=str),
                'online_api_key_env': ParameterValue(LaunchConfiguration('online_api_key_env'),
                                          value_type=str),
                'online_timeout_s': ParameterValue(
                    LaunchConfiguration('online_timeout_s'), value_type=float),
                'youlong_root': ParameterValue(LaunchConfiguration('youlong_root'),
                                          value_type=str),
                'store_images': LaunchConfiguration('store_images'),
                'max_steps': ParameterValue(LaunchConfiguration('max_steps'),
                                            value_type=int),
                'mission_timeout_s': ParameterValue(
                    LaunchConfiguration('mission_timeout_s'), value_type=float),
                'loop_period_s': ParameterValue(LaunchConfiguration('loop_period_s'),
                                                value_type=float),
                'backend_config': os.path.join(share, 'agent_backend.yaml'),
                'safety_config': ParameterValue(LaunchConfiguration('safety_config'),
                                                value_type=str),
                'macro_dir': os.path.join(share, 'skills'),
                'mock_script': ParameterValue(LaunchConfiguration('mock_script'),
                                          value_type=str),
                'mock_script_file': ParameterValue(LaunchConfiguration('mock_script_file'),
                                          value_type=str),
            }],
        ),
        Node(
            package='uv_agent', executable='agent_supervisor',
            name='agent_supervisor', output='screen',
            parameters=[{'heartbeat_timeout_s': 1.5,
                         # Online Qwen3.5-9B can legitimately take tens of seconds
                         # per decision (plus one retry); 40 s was too tight.
                         'thinking_stall_s': 120.0}],
        ),
    ])
