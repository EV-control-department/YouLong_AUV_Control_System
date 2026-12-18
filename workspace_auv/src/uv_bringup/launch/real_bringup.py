"""Real-hardware bringup -- the only system entry point that ships in workspace_auv.

This file declares **no nodes** of its own.  Every node belongs to the package
that owns it, and this preset only orchestrates those entry points through
``uv_bringup.launch_common``.

Invariant: this file (and ``workspace_auv`` as a whole) must stay free of any
simulation dependency, so the control stack builds and launches with **no**
``workspace_sim`` overlay at all.  The simulation presets live in
``workspace_sim``'s ``uv_sim_bringup`` package.  Both facts are machine-checked
(``scripts/check_docs_contract.py`` and the launch-contract tests).

Note on navigator: it takes its pose from ``/basic_motion/pose_info``, so
``basic_motion`` must be running and must have received a START goal before
``/nav/navigate_to`` will plan.
"""

from launch import LaunchDescription
from launch.actions import LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration

from uv_bringup.launch_common import arg, include


def _warn_if_nav_enabled(context):
    """Emit a heads-up when the navigator is enabled."""
    if context.launch_configurations.get('enable_nav', 'false').lower() == 'true':
        return [LogInfo(msg=(
            '[real_bringup] navigator enabled: its pose source is '
            '/basic_motion/pose_info -- make sure basic_motion is up and a START '
            'goal has been sent, otherwise /nav/navigate_to will refuse to plan.'
        ))]
    return []


def generate_launch_description():
    return LaunchDescription([
        arg('enable_agent', 'true',
            'Start the micro-ROS agent that links the MCU over serial'),
        arg('enable_motion', 'true',
            'Enable basic_motion (the motion action server)'),
        arg('enable_ai', 'true', 'Enable AI perception nodes'),
        arg('enable_nav', 'false',
            'Enable navigation node (needs basic_motion + START for pose)'),
        arg('enable_task', 'false', 'Enable task runner'),
        arg('enable_llm_agent', 'false',
            'Enable the camera-LLM agent stack (uv_agent: agent + skill_server + '
            'agent_supervisor). Default off; actuation is a second explicit gate'),
        arg('llm_backend', 'auto',
            'LLM backend: auto | online | local | mock'),
        arg('llm_mission', '', 'Mission description passed to the agent'),
        arg('llm_auto_start', 'false', 'Start the mission as soon as the agent is ready'),
        arg('llm_actuation_enabled', 'false',
            'Allow motion skills from the agent (shadow mode if false)'),
        arg('llm_image_source', 'mjpeg',
            'Agent camera source: mjpeg (real vision) | mock | ros | none'),
        arg('llm_online_base_url', '',
            'OpenAI-compatible base URL for backend:=online (empty = config/env)'),
        arg('llm_online_model', '', 'Model name for backend:=online'),
        arg('llm_online_api_key_env', 'AGENT_LLM_API_KEY',
            'Env var holding the online API key'),
        arg('llm_mock_script', '', 'Scripted decisions for backend:=mock'),
        arg('llm_mock_script_file', '',
            'File containing the mock decision script (alternative to llm_mock_script)'),

        OpaqueFunction(function=_warn_if_nav_enabled),

        include('uv_hm', 'hm_launch.py',
                arguments={'enable_agent': LaunchConfiguration('enable_agent')}),
        include('uv_control', 'control_launch.py', when='enable_motion'),
        include('uv_perception', 'perception_launch.py',
                arguments={'sim_mode': 'false'}, when='enable_ai'),
        include('uv_nav', 'nav_launch.py', when='enable_nav'),
        include('uv_task', 'task_launch.py',
                # Owner arbitration: with the LLM agent enabled the task list
                # must not auto-start and steal the boat.  debug_mode keeps
                # task_runner idle until a human calls /task/exec.
                arguments={'debug_mode': LaunchConfiguration('enable_llm_agent')},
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
