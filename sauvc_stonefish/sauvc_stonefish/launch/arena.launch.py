"""Use the official stonefish_ros2 executable CLI; resolves installed data paths."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def _launch(context):
    share=Path(get_package_share_directory('sauvc_stonefish'))
    scene=LaunchConfiguration('scene').perform(context)
    custom=LaunchConfiguration('scenario_file').perform(context)
    path=Path(custom).expanduser() if custom else share/'data'/'scenarios'/(scene+'.scn')
    if not path.is_file():
        raise RuntimeError('Scenario file not found: '+str(path))
    return [Node(package='stonefish_ros2',executable='stonefish_simulator',
                 namespace='stonefish_ros2',name='stonefish_simulator',
                 arguments=[str(share/'data')+'/',str(path.resolve()),
                            LaunchConfiguration('simulation_rate'),
                            LaunchConfiguration('window_res_x'),LaunchConfiguration('window_res_y'),
                            LaunchConfiguration('rendering_quality')],output='screen')]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scene',default_value='finals',choices=['finals','qualification','drop_test']),
        DeclareLaunchArgument('scenario_file',default_value='',description='Optional absolute path to combined arena + your robot scenario.'),
        DeclareLaunchArgument('simulation_rate',default_value='240.0'),
        DeclareLaunchArgument('window_res_x',default_value='1280'),
        DeclareLaunchArgument('window_res_y',default_value='800'),
        DeclareLaunchArgument('rendering_quality',default_value='high'),
        OpaqueFunction(function=_launch)])
