from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = Path(get_package_share_directory('waterstrider_pid_control')) / 'config'
    mode = LaunchConfiguration('mode')
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='pid', choices=['pid', 'baseline']),
        DeclareLaunchArgument('side_length', default_value='2.0'),
        DeclareLaunchArgument('results_dir', default_value='results'),
        DeclareLaunchArgument('params_file', default_value=str(config / 'lab8.yaml')),
        Node(
            package='waterstrider_pid_control', executable='pid_node', name='heading_pid',
            namespace='lab8', output='screen', condition=LaunchConfigurationEquals('mode', 'pid'),
            parameters=[LaunchConfiguration('params_file'), {'use_sim_time': True}],
        ),
        Node(
            package='waterstrider_pid_control', executable='hexagon_node', name='hexagon_controller',
            namespace='lab8', output='screen',
            parameters=[LaunchConfiguration('params_file'), {
                'use_sim_time': True,
                'mode': ParameterValue(mode, value_type=str),
                'results_dir': ParameterValue(LaunchConfiguration('results_dir'), value_type=str),
                'side_length': ParameterValue(LaunchConfiguration('side_length'), value_type=float),
            }],
        ),
    ])
