from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = Path(get_package_share_directory('waterstridergazebo')) / 'config'
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
        Node(
            package='waterstridergazebo',
            executable='thrusters_controller_node',
            name='thrusters_controller',
            namespace='waterstrider',
            output='screen',
            parameters=[
                str(config / 'waterstrider_thrusters.yaml'),
                {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)},
            ],
            remappings=[
                ('thrusters/controller_output_0', 'thrusters/id_0/input'),
                ('thrusters/controller_output_1', 'thrusters/id_1/input'),
            ],
        ),
    ])
