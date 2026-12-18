"""Start the existing Lab7 simulation and enable Lab8 control after readiness."""

import os
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def probe(phase, on_success):
    process = ExecuteProcess(
        cmd=[sys.executable, '-u', '-m', 'waterstrider_pid_control.session', phase],
        name=f'lab8_{phase}',
        output='both',
    )

    def completed(event, context):
        if context.is_shutdown or event.returncode != 0:
            return []
        return on_success

    return [RegisterEventHandler(OnProcessExit(target_action=process, on_exit=completed)), process]


def check_process_exit(event, context):
    if context.is_shutdown:
        return []
    executable = event.process_name.rsplit('-', 1)[0]
    if event.returncode != 0 or executable in ('gzserver', 'pid_node', 'hexagon_node'):
        raise RuntimeError(f'Lab8 lost {event.process_name} (exit code {event.returncode}). '
                           'See the preceding process output.')
    return []


def generate_launch_description():
    lab8 = Path(get_package_share_directory('waterstrider_pid_control'))
    lab7 = Path(get_package_share_directory('waterstridergazebo'))
    # Gazebo also declares params_file. Keep the PID YAML out of gzserver.
    simulator = GroupAction([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(lab7 / 'launch' / 'all.py')),
            launch_arguments={
                'scene': 'empty_pool_4m', 'use_sim_time': 'true',
                'paused': 'false', 'gui': 'true',
            }.items(),
        ),
    ], launch_configurations={'params_file': ''})
    rviz = Node(
        package='rviz2', executable='rviz2', namespace='lab8',
        remappings=[('rviz:__node', 'rviz2')],
        arguments=['-d', str(lab8 / 'config' / 'lab8.rviz')],
        parameters=[{'use_sim_time': True}], output='both',
    )
    controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(lab8 / 'launch' / 'hexagon.launch.py')),
        launch_arguments={
            'mode': LaunchConfiguration('controller_mode'),
            'side_length': '2.0',
            'results_dir': os.environ.get('LAB8_RESULTS_DIR', '/root/ros2_ws/lab8/results'),
            'params_file': LaunchConfiguration('params_file'),
        }.items(),
    )
    start_control = RegisterEventHandler(OnProcessStart(
        target_action=rviz,
        on_start=lambda _event, context: [] if context.is_shutdown else [controller],
    ))
    return LaunchDescription([
        DeclareLaunchArgument('controller_mode', default_value='pid', choices=['pid', 'baseline']),
        DeclareLaunchArgument('params_file', default_value=str(lab8 / 'config' / 'lab8.yaml')),
        RegisterEventHandler(OnProcessExit(on_exit=check_process_exit)),
        *probe('preflight', [simulator, *probe('ready', [start_control, rviz])]),
    ])
