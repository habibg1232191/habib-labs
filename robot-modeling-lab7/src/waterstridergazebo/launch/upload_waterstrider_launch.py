# Copyright (c) 2020 The Plankton Authors.
# All rights reserved.
#
# This source code is derived from UUV Simulator
# (https://github.com/uuvsimulator/uuv_simulator)
# Copyright (c) 2016-2019 The UUV Simulator Authors
# licensed under the Apache license, Version 2.0
# cf. 3rd-party-licenses.txt file in the root directory of this source tree.
#

import os
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    namespace = LaunchConfiguration('namespace').perform(context)
    debug = LaunchConfiguration('debug').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)
    use_ned_frame = LaunchConfiguration('use_ned_frame').perform(context) == 'true'
    write_urdf = LaunchConfiguration('write_file_on_disk').perform(context) == 'true'
    mode = LaunchConfiguration('mode').perform(context)

    package_share = Path(get_package_share_directory('waterstridergazebo'))
    robot_file = package_share / 'robots' / f'waterstrider_{mode}.xacro'
    description = xacro.process_file(str(robot_file), mappings={
        'debug': debug,
        'namespace': namespace,
        'inertial_reference_frame': 'world_ned' if use_ned_frame else 'world',
    }).toxml()

    if write_urdf:
        ros_home = Path(os.environ.get('ROS_HOME', str(Path.home() / '.ros')))
        output_dir = ros_home / 'waterstridergazebo' / namespace
        output_dir.mkdir(parents=True, exist_ok=True)
        (output_dir / 'robot_description.urdf').write_text(description, encoding='utf-8')

    sim_time_parameter = {'use_sim_time': use_sim_time == 'true'}
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=namespace,
        output='screen',
        parameters=[sim_time_parameter, {'robot_description': description}],
    )

    spawn_arguments = ['-entity', namespace, '-topic', 'robot_description', '-timeout', '120']
    for option, argument in (
        ('-x', 'x'), ('-y', 'y'), ('-z', 'z'),
        ('-R', 'roll'), ('-P', 'pitch'), ('-Y', 'yaw'),
    ):
        spawn_arguments.extend([option, LaunchConfiguration(argument).perform(context)])

    spawner = Node(
        name='urdf_spawner',
        package='gazebo_ros',
        executable='spawn_entity.py',
        namespace=namespace,
        output='screen',
        parameters=[sim_time_parameter],
        arguments=spawn_arguments,
    )

    assistants = Path(get_package_share_directory('uuv_assistants'))
    message_to_tf = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(str(assistants / 'launch' / 'message_to_tf.launch')),
        launch_arguments={
            'namespace': namespace,
            'world_frame': 'world',
            'child_frame_id': f'{namespace}/base_link',
            'use_sim_time': use_sim_time,
        }.items(),
    )
    return [robot_state_publisher, spawner, message_to_tf]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('debug', default_value='0'),
        DeclareLaunchArgument('x', default_value='5'),
        DeclareLaunchArgument('y', default_value='0'),
        DeclareLaunchArgument('z', default_value='0'),
        DeclareLaunchArgument('roll', default_value='0.0'),
        DeclareLaunchArgument('pitch', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='3.1415926'),
        DeclareLaunchArgument('mode', default_value='default'),
        DeclareLaunchArgument('namespace', default_value='waterstrider'),
        DeclareLaunchArgument('use_ned_frame', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('write_file_on_disk', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
        OpaqueFunction(function=launch_setup),
    ])
