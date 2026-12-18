from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

SCENES = {
    'ocean_waves': ('uuv_gazebo_worlds', '5'),
    'empty_pool': ('smtupool', '5'),
    'pool_with_objects': ('smtupool', '5'),
    'empty_pool_4m': ('smtupool', '0'),
    'pool_4m_with_buoys': ('smtupool', '0'),
}


def launch_setup(context):
    scene = LaunchConfiguration('scene').perform(context)
    world_package, default_x = SCENES[scene]
    world_launch = Path(get_package_share_directory(world_package)) / 'launch' / f'{scene}.launch'
    boat_launch = Path(get_package_share_directory('waterstridergazebo')) / 'launch'
    use_sim_time = LaunchConfiguration('use_sim_time')
    x = LaunchConfiguration('x').perform(context)

    return [
        GroupAction([
            IncludeLaunchDescription(
                AnyLaunchDescriptionSource(str(world_launch)),
                launch_arguments={
                    'gui': LaunchConfiguration('gui'),
                    'paused': LaunchConfiguration('paused'),
                    'use_sim_time': use_sim_time,
                }.items(),
            ),
        ]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(boat_launch / 'upload_waterstrider_launch.py')),
            launch_arguments={'x': x or default_x, 'use_sim_time': use_sim_time}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(boat_launch / 'thrusters_controller_launch.py')),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scene', default_value='ocean_waves', choices=list(SCENES)),
        DeclareLaunchArgument('gui', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('paused', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('use_sim_time', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('x', default_value='', description='Override the scene spawn x position'),
        OpaqueFunction(function=launch_setup),
    ])
