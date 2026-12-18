"""Запускает симулятор и один цикл построения для ЛР №6."""

from launch import LaunchDescription
from launch.actions import OpaqueFunction, SetEnvironmentVariable, Shutdown
from launch.substitutions import EnvironmentVariable
from launch_ros.actions import Node

from turtle_auto_control.instance_lock import acquire_instance_lock


def controller_exited(event, context):
    if event.returncode != 0 and not context.is_shutdown:
        return [Shutdown(reason='Контроллер завершился с ошибкой.')]
    return []


def start_lab(_context):
    lock = acquire_instance_lock('lab6')

    def simulator_exited(_event, context):
        lock.close()
        if not context.is_shutdown:
            return [Shutdown(reason='TurtleSim завершил работу.')]
        return []

    return [
        Node(
            package='turtlesim',
            executable='turtlesim_node',
            output='screen',
            on_exit=simulator_exited,
        ),
        # Контроллер сам ожидает /reset, свежую позу и подписчика cmd_vel.
        Node(
            package='turtle_auto_control',
            executable='auto_controller',
            output='screen',
            on_exit=controller_exited,
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        SetEnvironmentVariable(
            'ROS_DOMAIN_ID', EnvironmentVariable('ROS_DOMAIN_ID', default_value='36')),
        OpaqueFunction(function=start_lab),
    ])
