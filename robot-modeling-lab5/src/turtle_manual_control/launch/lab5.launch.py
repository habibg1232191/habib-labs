"""Запускает TurtleSim и окно ручного управления для ЛР №5."""

import atexit
import fcntl

from launch import LaunchDescription
from launch.actions import OpaqueFunction, SetEnvironmentVariable, Shutdown
from launch_ros.actions import Node


def simulator_exited(_event, context):
    """Завершает сеанс после закрытия симулятора."""
    if not context.is_shutdown:
        return [Shutdown(reason='TurtleSim завершил работу.')]
    return []


def controller_exited(event, context):
    """Завершает сеанс при ошибке контроллера."""
    if event.returncode != 0 and not context.is_shutdown:
        return [Shutdown(reason='Контроллер завершился с ошибкой.')]
    return []


def start_lab(_context):
    """Блокирует одновременный запуск и запускает оба узла."""
    lock = open('/tmp/turtle_manual_control.lab5.35.lock', 'a', encoding='utf-8')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lock.close()
        raise RuntimeError('ЛР №5 уже запущена в домене ROS 35.') from None
    except OSError:
        lock.close()
        raise

    # Удерживаем блокировку до выхода ros2 launch, включая завершение узлов.
    atexit.register(lock.close)

    return [
        Node(
            package='turtlesim',
            executable='turtlesim_node',
            output='screen',
            on_exit=simulator_exited,
        ),
        Node(
            package='turtle_manual_control',
            executable='manual_controller',
            output='screen',
            on_exit=controller_exited,
        ),
    ]


def generate_launch_description():
    """Задаёт домен ROS и запускает сеанс ЛР №5."""
    return LaunchDescription([
        SetEnvironmentVariable('ROS_DOMAIN_ID', '35'),
        OpaqueFunction(function=start_lab),
    ])
