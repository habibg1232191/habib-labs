#!/usr/bin/env bash
set -euo pipefail
if [[ ${1:-} != --native ]]; then
    exec bash "$(dirname -- "$0")/../run.sh" 7
fi
if [[ ! -t 0 || ! -t 1 ]]; then
    echo 'Run ./run_lab7.sh from an interactive terminal for keyboard control.' >&2
    exit 1
fi
if [[ -z ${DISPLAY:-} ]]; then
    echo 'DISPLAY is unset. Run this script from your X11 or XWayland session.' >&2
    exit 1
fi

# Pass the supervisor as an argument so Docker can keep stdin connected to the TTY.
supervisor=$(cat <<'PYTHON'
import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import sys
import termios
import time
from urllib.parse import urlsplit

import rclpy
from ament_index_python.packages import get_package_prefix
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions


def processes():
    for path in Path('/proc').iterdir():
        if not path.name.isdecimal():
            continue
        try:
            stat = (path / 'stat').read_text(errors='replace')
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        name, _, fields = stat.rpartition(') ')
        state, _, group = fields.split()[:3]
        if state not in ('Z', 'X'):
            yield path, name.split(' (', 1)[1], int(group)


def check_gazebo():
    master = urlsplit(os.environ['GAZEBO_MASTER_URI'])
    for path, name, _ in processes():
        if name not in ('gazebo', 'gzserver', 'gzclient'):
            continue
        try:
            environment = (path / 'environ').read_bytes().split(b'\0')
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        for value in environment:
            if value.startswith(b'GAZEBO_MASTER_URI='):
                uri = value.partition(b'=')[2]
                if re.search(rb':' + str(master.port).encode() + rb'/?$', uri):
                    raise RuntimeError(f'{name} (PID {path.name}) already uses Gazebo port {master.port}.')

    with socket.socket() as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind(('', master.port))
        except OSError as error:
            raise RuntimeError(f'Gazebo port {master.port} is unavailable: {error}') from error


def stop_teleop(teleop):
    if teleop is None:
        return
    for sig, grace in ((signal.SIGINT, 1), (signal.SIGTERM, 1), (signal.SIGKILL, 2)):
        if teleop.poll() is not None:
            return
        teleop.send_signal(sig)
        try:
            teleop.wait(timeout=grace)
            return
        except subprocess.TimeoutExpired:
            pass
    raise RuntimeError('The keyboard process did not exit.')


def stop_launch(launch):
    if launch is None:
        return
    # Give ROS launch time to shut children down before escalating to the group.
    for sig, grace in ((signal.SIGINT, 6), (signal.SIGTERM, 2), (signal.SIGKILL, 2)):
        launch.poll()
        if not any(group == launch.pid for _, _, group in processes()):
            return
        try:
            if sig == signal.SIGINT and launch.returncode is None:
                launch.send_signal(sig)
            else:
                os.killpg(launch.pid, sig)
        except ProcessLookupError:
            pass
        deadline = time.monotonic() + grace
        while time.monotonic() < deadline:
            launch.poll()
            if not any(group == launch.pid for _, _, group in processes()):
                return
            time.sleep(0.1)
    raise RuntimeError('The simulation process group did not exit.')


def run():
    interrupted = 0

    def request_shutdown(signum, _frame):
        nonlocal interrupted
        interrupted = signum

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, request_shutdown)

    terminal_mode = termios.tcgetattr(0)
    teleop_path = Path(get_package_prefix('turtlesim')) / 'lib/turtlesim/turtle_teleop_key'
    if not os.access(teleop_path, os.X_OK):
        raise RuntimeError(f'Keyboard executable is missing: {teleop_path}')

    check_gazebo()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    probe = None
    launch = None
    teleop = None
    seen_gazebo = set()

    def gazebo_running():
        running = {
            name for _, name, group in processes()
            if group == launch.pid and name in ('gzserver', 'gzclient')
        }
        if 'gzclient' in seen_gazebo - running:
            print('Gazebo window closed.')
            return False
        if 'gzserver' in seen_gazebo - running or launch.poll() is not None:
            raise RuntimeError('The simulation stopped unexpectedly.')
        seen_gazebo.update(running)
        return True

    try:
        probe = rclpy.create_node(f'lab7_readiness_{os.getpid()}')
        print('Checking ROS domain 37 for active nodes...')
        deadline = time.monotonic() + 3
        while not interrupted and time.monotonic() < deadline:
            nodes = [
                f'{namespace.rstrip("/")}/{name}'
                for name, namespace in probe.get_node_names_and_namespaces()
                if (name, namespace) != (probe.get_name(), probe.get_namespace())
                and not (namespace == '/' and name.startswith('_ros2cli_daemon_37_'))
            ]
            if nodes:
                raise RuntimeError(f'ROS domain 37 is already in use: {", ".join(sorted(nodes))}')
            rclpy.spin_once(probe, timeout_sec=0.1)
        if interrupted:
            return 128 + interrupted

        pose_received = False

        def receive_pose(_message):
            nonlocal pose_received
            pose_received = True

        probe.create_subscription(
            Odometry, '/waterstrider/pose_gt', receive_pose, qos_profile_sensor_data
        )
        launch = subprocess.Popen(
            ['ros2', 'launch', '--noninteractive', 'waterstridergazebo', 'all.py',
             'scene:=empty_pool_4m', 'gui:=true'],
            stdin=subprocess.DEVNULL,
            start_new_session=True,
        )
        print('Waiting for Gazebo, Waterstrider odometry and the thruster controller...')
        deadline = time.monotonic() + 150
        while not interrupted:
            if not gazebo_running():
                return 0
            if (
                len(seen_gazebo) == 2 and pose_received
                and ('thrusters_controller', '/waterstrider') in probe.get_node_names_and_namespaces()
                and probe.count_subscribers('/waterstrider/twist_command')
                and probe.count_subscribers('/waterstrider/thrusters/id_0/input')
                and probe.count_subscribers('/waterstrider/thrusters/id_1/input')
            ):
                break
            if time.monotonic() >= deadline:
                raise RuntimeError('Timed out waiting for the Gazebo GUI, boat or thruster controller.')
            rclpy.spin_once(probe, timeout_sec=0.1)
        if interrupted:
            return 128 + interrupted

        probe.destroy_node()
        probe = None
        rclpy.shutdown(uninstall_handlers=False)
        print('Use this terminal: ↑ forward, ↓ reverse, ←/→ turn. q or Ctrl+C exits Lab7.')
        # Inherit the foreground process group and stdin from docker exec -it.
        teleop = subprocess.Popen([
            str(teleop_path), '--ros-args', '-r',
            '/turtle1/cmd_vel:=/waterstrider/twist_command',
        ])
        while not interrupted and gazebo_running():
            status = teleop.poll()
            if status is not None:
                return status if status >= 0 else 128 - status
            time.sleep(0.1)
        return 128 + interrupted if interrupted else 0
    finally:
        try:
            try:
                stop_teleop(teleop)
            finally:
                try:
                    termios.tcsetattr(0, termios.TCSANOW, terminal_mode)
                except termios.error:
                    if not interrupted:
                        raise
        finally:
            try:
                stop_launch(launch)
            finally:
                if probe is not None:
                    probe.destroy_node()
                rclpy.try_shutdown()


try:
    sys.exit(run())
except (OSError, RuntimeError) as error:
    sys.exit(f'Lab7: {error}')
PYTHON
)

exec python3 -u -c "$supervisor"
