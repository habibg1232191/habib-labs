"""Supervise the Lab8 launch and probe its dedicated Gazebo and ROS graph."""

from collections import Counter
import os
from pathlib import Path
from select import select
import signal
import socket
import subprocess
import sys
from time import monotonic, sleep
from urllib.parse import urlsplit


DOMAIN = '38'
GAZEBO_PORT = 11348


def live_processes():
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
    for path, name, _ in live_processes():
        if name not in ('gazebo', 'gzserver', 'gzclient'):
            continue
        try:
            environment = dict(
                entry.split(b'=', 1)
                for entry in (path / 'environ').read_bytes().split(b'\0')
                if b'=' in entry
            )
        except (FileNotFoundError, ProcessLookupError, PermissionError):
            continue
        uri = environment.get(b'GAZEBO_MASTER_URI', b'').decode(errors='replace')
        try:
            uses_port = urlsplit(uri).port == GAZEBO_PORT
        except ValueError:
            uses_port = False
        if uses_port or environment.get(b'ROS_DOMAIN_ID') == DOMAIN.encode():
            raise RuntimeError(f'{name} (PID {path.name}) already uses the Lab8 port or ROS domain.')

    with socket.socket() as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            sock.bind(('0.0.0.0', GAZEBO_PORT))
        except OSError as error:
            raise RuntimeError(f'Gazebo port {GAZEBO_PORT} is unavailable: {error}') from error


def stop_launch(launch):
    for sig, grace in ((signal.SIGINT, 12), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
        launch.poll()
        if not any(group == launch.pid for _, _, group in live_processes()):
            return
        try:
            # Let launch deliver SIGINT and its own escalation to managed children.
            if sig == signal.SIGINT and launch.returncode is None:
                launch.send_signal(sig)
            else:
                os.killpg(launch.pid, sig)
        except ProcessLookupError:
            pass
        deadline = monotonic() + grace
        while monotonic() < deadline:
            launch.poll()
            if not any(group == launch.pid for _, _, group in live_processes()):
                return
            sleep(0.1)
    raise RuntimeError('The Lab8 process group did not exit.')


def supervise(args):
    interruption = 0

    def request_shutdown(signum, _frame):
        nonlocal interruption
        if not interruption:
            interruption = signum

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, request_shutdown)

    watch_stdin = os.environ.get('LAB8_WATCH_STDIN') == '1'
    if watch_stdin and select([0], [], [], 0)[0] and not os.read(0, 1):
        return 143

    launch = subprocess.Popen(
        ['ros2', 'launch', '--noninteractive', 'waterstrider_pid_control', 'lab8.launch.py', *args],
        stdin=subprocess.DEVNULL,
        start_new_session=True,
    )
    try:
        while not interruption and launch.poll() is None:
            if watch_stdin:
                # The host closes this pipe on exit or a trapped signal.
                if select([0], [], [], 0.1)[0] and not os.read(0, 1):
                    request_shutdown(signal.SIGTERM, None)
            else:
                sleep(0.1)
        if interruption:
            return 128 + interruption
        return launch.returncode if launch.returncode >= 0 else 128 - launch.returncode
    finally:
        stop_launch(launch)


class Progress:
    """Track a simulation stamp and when its latest advance arrived in wall time."""

    def __init__(self):
        self.stamp = None
        self.advanced_at = None

    def receive(self, stamp):
        value = stamp.sec + stamp.nanosec * 1e-9
        if self.stamp is not None and value > self.stamp:
            self.advanced_at = monotonic()
        elif self.stamp is not None and value < self.stamp:
            self.advanced_at = None
        self.stamp = value

    def recent(self, now, timeout):
        return self.advanced_at is not None and now - self.advanced_at <= timeout


def probe(phase):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock

    from .hexagon_node import (
        BOAT, COMMAND, FEEDBACK_TIMEOUT, FRAME, ODOMETRY, THRUSTER_CONTROLLER, THRUSTER_INPUTS,
        endpoint_name,
    )

    if phase == 'preflight':
        check_gazebo()

    rclpy.init()
    node = None
    try:
        node = rclpy.create_node(f'lab8_{phase}_{os.getpid()}')
        clock_topic = '/clock'
        wrench_topic = BOAT + '/wrench_command'

        def publishers(topic):
            return sorted(map(endpoint_name, node.get_publishers_info_by_topic(topic)))

        def subscribers(topic):
            return sorted(map(endpoint_name, node.get_subscriptions_info_by_topic(topic)))

        def graph():
            return Counter(f'{ns.rstrip("/")}/{name}'
                           for name, ns in node.get_node_names_and_namespaces())

        if phase == 'preflight':
            print(f'Checking Gazebo port {GAZEBO_PORT} and ROS domain {DOMAIN}...')
            deadline = monotonic() + 4.0
            daemon_prefix = f'/_ros2cli_daemon_{DOMAIN}_'
            topics = (clock_topic, ODOMETRY, COMMAND, wrench_topic, *THRUSTER_INPUTS)
            while monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                active = [f'{name} ({count})' for name, count in sorted(graph().items())
                          if name != node.get_fully_qualified_name()
                          and not name.startswith(daemon_prefix)]
                occupied = [f'{topic}: {", ".join(names)}'
                            for topic in topics if (names := publishers(topic))]
                if active or occupied:
                    raise RuntimeError('ROS domain is already in use: ' + '; '.join(active + occupied))
            return

        clock = Progress()
        odometry = Progress()
        node.create_subscription(Clock, clock_topic, lambda msg: clock.receive(msg.clock),
                                 qos_profile_sensor_data)

        def receive_odometry(msg):
            if msg.header.frame_id.lstrip('/') == FRAME:
                odometry.receive(msg.header.stamp)

        node.create_subscription(Odometry, ODOMETRY, receive_odometry, qos_profile_sensor_data)

        def readiness(now):
            nodes = graph()
            duplicates = sorted(name for name, count in nodes.items() if count > 1)
            lab8_nodes = sorted(name for name in nodes if name.startswith('/lab8/'))
            if lab8_nodes:
                raise RuntimeError('Unexpected ROS nodes: ' + ', '.join(lab8_nodes))

            endpoints = {topic: publishers(topic) for topic in
                         (clock_topic, ODOMETRY, COMMAND, wrench_topic, *THRUSTER_INPUTS)}
            for topic, names in endpoints.items():
                if topic in (clock_topic, ODOMETRY):
                    valid = len(names) <= 1
                elif topic in THRUSTER_INPUTS:
                    valid = names in ([], [THRUSTER_CONTROLLER])
                else:
                    valid = not names
                if not valid:
                    raise RuntimeError(f'Conflicting publishers on {topic}: {", ".join(names)}')

            if duplicates:
                # During startup a helper node can briefly share its process's ROS name.
                # Require the graph to become unique before enabling control.
                return 'waiting for duplicate ROS node names to clear: ' + ', '.join(duplicates)
            if len(endpoints[clock_topic]) != 1 or not clock.recent(now, FEEDBACK_TIMEOUT):
                return 'waiting for a single advancing /clock'
            if (len(endpoints[ODOMETRY]) != 1 or not odometry.recent(now, FEEDBACK_TIMEOUT)
                    or not -0.15 <= clock.stamp - odometry.stamp <= FEEDBACK_TIMEOUT):
                return f'waiting for fresh {ODOMETRY} in {FRAME}'
            if nodes[THRUSTER_CONTROLLER] != 1 or THRUSTER_CONTROLLER not in subscribers(COMMAND):
                return f'waiting for {THRUSTER_CONTROLLER} to subscribe to {COMMAND}'
            for topic in THRUSTER_INPUTS:
                if endpoints[topic] != [THRUSTER_CONTROLLER] or not subscribers(topic):
                    return f'waiting for the controller and Gazebo thruster on {topic}'
            return None

        deadline = monotonic() + 150.0
        ready_since = None
        last_report = 0.0
        blocker = None
        while monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = monotonic()
            reason = readiness(now)
            if reason:
                ready_since = None
                if reason != blocker or now - last_report >= 5:
                    print(f'Lab8: {reason}.')
                    last_report = now
            elif ready_since is None:
                ready_since = now
            elif now - ready_since >= 1.0:
                print('Lab8: /clock, live odometry and thrusters are ready. Starting control.')
                return
            blocker = reason
        raise RuntimeError(f'Simulation readiness timed out: {blocker or "links did not stabilize"}.')
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


def main():
    phase, *args = sys.argv[1:]
    try:
        if phase == 'supervise':
            return supervise(args)
        if phase not in ('preflight', 'ready'):
            raise ValueError(f'Unknown session phase: {phase}')
        probe(phase)
        return 0
    except KeyboardInterrupt:
        return 130
    except (OSError, RuntimeError, ValueError) as error:
        print(f'Lab8: {error}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
