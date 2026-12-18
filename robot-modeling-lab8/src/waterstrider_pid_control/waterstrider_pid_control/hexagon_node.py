"""Track the hexagon using Gazebo odometry and the separate heading PID."""

from math import atan2, copysign, dist, isfinite, radians
import signal
from time import monotonic, sleep

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64

from .control import wrap
from .mission import Mission, RouteConfig, State
from .telemetry import RunLog

BOAT = '/waterstrider'
COMMAND = BOAT + '/twist_command'
ODOMETRY = BOAT + '/pose_gt'
THRUSTER_CONTROLLER = BOAT + '/thrusters_controller'
THRUSTER_INPUTS = tuple(f'{BOAT}/thrusters/id_{i}/input' for i in range(2))
PID = '/lab8/heading_pid'
FRAME = 'world'
FEEDBACK_TIMEOUT = 0.7
PERIOD = 0.05
ARM_DELAY = 2.0
MAX_START_SPEED = 0.14
MAX_START_YAW_RATE = 0.075


def endpoint_name(endpoint):
    return f'{endpoint.node_namespace.rstrip("/")}/{endpoint.node_name}'


class HexagonNode(Node):
    def __init__(self):
        super().__init__('hexagon_controller')
        self.declare_parameters('', [
            *vars(RouteConfig()).items(), ('mode', 'pid'), ('results_dir', 'results'),
        ])
        self.config = RouteConfig(**{
            name: self.get_parameter(name).value for name in vars(RouteConfig())
        })
        self.config.validate()
        self.mode = self.get_parameter('mode').value
        if self.mode not in ('pid', 'baseline'):
            raise ValueError('mode must be pid or baseline')

        path_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.command = self.create_publisher(Twist, COMMAND, 1)
        self.desired_pub = self.create_publisher(Path, '~/desired_path', path_qos)
        self.actual_pub = self.create_publisher(Path, '~/actual_path', path_qos)
        self.create_subscription(Odometry, ODOMETRY, self.on_odometry,
                                 qos_profile_sensor_data)
        self.pid_time = self.pid_value = None
        if self.mode == 'pid':
            self.setpoint_pub = self.create_publisher(Float64, PID + '/setpoint', 1)
            self.state_pub = self.create_publisher(Float64, PID + '/state', 1)
            self.create_subscription(Float64, PID + '/output', self.on_pid, 1)

        self.state = self.odom = self.odom_time = None
        self.odom_rejection = None
        self.mission = self.log = None
        self.actual = Path()
        self.last_path_time = None
        self.last_path_stamp = None
        self.motion_reported = False
        self.ready_since = None
        self.last_tick = None
        self.conflicts = None
        self.command_discovered = False
        self.needs_neutral = False
        self.terminal = False
        self.last_wait_reason = None
        self.last_wait_log = 0.0
        self.observed_sim_time = None
        self.last_clock_progress = monotonic()
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(PERIOD, self.tick)
        self.create_timer(0.5, self.inspect_graph, clock=self.steady_clock)
        self.get_logger().info(f'Controller waiting for /clock and DDS discovery ({self.mode})')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odometry(self, msg):
        if msg.header.frame_id.lstrip('/') != FRAME:
            self.odom_rejection = f'frame {msg.header.frame_id!r}, expected {FRAME!r}'
            return
        pose, twist = msg.pose.pose, msg.twist.twist
        p, q = pose.position, pose.orientation
        if not all(map(isfinite, (p.x, p.y, p.z, q.x, q.y, q.z, q.w,
                                  twist.linear.x, twist.linear.y, twist.angular.z))):
            self.odom_rejection = 'non-finite pose or velocity'
            return
        self.odom_rejection = None
        yaw = atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
        self.state = State(p.x, p.y, yaw, twist.linear.x, twist.linear.y, twist.angular.z)
        self.odom = msg
        self.odom_time = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_pid(self, msg):
        if isfinite(msg.data):
            self.pid_time, self.pid_value = self.now(), msg.data

    def fresh_odometry(self, now):
        return self.odom_time is not None and -0.15 <= now - self.odom_time <= FEEDBACK_TIMEOUT

    def publisher_names(self, topic):
        return sorted(endpoint_name(endpoint) for endpoint in self.get_publishers_info_by_topic(topic))

    def inspect_graph(self):
        now = self.now()
        wall_time = monotonic()
        if now != self.observed_sim_time:
            self.last_clock_progress = wall_time
            self.observed_sim_time = now

        own_name = self.get_fully_qualified_name()
        command_topic = self.command.topic_name
        twist_publishers = self.publisher_names(command_topic)
        self.command_discovered = own_name in twist_publishers
        # Humble exposes endpoint node names in the graph. Exempt exactly one
        # own-name endpoint, so a second controller with the same name is caught.
        if self.command_discovered:
            twist_publishers.remove(own_name)
        unexpected = {command_topic: twist_publishers,
                      BOAT + '/wrench_command': self.publisher_names(BOAT + '/wrench_command')}
        for topic in THRUSTER_INPUTS:
            publishers = self.publisher_names(topic)
            if THRUSTER_CONTROLLER in publishers:
                publishers.remove(THRUSTER_CONTROLLER)
            unexpected[topic] = publishers
        previous_conflicts = self.conflicts
        self.conflicts = tuple(f'{topic}: {", ".join(names)}'
                               for topic, names in unexpected.items() if names)
        if self.conflicts:
            self.ready_since = None
            if self.conflicts != previous_conflicts:
                self.get_logger().warn('Command publisher conflict: ' + '; '.join(self.conflicts))
            if self.mission is not None and not self.terminal:
                self.finish(now, 'Conflicting command publisher: ' + '; '.join(self.conflicts),
                            retry=True)
        elif previous_conflicts:
            self.get_logger().info('Command publisher conflict cleared.')

        if self.mission is None and not self.terminal:
            if now <= 0.0:
                self.wait_status('clock', 'waiting for simulation time on /clock')
            elif wall_time - self.last_clock_progress >= 3.0:
                self.wait_status('paused', '/clock stopped advancing; check the Gazebo pause state')

    def wait_status(self, reason, detail):
        now = monotonic()
        if reason != self.last_wait_reason or now - self.last_wait_log >= 5.0:
            self.get_logger().info(f'Startup: {detail}')
            self.last_wait_reason, self.last_wait_log = reason, now

    def startup_blocker(self, now):
        if self.conflicts:
            return 'conflict', 'waiting for conflicting publishers to leave the graph'
        if not self.command_discovered:
            return 'discovery', f'waiting for DDS to discover our publisher on {self.command.topic_name}'
        if self.command.get_subscription_count() == 0:
            return 'actuator', f'waiting for a matching subscriber on {self.command.topic_name}'
        if not self.fresh_odometry(now):
            if self.odom_rejection:
                return 'odometry', f'rejected {ODOMETRY}: {self.odom_rejection}'
            if self.odom_time is None:
                return 'odometry', f'waiting for {ODOMETRY} (Odometry in frame {FRAME})'
            age = now - self.odom_time
            return 'odometry', f'{ODOMETRY} timestamp age {age:+.3f} s relative to /clock'
        if self.mode == 'pid':
            for publisher in (self.setpoint_pub, self.state_pub):
                if publisher.get_subscription_count() == 0:
                    return 'pid-links', f'waiting for a matching subscriber on {publisher.topic_name}'
            output_publishers = self.publisher_names(PID + '/output')
            if output_publishers != [PID]:
                return 'pid-links', f'expected {PID} on {PID}/output; found {output_publishers}'
        if self.state.speed > MAX_START_SPEED or abs(self.state.yaw_rate) > MAX_START_YAW_RATE:
            return ('moving', f'waiting for boat to settle (speed {self.state.speed:.3f} m/s, '
                    f'yaw rate {self.state.yaw_rate:+.3f} rad/s)')
        return None

    def pid_is_fresh(self, now):
        return self.pid_time is not None and 0 <= now - self.pid_time <= FEEDBACK_TIMEOUT

    def send_pid_state(self, heading):
        self.setpoint_pub.publish(Float64(data=heading))
        self.state_pub.publish(Float64(data=self.state.yaw))

    def start_if_ready(self, now):
        if self.needs_neutral and self.command_discovered and not self.conflicts:
            self.send()
        blocker = self.startup_blocker(now)
        if blocker:
            self.ready_since = None
            self.wait_status(*blocker)
            return
        if self.ready_since is None or now < self.ready_since:
            self.ready_since = now
        if now - self.ready_since < ARM_DELAY:
            self.wait_status('arming', f'links ready; confirming stable startup for {ARM_DELAY:g} sim seconds')
            return
        if self.mode == 'pid':
            self.send_pid_state(self.state.yaw)
            if not self.pid_is_fresh(now):
                self.wait_status('pid-output', f'waiting for a fresh response on {PID}/output')
                return
        self.needs_neutral = False
        try:
            self.mission = Mission(self.state, now, self.config)
            self.log = RunLog(self.get_parameter('results_dir').value, self.mode, self.mission)
        except (ValueError, OSError) as error:
            self.finish(now, str(error))
            return

        desired = Path()
        desired.header = self.odom.header
        desired.header.frame_id = FRAME
        for x, y in self.mission.vertices:
            pose = PoseStamped()
            pose.header = desired.header
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.position.z = self.odom.pose.pose.position.z
            pose.pose.orientation.w = 1.0
            desired.poses.append(pose)
        self.actual = Path()
        self.last_path_time = self.last_path_stamp = None
        self.motion_reported = False
        self.desired_pub.publish(desired)
        self.publish_actual(now, force=True)
        self.get_logger().info(f'Started {self.config.side_length:.2f} m hexagon, CSV {self.log.path}')

    def publish_actual(self, now, force=False):
        if self.last_path_stamp is not None and self.odom_time <= self.last_path_stamp:
            return
        if not force and self.last_path_time is not None and now - self.last_path_time < 0.20:
            return
        self.last_path_time = now
        self.last_path_stamp = self.odom_time
        pose = PoseStamped()
        pose.header = self.odom.header
        pose.header.frame_id = FRAME
        pose.pose = self.odom.pose.pose
        self.actual.header = pose.header
        self.actual.poses.append(pose)
        self.actual_pub.publish(self.actual)

    def send(self, surge=0.0, yaw=0.0):
        if not self.command_discovered or self.conflicts:
            return
        command = Twist()
        command.linear.x, command.angular.z = surge, yaw
        self.command.publish(command)

    def event(self, now, leg, **fields):
        state = self.state
        self.log.event_writer.writerow({
            'elapsed_s': now - self.mission.start_time, 'leg': leg,
            'x_m': state.x, 'y_m': state.y, 'yaw_rad': state.yaw, **fields,
        })

    def finish(self, now, reason=None, retry=False):
        self.terminal = not retry
        self.send()
        if self.log is not None:
            if reason:
                self.event(now, self.mission.leg_index + 1, event='abort', reason=reason)
            else:
                self.event(now, len(self.mission.legs), event='done')
            self.log.close()
            self.log = None
        if reason:
            self.get_logger().error(f'Stopped: {reason}')
        else:
            self.get_logger().info('Hexagon complete. Zero thrust command; paths retained.')
        if retry:
            self.mission = None
            self.ready_since = None
            self.pid_time = self.pid_value = None
            self.needs_neutral = True
            self.get_logger().info('A new attempt will wait for clear command topics and a settled boat.')

    def tick(self):
        now = self.now()
        if now <= 0.0:
            if self.mission is not None and not self.terminal:
                self.finish(now, 'Simulation clock reset')
            return
        previous = self.last_tick
        self.last_tick = now
        if self.terminal:
            self.send()
            return
        if self.mission is None:
            self.start_if_ready(now)
            return
        if now < previous or not self.fresh_odometry(now):
            self.finish(now, 'Odometry stale or simulation restarted')
            return

        mission = self.mission
        timeout = self.config.leg_timeout if mission.phase == 'leg' else self.config.turn_timeout
        if not mission.inside(self.state.point) or now - mission.phase_start > timeout:
            self.finish(now, f'Pool boundary or timeout on {mission.phase} {mission.leg_index + 1}')
            return

        guidance = mission.guidance(self.state)
        error = wrap(guidance.heading - self.state.yaw)
        pid_value = None
        surge = guidance.surge_command
        if self.mode == 'pid':
            self.send_pid_state(guidance.heading)
            if not self.pid_is_fresh(now):
                self.finish(now, f'No fresh response on {PID}/output')
                return
            yaw = pid_value = self.pid_value
        else:
            # Relay heading correction from the instructor's example, with a dead band.
            yaw = (copysign(self.config.baseline_effort, error)
                   if abs(error) > 0.75 * radians(self.config.heading_tolerance_deg) else 0.0)

        self.send(surge, yaw)
        leg = mission.leg_index + 1
        state = self.state
        if not self.motion_reported:
            displacement = dist(state.point, mission.vertices[0])
            if displacement >= 0.25:
                self.motion_reported = True
                self.get_logger().info(f'Boat motion confirmed by odometry: {displacement:.2f} m.')
        self.log.sample_writer.writerow({
            'sim_time_s': now, 'elapsed_s': now - mission.start_time,
            'leg': leg, 'phase': mission.phase,
            'x_m': state.x, 'y_m': state.y, 'yaw_rad': state.yaw,
            'target_rad': guidance.heading, 'heading_error_rad': error,
            'cross_track_m': guidance.cross_track, 'segment_error_m': guidance.segment_error,
            'vertex_error_m': guidance.vertex_error, 'speed_m_s': state.speed,
            'yaw_rate_rad_s': state.yaw_rate, 'pid_output': pid_value,
            'surge_command': surge, 'yaw_command': yaw,
        })
        event = mission.advance(state, guidance, now)
        self.publish_actual(now, force=bool(event))
        if event:
            self.event(now, leg, vertex_error_m=guidance.vertex_error, **event)
            self.get_logger().info(f'Leg {leg}: {event}')
        if mission.phase == 'done':
            self.finish(now)


def interrupt(_signum, _frame):
    raise KeyboardInterrupt


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, interrupt)
    node = None
    try:
        node = HexagonNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                if node.mission is not None and not node.terminal:
                    node.finish(node.now(), 'Controller shutdown')
                for _ in range(3):
                    node.send()
                    sleep(PERIOD)
            if node.log is not None:
                node.log.close()
            node.destroy_node()
        rclpy.try_shutdown()
