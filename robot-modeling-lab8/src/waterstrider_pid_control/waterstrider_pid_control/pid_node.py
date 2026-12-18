"""Float64 PID interface adapted from the instructor's pid_node.py."""

from dataclasses import asdict
from math import isfinite

import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64

from .control import PID, PIDConfig

DEFAULTS = asdict(PIDConfig())


class PIDNode(Node):
    def __init__(self):
        super().__init__('pid')
        self.declare_parameters('', list(DEFAULTS.items()))
        self.config().validate()
        self.add_on_set_parameters_callback(self.validate_parameters)
        self.pid = PID()
        self.last_config = None
        self.setpoint = None
        self.create_subscription(Float64, '~/setpoint', self.on_setpoint, 1)
        self.create_subscription(Float64, '~/state', self.on_state, 1)
        self.output = self.create_publisher(Float64, '~/output', 1)

    def config(self, changes=None):
        values = {name: self.get_parameter(name).value for name in DEFAULTS}
        values.update(changes or {})
        return PIDConfig(**values)

    def validate_parameters(self, parameters):
        try:
            self.config({p.name: p.value for p in parameters if p.name in DEFAULTS}).validate()
        except (ValueError, TypeError) as error:
            return SetParametersResult(successful=False, reason=str(error))
        return SetParametersResult(successful=True)

    def on_setpoint(self, message):
        if isfinite(message.data):
            self.setpoint = message.data

    def on_state(self, message):
        now = self.get_clock().now().nanoseconds
        if now == 0 or self.setpoint is None or not isfinite(message.data):
            return
        config = self.config()
        if config != self.last_config:
            self.pid.reset()
            self.last_config = config
        value = self.pid.update(self.setpoint, message.data, now * 1e-9, config)
        self.output.publish(Float64(data=value))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PIDNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
