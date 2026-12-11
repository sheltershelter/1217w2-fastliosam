import json
import ipaddress
import time

import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String

from .driver import Driver, GcanTcp, SocketCan
from .protocol import DEFAULT_STATUS_TIMEOUT, Watchdog


class ScoutMiniNode(Node):
    def __init__(self, **kwargs):
        super().__init__('scout_mini_base', automatically_declare_parameters_from_overrides=True, **kwargs)
        defaults = {
            'transport': 'gcan_tcp', 'tcp_host': '192.168.1.10', 'tcp_port': 4002,
            'can_interface': 'can0', 'command_topic': '/cmd_vel',
            'brake_topic': '/brake', 'command_timeout_sec': 0.25,
            'status_timeout_sec': DEFAULT_STATUS_TIMEOUT, 'linear_limit': 1.5,
            'angular_limit': 1.0, 'enable_can_mode': True,
            'feedback_period_sec': 0.1,
        }
        unused = set(self.get_parameters_by_prefix('')) - set(defaults) - {'use_sim_time'}
        if unused:
            raise ValueError(f'Unused or removed chassis parameters: {sorted(unused)}')
        values = {}
        for name, default in defaults.items():
            value = (self.get_parameter(name).value if self.has_parameter(name)
                     else self.declare_parameter(name, default).value)
            if type(value) is not type(default):
                raise ValueError(f'{name} must have type {type(default).__name__}')
            self.set_descriptor(name, ParameterDescriptor(
                type=self.get_parameter(name).type_.value, read_only=True,
                description='Set at startup; restart to change.'))
            values[name] = value
        interface = values['can_interface']
        transport = values['transport']
        if transport not in ('gcan_tcp', 'socketcan'):
            raise ValueError('transport must be gcan_tcp or socketcan')
        if transport == 'socketcan':
            if not interface or len(interface.encode()) >= 16 or '\x00' in interface:
                raise ValueError('invalid SocketCAN interface name')
            factory = lambda: SocketCan(interface)
            endpoint = interface
        else:
            # Numeric IPv4 avoids blocking DNS in the watchdog worker.
            ipaddress.IPv4Address(values['tcp_host'])
            if not 1 <= values['tcp_port'] <= 65535 or values['tcp_port'] == 4001:
                raise ValueError('invalid chassis tcp_port; 4001 is reserved for INS CAN1')
            factory = lambda: GcanTcp(values['tcp_host'], values['tcp_port'])
            endpoint = f'{values["tcp_host"]}:{values["tcp_port"]}'
        self.transport_name, self.endpoint = transport, endpoint
        self.driver = Driver(
            Watchdog(values['command_timeout_sec'], values['status_timeout_sec'],
                     values['linear_limit'], values['angular_limit']),
            factory, values['enable_can_mode'])
        self.create_subscription(Twist, values['command_topic'], self.on_command, 1)
        self.create_subscription(Bool, values['brake_topic'],
                                 lambda msg: self.driver.brake(msg.data), 1)
        self.status_pub = self.create_publisher(
            String, '/chassis/state', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.feedback_pub = self.create_publisher(TwistStamped, '/chassis/measured_twist', 1)
        self.last_feedback_at = None
        self.previous_state = None
        self.feedback_period_sec = values['feedback_period_sec']
        if not 0.02 <= self.feedback_period_sec <= 0.1:
            raise ValueError('feedback_period_sec must be between 0.02 and 0.1 s')
        self.create_timer(0.1, self.report)
        if self.feedback_period_sec < 0.1:
            self.create_timer(self.feedback_period_sec, self.report_feedback)
        self.get_logger().info(
            f'SCOUT MINI via {transport} {endpoint}: expected CAN 500 kbit/s; '
            f'command/brake timeout {values["command_timeout_sec"]} s, '
            f'status timeout {values["status_timeout_sec"]} s, 50 Hz zero on stop')
        self.driver.start()

    def on_command(self, msg):
        self.driver.command((msg.linear.x, msg.linear.y, msg.linear.z,
                             msg.angular.x, msg.angular.y, msg.angular.z))

    def report(self):
        status, feedback, at = self.driver.snapshot()
        status.update(transport=self.transport_name, endpoint=self.endpoint)
        self.status_pub.publish(String(data=json.dumps(status, ensure_ascii=False)))
        if status['state'] != self.previous_state:
            self.get_logger().info(
                f'chassis: {status["state"]}; '
                f'status_age={status["status_age_sec"]}; '
                f'status_interval={status["status_interval_sec"]}; '
                f'last_input_reset={status["last_input_reset_reason"]}; '
                f'{status["last_error"]}')
            self.previous_state = status['state']
        if self.feedback_period_sec == 0.1:
            self.publish_feedback(feedback, at)

    def report_feedback(self):
        _, feedback, at = self.driver.snapshot()
        self.publish_feedback(feedback, at)

    def publish_feedback(self, feedback, at):
        if at is not None and at != self.last_feedback_at and time.monotonic() - at < 0.2:
            msg = TwistStamped()
            # Observation time; this topic is diagnostic and never feeds localization.
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = 'base_link'
            msg.twist.linear.x, msg.twist.angular.z, msg.twist.linear.y = feedback
            self.feedback_pub.publish(msg)
            self.last_feedback_at = at

    def destroy_node(self):
        self.driver.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ScoutMiniNode()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.driver.fatal_error is not None:
                raise RuntimeError('CAN watchdog worker failed') from node.driver.fatal_error
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
