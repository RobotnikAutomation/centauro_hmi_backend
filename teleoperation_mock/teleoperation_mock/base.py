import math
import time

from geometry_msgs.msg import TransformStamped, Twist
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.validate_full_topic_name import validate_full_topic_name
from tf2_msgs.msg import TFMessage


class MockBase(Node):
    """Integrate the real base velocity command interface into a mock TF."""

    def __init__(self):
        super().__init__('mock_base')
        settings = {
            'base.enabled': False,
            'base.tf_enabled': False,
            'base.cmd_vel_topic': '/robot/pad_teleop/cmd_vel',
            'base.tf_topic': '/tf',
            'base.reference_frame': 'base_link',
            'base.child_frame': 'sim_base',
            'base.command_timeout_sec': 0.5,
            'base.update_hz': 100.0,
        }
        for key, default in settings.items():
            self.declare_parameter(key, default, ParameterDescriptor(read_only=True))
        values = {key: self.get_parameter(key).value for key in settings}
        self._validate(values)
        self._timeout = values['base.command_timeout_sec']
        self._reference_frame = values['base.reference_frame']
        self._child_frame = values['base.child_frame']
        self._pose = [0.0, 0.0, 0.0]
        self._velocity = [0.0, 0.0, 0.0]
        self._last_tick = time.monotonic()
        self._last_command = self._last_tick
        self._tf_publisher = None
        if values['base.enabled']:
            self.create_subscription(Twist, values['base.cmd_vel_topic'], self._on_velocity, 10)
        if values['base.tf_enabled']:
            self._tf_publisher = self.create_publisher(TFMessage, values['base.tf_topic'], 100)
        self.create_timer(
            1.0 / values['base.update_hz'], self._tick,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

    @staticmethod
    def _validate(values):
        if values['base.enabled']:
            validate_full_topic_name(values['base.cmd_vel_topic'])
        if values['base.tf_enabled']:
            validate_full_topic_name(values['base.tf_topic'])
            if values['base.enabled'] and values['base.tf_topic'] == values['base.cmd_vel_topic']:
                raise ValueError('Base velocity and TF topics must be distinct')
            for name in ('base.reference_frame', 'base.child_frame'):
                frame = values[name]
                if not frame or frame.startswith('/') or any(char.isspace() for char in frame):
                    raise ValueError(f'{name} must be a non-empty frame without whitespace or leading slash')
            if values['base.reference_frame'] == values['base.child_frame']:
                raise ValueError('Base TF frames must be distinct')
        for name in ('base.command_timeout_sec', 'base.update_hz'):
            if not math.isfinite(values[name]) or values[name] <= 0.0:
                raise ValueError(f'{name} must be finite and positive')

    def _on_velocity(self, msg):
        values = (
            msg.linear.x, msg.linear.y, msg.linear.z,
            msg.angular.x, msg.angular.y, msg.angular.z,
        )
        if not all(math.isfinite(value) for value in values) or any(
            value != 0.0 for value in (msg.linear.z, msg.angular.x, msg.angular.y)
        ):
            self.get_logger().warning('Ignoring non-finite or non-planar base velocity')
            return
        self._velocity = [msg.linear.x, msg.linear.y, msg.angular.z]
        self._last_command = time.monotonic()

    def _tick(self):
        now = time.monotonic()
        dt = max(0.0, now - self._last_tick)
        self._last_tick = now
        if now - self._last_command > self._timeout:
            self._velocity = [0.0, 0.0, 0.0]
        vx, vy, angular = self._velocity
        x, y, yaw = self._pose
        half_turn = angular * dt / 2.0
        distance_scale = dt * math.sin(half_turn) / half_turn if half_turn else dt
        heading = yaw + half_turn
        x += (vx * math.cos(heading) - vy * math.sin(heading)) * distance_scale
        y += (vx * math.sin(heading) + vy * math.cos(heading)) * distance_scale
        yaw = math.atan2(math.sin(yaw + 2.0 * half_turn), math.cos(yaw + 2.0 * half_turn))
        self._pose = [x, y, yaw]
        if self._tf_publisher is not None:
            transform = TransformStamped()
            transform.header.stamp = self.get_clock().now().to_msg()
            transform.header.frame_id = self._reference_frame
            transform.child_frame_id = self._child_frame
            transform.transform.translation.x = x
            transform.transform.translation.y = y
            transform.transform.rotation.z = math.sin(yaw / 2.0)
            transform.transform.rotation.w = math.cos(yaw / 2.0)
            self._tf_publisher.publish(TFMessage(transforms=[transform]))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MockBase()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
