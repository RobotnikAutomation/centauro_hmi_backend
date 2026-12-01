import math
import time

from control_msgs.msg import JointJog
from geometry_msgs.msg import TwistStamped
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.validate_full_topic_name import validate_full_topic_name
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, Int32
from std_srvs.srv import Trigger


JOINT_NAMES = [
    'robot_arm_shoulder_pan_joint',
    'robot_arm_shoulder_lift_joint',
    'robot_arm_elbow_joint',
    'robot_arm_wrist_1_joint',
    'robot_arm_wrist_2_joint',
    'robot_arm_wrist_3_joint',
]


class MockArm(Node):
    """Mock the robotnik arm teleoperation interface and joint feedback."""

    def __init__(self):
        super().__init__('mock_arm')
        settings = {
            'servo.enabled': False,
            'joint_states.enabled': False,
            'joint_states.topic': '/robot/joint_states',
            'servo.deadman_topic': '/robot/arm/servo/deadman',
            'servo.freedrive_topic': '/robot/arm/servo/freedrive',
            'servo.mode_topic': '/robot/arm/servo/teleoperation_mode',
            'servo.mode_state_topic': '/robot/arm/servo/teleoperation_mode/state',
            'servo.speed_topic': '/robot/arm/servo/change_max_velocity_percentage',
            'servo.joint_jog_topic': '/robot/arm/servo/joint_teleoperation',
            'servo.cartesian_jog_topic': '/robot/arm/servo/cartesian_teleoperation',
            'servo.enable_service': '/robot/arm/servo/enable_arm_teleoperation',
            'servo.disable_service': '/robot/arm/servo/disable_arm_teleoperation',
            'default_velocity_percentage': 0.1,
            'planning_frame_id': 'robot_arm_base_link',
            'ee_frame_id': 'robot_arm_tool0',
            'command_timeout_sec': 0.5,
            'update_hz': 20.0,
            'joint_velocity_min': 0.1,
            'joint_velocity_max': 2.0,
            'initial_positions': [0.0, -math.pi / 2, 0.0, -math.pi / 2, 0.0, 0.0],
        }
        for key, default in settings.items():
            self.declare_parameter(
                key, default,
                ParameterDescriptor(read_only=key not in ('planning_frame_id', 'ee_frame_id')),
            )
        values = {key: self.get_parameter(key).value for key in settings}
        self._validate(values)
        self._servo_enabled = values['servo.enabled']
        self._joint_feedback_enabled = values['joint_states.enabled']
        self._timeout = values['command_timeout_sec']
        self._speed = values['default_velocity_percentage']
        self._joint_velocity_min = values['joint_velocity_min']
        self._joint_velocity_max = values['joint_velocity_max']
        self._positions = list(values['initial_positions'])
        self._velocities = [0.0] * len(JOINT_NAMES)
        self._enabled = False
        self._deadman = False
        self._freedrive = False
        self._mode = -1
        self._last_tick = time.monotonic()
        self._last_deadman = self._last_tick
        self._last_freedrive = self._last_tick
        self._last_motion = self._last_tick
        self.add_on_set_parameters_callback(self._validate_parameter_changes)
        self._joint_publisher = None
        if self._joint_feedback_enabled:
            self._joint_publisher = self.create_publisher(
                JointState, values['joint_states.topic'], 10,
            )
        if self._servo_enabled:
            self._mode_publisher = self.create_publisher(
                Int32, values['servo.mode_state_topic'],
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
            self._mode_publisher.publish(Int32(data=self._mode))
            self.create_subscription(Bool, values['servo.deadman_topic'], self._on_deadman, 10)
            self.create_subscription(Bool, values['servo.freedrive_topic'], self._on_freedrive, 10)
            self.create_subscription(Int32, values['servo.mode_topic'], self._on_mode, 10)
            self.create_subscription(Float32, values['servo.speed_topic'], self._on_speed, 1)
            self.create_subscription(
                JointJog, values['servo.joint_jog_topic'], self._on_joint_jog, 10,
            )
            self.create_subscription(
                TwistStamped, values['servo.cartesian_jog_topic'], self._on_cartesian_jog, 10,
            )
            self.create_service(Trigger, values['servo.enable_service'], self._enable)
            self.create_service(Trigger, values['servo.disable_service'], self._disable)
        self.create_timer(
            1.0 / values['update_hz'], self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME),
        )

    @staticmethod
    def _valid_frame(value):
        return (
            isinstance(value, str) and bool(value) and not value.startswith('/')
            and not any(character.isspace() for character in value)
        )

    @classmethod
    def _validate(cls, values):
        interface_names = []
        for name, value in values.items():
            active = (
                name.startswith('servo.') and values['servo.enabled']
                or name == 'joint_states.topic' and values['joint_states.enabled']
            )
            if active and (name.endswith('_topic') or name == 'joint_states.topic'):
                validate_full_topic_name(value)
                interface_names.append(value)
            elif active and name.endswith('_service'):
                validate_full_topic_name(value, is_service=True)
                interface_names.append(value)
        if len(set(interface_names)) != len(interface_names):
            raise ValueError('Enabled arm interfaces must use distinct names')
        for name in ('planning_frame_id', 'ee_frame_id'):
            if not cls._valid_frame(values[name]):
                raise ValueError(f'{name} must be a non-empty frame without whitespace or leading slash')
        for name in ('command_timeout_sec', 'update_hz'):
            if not math.isfinite(values[name]) or values[name] <= 0.0:
                raise ValueError(f'{name} must be finite and positive')
        speed = values['default_velocity_percentage']
        if not math.isfinite(speed) or not 0.0 <= speed <= 1.0:
            raise ValueError('default_velocity_percentage must be between 0 and 1')
        minimum, maximum = values['joint_velocity_min'], values['joint_velocity_max']
        if not math.isfinite(minimum) or not math.isfinite(maximum) or not 0.0 <= minimum <= maximum:
            raise ValueError('joint velocity limits must be finite and 0 <= min <= max')
        positions = values['initial_positions']
        if len(positions) != len(JOINT_NAMES) or not all(
            math.isfinite(value) and -math.pi <= value <= math.pi for value in positions
        ):
            raise ValueError('initial_positions must contain six finite values between -pi and pi')

    def _validate_parameter_changes(self, parameters):
        for parameter in parameters:
            if parameter.name in ('planning_frame_id', 'ee_frame_id'):
                if self._deadman or self._freedrive or any(self._velocities):
                    return SetParametersResult(
                        successful=False, reason='Release deadman and freedrive before changing frames',
                    )
                if not self._valid_frame(parameter.value):
                    return SetParametersResult(successful=False, reason='Invalid reference frame')
        return SetParametersResult(successful=True)

    def _on_deadman(self, msg):
        self._deadman = msg.data
        self._last_deadman = time.monotonic()
        if not self._deadman:
            self._velocities = [0.0] * len(JOINT_NAMES)

    def _on_freedrive(self, msg):
        self._freedrive = msg.data
        self._last_freedrive = time.monotonic()
        if self._freedrive:
            self._velocities = [0.0] * len(JOINT_NAMES)

    def _on_mode(self, msg):
        if msg.data not in (0, 1, 2):
            self.get_logger().warning(f'Ignoring invalid teleoperation mode: {msg.data}')
            return
        self._mode = msg.data
        self._mode_publisher.publish(Int32(data=self._mode))

    def _on_speed(self, msg):
        if not math.isfinite(msg.data):
            self.get_logger().warning('Ignoring non-finite speed adjustment')
            return
        if self._enabled and not self._freedrive:
            self._speed = max(0.0, min(1.0, self._speed + msg.data))

    def _on_joint_jog(self, msg):
        if (len(msg.joint_names) != len(JOINT_NAMES)
                or set(msg.joint_names) != set(JOINT_NAMES)
                or len(msg.velocities) != len(JOINT_NAMES)
                or not all(math.isfinite(value) for value in msg.velocities)):
            self._velocities = [0.0] * len(JOINT_NAMES)
            self.get_logger().warning('Ignoring invalid joint jog')
            return
        if self._enabled and self._deadman and not self._freedrive:
            direction = dict(zip(msg.joint_names, msg.velocities))
            velocity = self._joint_velocity_min + (
                self._joint_velocity_max - self._joint_velocity_min
            ) * self._speed
            self._velocities = [
                math.copysign(velocity, direction[name]) if direction[name] else 0.0
                for name in JOINT_NAMES
            ]
            self._last_motion = time.monotonic()

    def _on_cartesian_jog(self, msg):
        linear = (msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z)
        angular = (msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z)
        if not all(math.isfinite(value) for value in (*linear, *angular)):
            self._velocities = [0.0] * len(JOINT_NAMES)
            self.get_logger().warning('Ignoring invalid Cartesian jog')
            return
        if self._enabled and self._deadman and not self._freedrive:
            self._velocities = [2.0 * linear[index % 3] for index in range(len(JOINT_NAMES))]
            self._last_motion = time.monotonic()

    def _enable(self, request, response):
        del request
        self._enabled = True
        response.success = True
        response.message = 'Arm teleoperation enabled successfully'
        return response

    def _disable(self, request, response):
        del request
        self._enabled = False
        self._deadman = False
        self._freedrive = False
        self._velocities = [0.0] * len(JOINT_NAMES)
        response.success = True
        response.message = 'Arm teleoperation disabled successfully'
        return response

    def _tick(self):
        now = time.monotonic()
        dt = max(0.0, now - self._last_tick)
        self._last_tick = now
        if self._deadman and now - self._last_deadman > self._timeout:
            self._deadman = False
        if self._freedrive and now - self._last_freedrive > self._timeout:
            self._freedrive = False
        if (not self._enabled or not self._deadman or self._freedrive
                or now - self._last_motion > self._timeout):
            self._velocities = [0.0] * len(JOINT_NAMES)
        self._positions = [
            max(-math.pi, min(math.pi, position + velocity * dt))
            for position, velocity in zip(self._positions, self._velocities)
        ]
        if self._joint_publisher is not None:
            msg = JointState()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.name = list(JOINT_NAMES)
            msg.position = self._positions
            msg.velocity = self._velocities
            self._joint_publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MockArm()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
