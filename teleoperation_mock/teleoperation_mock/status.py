import json
import math

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from rclpy.validate_full_topic_name import validate_full_topic_name
from std_msgs.msg import String


class MockStatus(Node):
    """Publish mock HMI status and constraints for standalone mock deployments."""

    def __init__(self):
        super().__init__('mock_status')
        settings = {
            'status.enabled': False,
            'status.topic': '/centauro/hmi/robot_status',
            'constraints.topic': '/centauro/hmi/constraints',
            'status.update_hz': 1.0,
            'status.base': 'available',
            'status.arm': 'available',
            'status.tool': 'available',
            'status.battery_percentage': 87.0,
            'status.alarms': [],
            'constraints.max_velocity_percentage': 10.0,
        }
        for key, default in settings.items():
            self.declare_parameter(key, default, ParameterDescriptor(read_only=True))
        values = {key: self.get_parameter(key).value for key in settings}

        for key in ('status.topic', 'constraints.topic'):
            validate_full_topic_name(values[key])
        if len({values['status.topic'], values['constraints.topic']}) != 2:
            raise ValueError('Mock status and constraints topics must be distinct')
        hz = float(values['status.update_hz'])
        battery = float(values['status.battery_percentage'])
        max_velocity = float(values['constraints.max_velocity_percentage'])
        if not math.isfinite(hz) or hz <= 0.0:
            raise ValueError('status.update_hz must be finite and positive')
        if not math.isfinite(battery) or not 0.0 <= battery <= 100.0:
            raise ValueError('status.battery_percentage must be between 0 and 100')
        if not math.isfinite(max_velocity) or not 0.0 <= max_velocity <= 100.0:
            raise ValueError('constraints.max_velocity_percentage must be between 0 and 100')
        if not isinstance(values['status.alarms'], list):
            raise ValueError('status.alarms must be a list')

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._status_publisher = self.create_publisher(String, values['status.topic'], qos)
        self._constraints_publisher = self.create_publisher(String, values['constraints.topic'], qos)
        self._status = {
            'base': values['status.base'],
            'arm': values['status.arm'],
            'tool': values['status.tool'],
            'battery_percentage': battery,
            'alarms': list(values['status.alarms']),
        }
        self._constraints = {
            'directions': {
                'x+': True, 'x-': True, 'y+': True,
                'y-': True, 'z+': True, 'z-': True,
            },
            'max_velocity_percentage': max_velocity,
            'reason': 'none',
        }
        self._publish()
        self.create_timer(1.0 / hz, self._publish)

    def _publish(self):
        self._status_publisher.publish(String(data=json.dumps(self._status)))
        self._constraints_publisher.publish(String(data=json.dumps(self._constraints)))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MockStatus()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
