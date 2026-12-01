from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.validate_full_topic_name import validate_full_topic_name
from std_msgs.msg import String
import xacro


class MockDescription(Node):
    """Publish a robot description on the same interface as the real robot."""

    def __init__(self):
        super().__init__('mock_description')
        settings = {
            'description.topic': '/robot/robot_description',
            'description.package': 'robotnik_description',
            'description.xacro': 'robots/rbkairos/rbkairos_plus.urdf.xacro',
            'description.namespace': 'robot',
            'description.prefix': 'robot_',
        }
        for key, default in settings.items():
            self.declare_parameter(key, default, ParameterDescriptor(read_only=True))
        values = {key: self.get_parameter(key).value for key in settings}
        validate_full_topic_name(values['description.topic'])
        path = Path(get_package_share_directory(values['description.package'])) / values['description.xacro']
        description = xacro.process_file(
            str(path),
            mappings={'namespace': values['description.namespace'], 'prefix': values['description.prefix']},
        ).toxml()
        self._description_publisher = self.create_publisher(
            String, values['description.topic'],
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self._description_publisher.publish(String(data=description))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MockDescription()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
