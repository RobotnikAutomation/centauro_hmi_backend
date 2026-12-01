from unittest.mock import Mock

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from std_msgs.msg import String

from teleoperation_mock.description import MockDescription


def test_description_publishes_configured_topic_with_latched_qos(monkeypatch, tmp_path):
    from teleoperation_mock import description

    process = Mock(return_value=Mock(toxml=Mock(return_value='<robot name="mock"/>')))
    publisher = Mock()
    create_publisher = Mock(return_value=publisher)
    monkeypatch.setattr(description, 'get_package_share_directory', lambda _: str(tmp_path))
    monkeypatch.setattr(description.xacro, 'process_file', process)
    monkeypatch.setattr(Node, 'create_publisher', create_publisher)
    rclpy.init(args=['--ros-args', '-p', 'description.topic:=/mock/description'])
    node = None
    try:
        node = MockDescription()
        args = create_publisher.call_args.args
        assert args[0] is String
        assert args[1] == '/mock/description'
        assert args[2].durability == DurabilityPolicy.TRANSIENT_LOCAL
        assert publisher.publish.call_args.args[0].data == '<robot name="mock"/>'
        assert process.call_args.kwargs['mappings'] == {'namespace': 'robot', 'prefix': 'robot_'}
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
