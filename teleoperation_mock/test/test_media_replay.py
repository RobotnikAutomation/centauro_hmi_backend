from unittest.mock import Mock

import pytest
import rclpy
import rosbag2_py
from rclpy.exceptions import InvalidTopicNameException
from rclpy.qos import ReliabilityPolicy
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Image, LaserScan, PointCloud2

from teleoperation_mock.media_replay import BagStream, MockMediaReplay, StreamConfig


@pytest.fixture
def bag(tmp_path):
    def write(msg):
        path = str(tmp_path / msg.__class__.__name__)
        writer = rosbag2_py.SequentialWriter()
        writer.open(
            rosbag2_py.StorageOptions(uri=path, storage_id='mcap'),
            rosbag2_py.ConverterOptions('cdr', 'cdr'),
        )
        writer.create_topic(rosbag2_py.TopicMetadata(
            id=0, name='/recorded', type=f'sensor_msgs/msg/{msg.__class__.__name__}',
            serialization_format='cdr',
        ))
        for index in range(2):
            writer.write('/recorded', serialize_message(msg), 1_000_000_000 + index * 20_000_000)
        del writer
        return path
    return write


@pytest.mark.parametrize('message_type', [Image, LaserScan, PointCloud2])
def test_replay_preserves_message_and_publishes_to_configured_topic(bag, message_type):
    message = message_type()
    message.header.frame_id = 'sensor_frame'
    config = StreamConfig('sensor', bag(message), '/recorded', '/robot/custom', message_type)
    stream = BagStream(config)
    node = Mock()
    stream.start(node)

    args = node.create_publisher.call_args.args
    assert args[0:2] == (message_type, '/robot/custom')
    assert args[2].reliability == ReliabilityPolicy.RELIABLE
    stream._publish_next()
    stream._publish_next()
    stream._publish_next()
    published = node.create_publisher.return_value.publish.call_args_list
    assert len(published) == 3
    assert all(call.args[0].header.frame_id == 'sensor_frame' for call in published)


def test_replay_rejects_wrong_recorded_topic_or_type(bag):
    path = bag(Image())
    with pytest.raises(ValueError, match='has no sensor_msgs/msg/Image'):
        BagStream(StreamConfig('camera', path, '/missing', '/camera', Image))
    with pytest.raises(ValueError, match='has no sensor_msgs/msg/LaserScan'):
        BagStream(StreamConfig('scans', path, '/recorded', '/scan', LaserScan))


def test_replay_rejects_relative_output_topic(bag):
    with pytest.raises(InvalidTopicNameException):
        BagStream(StreamConfig('camera', bag(Image()), '/recorded', 'relative', Image))


def test_replay_rejects_missing_bag(tmp_path):
    with pytest.raises(FileNotFoundError, match='metadata not found'):
        BagStream(StreamConfig('camera', str(tmp_path / 'missing'), '/image', '/image', Image))


def test_replay_rejects_empty_bag_path():
    with pytest.raises(ValueError, match='bag_path must be set'):
        BagStream(StreamConfig('camera', '', '/image', '/image', Image))


@pytest.mark.parametrize(('ros_args', 'expected'), [
    ([], []),
    (['-p', 'scans.enabled:=true', '-p', 'scans.topic:=/mock/scan'], ['scans']),
    (['-p', 'camera.enabled:=true', '-p', 'pointcloud.enabled:=true'],
     ['camera', 'pointcloud']),
])
def test_only_enabled_streams_are_created(monkeypatch, ros_args, expected):
    stream_factory = Mock()
    monkeypatch.setattr('teleoperation_mock.media_replay.BagStream', stream_factory)
    rclpy.init(args=['--ros-args', *ros_args])
    node = None
    try:
        node = MockMediaReplay()
        configs = [call.args[0] for call in stream_factory.call_args_list]
        assert [config.name for config in configs] == expected
        if expected == ['scans']:
            assert configs[0].topic == '/mock/scan'
        assert stream_factory.return_value.start.call_count == len(expected)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
