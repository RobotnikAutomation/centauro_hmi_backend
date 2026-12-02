import os
import time
from dataclasses import dataclass
from pathlib import Path

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rclpy.validate_full_topic_name import validate_full_topic_name
import rosbag2_py
from sensor_msgs.msg import Image, LaserScan, PointCloud2


@dataclass(frozen=True)
class StreamConfig:
    name: str
    bag_path: str
    bag_topic: str
    topic: str
    message_type: type


class BagStream:
    """Replay one recorded ROS topic at its recorded cadence."""

    def __init__(self, config: StreamConfig):
        if not config.bag_path.strip():
            raise ValueError(f'{config.name}: bag_path must be set')
        bag_path = os.path.abspath(os.path.expanduser(config.bag_path))
        if not Path(bag_path, 'metadata.yaml').is_file():
            raise FileNotFoundError(f'{config.name}: rosbag metadata not found in {bag_path}')
        validate_full_topic_name(config.bag_topic)
        validate_full_topic_name(config.topic)
        self._name = config.name
        self._message_type = config.message_type
        self._reader = rosbag2_py.SequentialReader()
        self._reader.open(
            rosbag2_py.StorageOptions(uri=bag_path),
            rosbag2_py.ConverterOptions('cdr', 'cdr'),
        )
        type_name = f'sensor_msgs/msg/{config.message_type.__name__}'
        if not any(
            entry.topic_metadata.name == config.bag_topic
            and entry.topic_metadata.type == type_name
            and entry.message_count > 0
            for entry in self._reader.get_metadata().topics_with_message_count
        ):
            raise ValueError(
                f'{config.name}: {bag_path} has no {type_name} messages on {config.bag_topic}'
            )
        self._reader.set_filter(rosbag2_py.StorageFilter(topics=[config.bag_topic]))
        self._next = self._read_next()
        self._first_stamp = self._next[1]
        self._interval_ns = 1_000_000
        self._config = config
        self._bag_path = bag_path

    def start(self, node: Node):
        config = self._config
        self._start_ns = time.monotonic_ns()
        self._publisher = node.create_publisher(
            config.message_type, config.topic,
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE),
        )
        self._timer = node.create_timer(
            0.001, self._publish_next, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )
        node.get_logger().info(
            f'{config.name}: replaying {config.bag_topic} from {self._bag_path} on {config.topic}'
        )

    def _read_next(self):
        if not self._reader.has_next():
            raise RuntimeError(f'{self._name}: filtered rosbag yielded no messages')
        _, data, stamp = self._reader.read_next()
        return data, stamp

    def _publish_next(self):
        data, stamp = self._next
        self._publisher.publish(deserialize_message(data, self._message_type))
        if self._reader.has_next():
            self._next = self._read_next()
            next_stamp = self._next[1]
            self._interval_ns = max(1_000_000, next_stamp - stamp)
            deadline_ns = self._start_ns + next_stamp - self._first_stamp
        else:
            self._reader.seek(0)
            self._next = self._read_next()
            self._first_stamp = self._next[1]
            self._start_ns = time.monotonic_ns() + self._interval_ns
            deadline_ns = self._start_ns
        self._timer.timer_period_ns = max(1_000_000, deadline_ns - time.monotonic_ns())
        self._timer.reset()


class MockMediaReplay(Node):
    def __init__(self):
        super().__init__('mock_media_replay')
        streams = (
            ('camera', Image,
             '/robot/front_rgbd_camera/color/image_raw'),
            ('scans', LaserScan,
             '/robot/laser/filtered_scan'),
            ('pointcloud', PointCloud2,
             '/robot/top_3d_laser/points'),
        )
        configs = []
        for name, message_type, topic in streams:
            self.declare_parameter(f'{name}.enabled', False, ParameterDescriptor(read_only=True))
            self.declare_parameter(f'{name}.bag_path', '', ParameterDescriptor(read_only=True))
            self.declare_parameter(f'{name}.bag_topic', topic, ParameterDescriptor(read_only=True))
            self.declare_parameter(f'{name}.topic', topic, ParameterDescriptor(read_only=True))
            if self.get_parameter(f'{name}.enabled').value:
                configs.append(StreamConfig(
                    name,
                    self.get_parameter(f'{name}.bag_path').value,
                    self.get_parameter(f'{name}.bag_topic').value,
                    self.get_parameter(f'{name}.topic').value,
                    message_type,
                ))
        if len({config.topic for config in configs}) != len(configs):
            raise ValueError('Enabled mock media streams must use distinct output topics')
        self._streams = [BagStream(config) for config in configs]
        for stream in self._streams:
            stream.start(self)
        if not self._streams:
            self.get_logger().info('All mock media streams are disabled')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MockMediaReplay()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
