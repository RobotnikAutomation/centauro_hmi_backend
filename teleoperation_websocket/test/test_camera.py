import asyncio
import base64
import importlib.util
import json
from pathlib import Path
import threading
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest
import yaml
from launch import LaunchContext
from launch_ros.actions import Node
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import Image

from teleoperation_backend.camera import FRONT_CAMERA_TOPIC, ImageStreamBridge
from teleoperation_backend.sensor_availability import SensorAvailability
from teleoperation_backend.teleoperation_backend import TeleoperationBackend
from teleoperation_websocket.adapter import WebSocketAdapter


ROOT = Path(__file__).resolve().parents[2]
BACKEND_ROOT = ROOT / 'teleoperation_backend'
WEBSOCKET_ROOT = ROOT / 'teleoperation_websocket'


def image(stamp=10, pixels=b'\x00\x01\xff'):
    msg = Image()
    msg.header.stamp.sec = stamp
    msg.width = 1
    msg.height = 1
    msg.encoding = 'rgb8'
    msg.step = 3
    msg.data = pixels
    return msg


def test_image_subscription_accepts_reliable_and_best_effort_publishers():
    node = Mock()
    bridge = ImageStreamBridge(node, [f'front_camera={FRONT_CAMERA_TOPIC}'])
    subscription = node.create_subscription.call_args.args
    assert subscription[0] is Image
    assert subscription[1] == FRONT_CAMERA_TOPIC
    assert subscription[3].reliability == ReliabilityPolicy.BEST_EFFORT
    assert bridge.snapshot() == []


def test_camera_payload_and_timestamp_reset():
    node = Mock()
    bridge = ImageStreamBridge(node, [f'front_camera={FRONT_CAMERA_TOPIC}'])
    callback = node.create_subscription.call_args.args[2]
    callback(image(stamp=20))
    first = bridge.snapshot()[0]
    assert first == {
        'stream_id': 'front_camera', 'topic': FRONT_CAMERA_TOPIC,
        'encoding': 'base64', 'format': 'ros_image', 'data': 'AAH/',
        'image_encoding': 'rgb8', 'width': 1, 'height': 1, 'step': 3,
        'is_bigendian': False, 'timestamp': {'sec': 20, 'nanosec': 0}, 'sequence': 1,
    }
    assert base64.b64decode(first['data']) == bytes(image().data)
    assert bridge.snapshot() == []
    callback(image(stamp=10))
    looped = bridge.snapshot()[0]
    assert looped['timestamp']['sec'] == 10
    assert looped['sequence'] == 2


def test_camera_only_keeps_latest_frame():
    node = Mock()
    bridge = ImageStreamBridge(node, [f'front_camera={FRONT_CAMERA_TOPIC}'])
    callback = node.create_subscription.call_args.args[2]
    for stamp in range(100):
        callback(image(stamp=stamp))
    frames = bridge.snapshot()
    assert len(frames) == 1
    assert frames[0]['sequence'] == 100
    assert frames[0]['timestamp']['sec'] == 99
    assert bridge.snapshot() == []


def test_each_camera_updates_its_own_freshness():
    node = Mock()
    monitor = SensorAvailability(5.0)
    ImageStreamBridge(node, ['front=/front', 'wrist=/wrist'], monitor)
    node.create_subscription.call_args_list[0].args[2](image())
    sensors = monitor.snapshot()
    assert sensors['camera.front']['available']
    assert not sensors['camera.wrist']['available']
    assert sensors['camera.front']['topic'] == '/front'


def test_webrtc_source_matches_front_camera_topic():
    config = yaml.safe_load((WEBSOCKET_ROOT / 'config' / 'camera_webrtc.yaml').read_text())
    assert config['webrtc_video_stream_node']['ros__parameters']['sources'] == [{
        'name': 'front_camera', 'type': 'topic', 'src': FRONT_CAMERA_TOPIC, 'codec': 'VP8',
    }]


@pytest.mark.parametrize('frames', [[], [{'format': 'ros_image', 'data': 'AAH/'}]])
def test_publisher_sends_ros_image_frames(monkeypatch, frames):
    from teleoperation_backend import teleoperation_backend as backend_module

    backend = TeleoperationBackend.__new__(TeleoperationBackend)
    backend.adapter = WebSocketAdapter(backend, '127.0.0.1', 0)
    backend.robot = Mock()
    backend.robot.snapshot.return_value = {}
    backend.lock = threading.Lock()
    backend.real_status = Mock()
    backend.real_status.snapshot.return_value = ({}, frames)
    backend.live_point_cloud = Mock()
    backend.live_point_cloud.snapshot.return_value = []
    backend.tf_frames = Mock()
    backend.tf_frames.snapshot.return_value = {'frames': []}
    backend._last_tf_frames = None
    backend._last_real_robot_status = None
    backend.adapter.transport = SimpleNamespace(publish=AsyncMock())
    backend.get_parameter = lambda _: SimpleNamespace(value=20.0)
    iterations = iter([True, False])
    monkeypatch.setattr(backend_module.rclpy, 'ok', lambda: next(iterations))
    asyncio.run(backend.adapter.publisher_loop())
    messages = [json.loads(call.args[0]) for call in backend.adapter.transport.publish.call_args_list]
    camera = [m for m in messages if m['type'] == 'tool_camera']
    assert len(camera) == len(frames)
    if camera:
        assert camera[0]['payload']['format'] == 'ros_image'
    assert 'telemetry' in {m['type'] for m in messages}


def test_backend_launch_uses_ros_only_node_and_config(monkeypatch):
    spec = importlib.util.spec_from_file_location(
        'backend_launch', BACKEND_ROOT / 'launch' / 'teleoperation_backend.launch.py'
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    backend_actions = Mock(return_value=[])
    monkeypatch.setattr(module, 'backend_actions', backend_actions)
    node_factory = Mock()
    monkeypatch.setattr(module, 'Node', node_factory)
    context = LaunchContext()
    config_path = str(BACKEND_ROOT / 'config/backend.yaml')
    context.launch_configurations['config_file'] = config_path
    module.launch_backend(context)
    assert node_factory.call_args.kwargs['package'] == 'teleoperation_backend'
    assert node_factory.call_args.kwargs['executable'] == 'teleoperation_backend'
    assert node_factory.call_args.kwargs['name'] == 'teleoperation_backend'
    assert node_factory.call_args.kwargs['parameters'] == [config_path]
    assert 'robot.type' not in backend_actions.call_args.args[1]


def test_launch_starts_tf_action_server_with_configured_name(monkeypatch):
    from teleoperation_backend import launch_support as module

    node_factory = Mock(side_effect=Node)
    monkeypatch.setattr(module, 'Node', node_factory)
    lookup = Mock(return_value=str(BACKEND_ROOT))
    monkeypatch.setattr(module, 'get_package_share_directory', lookup)
    module.backend_actions(Mock(), {
        'tf.action_name': '/custom/observe_transform',
        'ik.config_package': 'custom_ik',
        'ik.config_file': 'custom/ik.yaml',
    })
    lookup.assert_called_once_with('custom_ik')
    ik_call = next(call for call in node_factory.call_args_list
                   if call.kwargs['package'] == 'cartesian_kinematics_for_hmi_teleoperation')
    assert ik_call.kwargs['parameters'][0] == str(BACKEND_ROOT / 'custom/ik.yaml')
    tf_calls = [call for call in node_factory.call_args_list
                if call.kwargs['package'] == 'hmi_tfs_manager']
    assert len(tf_calls) == 1
    assert tf_calls[0].kwargs['executable'] == 'tf_action_server'
    assert tf_calls[0].kwargs['remappings'] == [('observe_transform', '/custom/observe_transform')]
