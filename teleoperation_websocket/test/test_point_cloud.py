import asyncio
import base64
import json
import math
import struct
import threading
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import LaserScan, PointCloud2, PointField
import websockets

from teleoperation_backend.teleoperation_backend import TeleoperationBackend
from teleoperation_backend.sensor_availability import SensorAvailability
from teleoperation_backend.point_cloud import (
    LivePointCloudBridge, point_cloud_payload, scan_to_point_cloud,
)
from teleoperation_websocket.adapter import WebSocketAdapter
from teleoperation_websocket.transport import WebSocketTransport


def scan():
    msg = LaserScan(
        angle_min=0.0, angle_increment=math.pi / 2,
        range_min=0.5, range_max=2.0,
        ranges=[1.0, 2.0, float('nan'), float('inf'), -1.0, 0.25, 3.0],
    )
    msg.header.frame_id = 'laser'
    msg.header.stamp.sec = 42
    return msg


def cloud():
    msg = PointCloud2(
        height=1, width=1, point_step=16, row_step=20,
        fields=[
            PointField(name=name, offset=i * 4, datatype=PointField.FLOAT32, count=1)
            for i, name in enumerate(('x', 'y', 'z', 'intensity'))
        ],
        is_bigendian=True, is_dense=False,
        data=struct.pack('>ffff', 1.0, 2.0, float('nan'), 4.0) + b'pad!',
    )
    msg.header.frame_id = 'lidar'
    msg.header.stamp.sec = 43
    return msg


def test_scan_projection_filters_invalid_ranges_and_preserves_frame():
    msg = scan()
    result = scan_to_point_cloud(msg)
    assert result.header == msg.header
    assert (result.width, result.height, result.point_step, result.row_step) == (2, 1, 12, 24)
    assert [f.name for f in result.fields] == ['x', 'y', 'z']
    assert struct.unpack('<ffffff', bytes(result.data)) == pytest.approx(
        (1, 0, 0, 0, 2, 0), abs=1e-6,
    )
    assert result.is_dense and not result.is_bigendian


def test_empty_scan_produces_valid_empty_point_cloud():
    msg = scan()
    msg.ranges = [float('inf')]
    result = scan_to_point_cloud(msg)
    assert result.width == result.row_step == 0
    assert bytes(result.data) == b''


def test_native_cloud_is_lossless_including_fields_endianness_and_padding():
    msg = cloud()
    payload = point_cloud_payload(msg, '/recorded', 'pointcloud')
    assert base64.b64decode(payload['data']) == bytes(msg.data)
    assert payload['fields'][-1] == {
        'name': 'intensity', 'offset': 12, 'datatype': 7, 'count': 1,
    }
    assert payload['is_bigendian'] and not payload['is_dense']
    assert payload['row_step'] == 20
    assert payload['timestamp'] == {'sec': 43, 'nanosec': 0}
    assert payload['frame_id'] == 'lidar'


def test_live_sources_subscribe_and_only_keep_latest_frames():
    node = Mock()
    bridge = LivePointCloudBridge(node, '/scan', '/points')
    assert bridge.snapshot() == []
    subscriptions = node.create_subscription.call_args_list
    assert [(call.args[0], call.args[1]) for call in subscriptions] == [
        (LaserScan, '/scan'), (PointCloud2, '/points'),
    ]
    for call in subscriptions:
        assert call.args[3].reliability == ReliabilityPolicy.BEST_EFFORT
    subscriptions[0].args[2](scan())
    subscriptions[1].args[2](cloud())
    subscriptions[1].args[2](cloud())
    frames = {frame['source']: frame for frame in bridge.snapshot()}
    assert frames['scans'] == dict(
        point_cloud_payload(scan_to_point_cloud(scan()), '/scan', 'scans'), sequence=1)
    assert frames['pointcloud'] == dict(
        point_cloud_payload(cloud(), '/points', 'pointcloud'), sequence=2)
    assert bridge.snapshot() == []


def test_live_sources_can_be_disabled():
    node = Mock()
    assert LivePointCloudBridge(node, '', '').snapshot() == []
    node.create_subscription.assert_not_called()


def test_scan_and_pointcloud_freshness_are_independent():
    node = Mock()
    monitor = SensorAvailability(5.0)
    LivePointCloudBridge(node, '/scan', '/points', monitor)
    node.create_subscription.call_args_list[0].args[2](scan())
    assert monitor.snapshot()['scans']['available']
    assert not monitor.snapshot()['pointcloud']['available']
    node.create_subscription.call_args_list[1].args[2](cloud())
    assert monitor.snapshot()['pointcloud']['available']


def test_live_sources_reach_websocket_clients(monkeypatch):
    from teleoperation_backend import teleoperation_backend as backend_module

    backend = TeleoperationBackend.__new__(TeleoperationBackend)
    backend.adapter = WebSocketAdapter(backend, '127.0.0.1', 0)
    backend.robot = Mock()
    backend.robot.snapshot.return_value = {}
    backend.lock = threading.Lock()
    backend.tf_frames = Mock()
    backend.tf_frames.snapshot.return_value = {'frames': []}
    backend._last_tf_frames = None
    backend._last_real_robot_status = None
    backend.real_status = Mock()
    backend.real_status.snapshot.return_value = ({}, [])
    node = Mock()
    backend.live_point_cloud = LivePointCloudBridge(node, '/scan', '/points')
    node.create_subscription.call_args_list[0].args[2](scan())
    node.create_subscription.call_args_list[1].args[2](cloud())
    backend.get_parameter = lambda _: SimpleNamespace(value=20.0)
    backend.adapter.transport = WebSocketTransport('127.0.0.1', 0, AsyncMock())
    monkeypatch.setattr(backend_module.rclpy, 'ok', lambda: True)

    async def check():
        await backend.adapter.transport.start()
        task = None
        try:
            port = backend.adapter.transport._server.sockets[0].getsockname()[1]
            async with websockets.connect(f'ws://127.0.0.1:{port}') as client:
                task = asyncio.create_task(backend.adapter.publisher_loop())
                frames = []
                while len(frames) < 2:
                    response = json.loads(await asyncio.wait_for(client.recv(), 2.0))
                    if response['type'] == 'point_cloud':
                        frames.append(response['payload'])
                assert {frame['source'] for frame in frames} == {'scans', 'pointcloud'}
                assert {frame['topic'] for frame in frames} == {'/scan', '/points'}
        finally:
            if task is not None:
                task.cancel()
                await asyncio.gather(task, return_exceptions=True)
            await backend.adapter.transport.stop()

    asyncio.run(check())
