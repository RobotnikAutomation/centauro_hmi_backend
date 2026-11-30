import asyncio
import base64
from concurrent.futures import Future
import io
import json
import math
import threading
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock
import zipfile

import pytest
from rclpy.time import Time
import websockets

from centauro_hmi_backend.node import HmiBackend
from centauro_hmi_backend.pose_saving import PoseSavingBridge
from centauro_hmi_backend.robots.mock_robot import MockRobot
from centauro_hmi_backend.stats import InboundStats
from centauro_hmi_backend.transport import WebSocketTransport


class FakeWebSocket:
    def __init__(self):
        self.messages = []
        self.remote_address = ('127.0.0.1', 12345)


class FakeTransport:
    async def send_to_client(self, client, raw):
        client.messages.append(raw)
        return True


class FakeModelProvider:
    def manifest(self):
        return {'model_id': 'model-1', 'size': 3, 'sha256': 'hash', 'chunk_size': 3}

    def bundle(self):
        return b'zip'

    def chunks(self):
        return iter([{'model_id': 'model-1', 'sequence': 0, 'total': 1, 'data': 'emlw'}])


def make_backend():
    backend = HmiBackend.__new__(HmiBackend)
    backend.lock = threading.Lock()
    backend.robot = MockRobot()
    backend.transport = FakeTransport()
    backend.robot_model = FakeModelProvider()
    backend.robot_description = None
    backend.robot_description_topic = '/robot/robot_description'
    backend.live_point_cloud = None
    backend.tf_frames = Mock()
    backend.tf_observation = Mock()
    backend.tf_frames.snapshot.return_value = {'frames': []}
    backend._last_tf_frames = None
    backend.inbound_stats = InboundStats()
    backend.events = []
    backend._publish_event = lambda kind, payload: backend.events.append((kind, payload))
    return backend


def send(backend, websocket, data):
    asyncio.run(backend.ws_command(websocket, json.dumps(data)))


def test_command_returns_ack_with_original_request_id():
    backend = make_backend()
    websocket = FakeWebSocket()

    send(backend, websocket, {
        'type': 'command',
        'request_id': 'req-1',
        'payload': {'name': 'teleoperation.enable'},
    })

    response = json.loads(websocket.messages[0])
    assert response['type'] == 'ack'
    assert response['request_id'] == 'req-1'
    assert response['payload'] == {'name': 'teleoperation.enable', 'accepted': True}


@pytest.mark.parametrize('name', ['arm.save_pose', 'poses.save'])
def test_save_pose_command_forwards_to_pose_manager_bridge(name):
    backend = make_backend()
    backend.robot.is_real = True
    websocket = FakeWebSocket()
    backend.pose_saving = Mock()
    backend.pose_saving.command.return_value = {
        'accepted': True, 'result': {'save_id': 'save-1'},
    }
    payload = {'name': name, 'pose_name': 'inspection_home'}

    send(backend, websocket, {'request_id': 'pose-1', 'payload': payload})

    backend.pose_saving.command.assert_called_once_with(payload, 'pose-1')
    response = json.loads(websocket.messages[0])
    assert response['type'] == 'ack'
    assert response['request_id'] == 'pose-1'
    assert response['payload'] == {
        'name': name, 'accepted': True, 'result': {'save_id': 'save-1'},
    }


def test_real_poses_list_forwards_to_pose_saver_bridge():
    backend = make_backend()
    backend.robot.is_real = True
    backend.pose_saving = Mock()
    backend.pose_saving.list_poses.return_value = {
        'accepted': True, 'result': {'list_id': 'list-1'},
    }
    websocket = FakeWebSocket()

    send(backend, websocket, {
        'request_id': 'poses-1', 'payload': {'name': 'poses.list'},
    })

    backend.pose_saving.list_poses.assert_called_once_with('poses-1')
    response = json.loads(websocket.messages[0])
    assert response['type'] == 'ack'
    assert response['request_id'] == 'poses-1'
    assert response['payload'] == {
        'name': 'poses.list', 'accepted': True, 'result': {'list_id': 'list-1'},
    }


@pytest.mark.parametrize(('name', 'method', 'result_id'), [
    ('poses.get', 'get_pose', 'get_id'),
    ('poses.remove', 'remove_pose', 'remove_id'),
])
def test_real_pose_database_commands_forward_to_pose_saver_bridge(name, method, result_id):
    backend = make_backend()
    backend.robot.is_real = True
    backend.pose_saving = Mock()
    getattr(backend.pose_saving, method).return_value = {
        'accepted': True, 'result': {result_id: f'{method}-1'},
    }
    websocket = FakeWebSocket()
    payload = {'name': name, 'pose_name': 'inspection_home'}

    send(backend, websocket, {'request_id': 'pose-db-1', 'payload': payload})

    getattr(backend.pose_saving, method).assert_called_once_with(payload, 'pose-db-1')
    response = json.loads(websocket.messages[0])
    assert response['type'] == 'ack'
    assert response['request_id'] == 'pose-db-1'
    assert response['payload'] == {
        'name': name, 'accepted': True, 'result': {result_id: f'{method}-1'},
    }


def make_pose_listing_bridge():
    node = Mock()
    save_client, list_client, get_client, remove_client = Mock(), Mock(), Mock(), Mock()
    node.create_client.side_effect = [save_client, list_client, get_client, remove_client]
    future = Future()
    list_client.call_async.return_value = future
    events = []
    bridge = PoseSavingBridge(
        node, lambda kind, payload: events.append((kind, payload)), '/save_pose', 30.0,
        list_service_name='/custom/list_poses',
    )
    assert node.create_client.call_args_list[1].args[1] == '/custom/list_poses'
    list_client.call_async.assert_not_called()
    return bridge, list_client, future, events


@pytest.mark.parametrize('names', [[], ['home', 'inspection']])
def test_pose_listing_returns_names_and_supports_refresh(names):
    bridge, client, future, events = make_pose_listing_bridge()
    result = bridge.list_poses('poses-1')
    assert result['accepted']
    assert events == []
    future.set_result(SimpleNamespace(success=True, names=names, message='Loaded'))
    assert events == [('poses_list', {
        'list_id': result['result']['list_id'], 'request_id': 'poses-1',
        'success': True, 'names': names, 'message': 'Loaded',
    })]
    client.call_async.return_value = Future()
    refreshed = bridge.list_poses('poses-2')
    assert refreshed['accepted']
    assert refreshed['result']['list_id'] != result['result']['list_id']
    assert client.call_async.call_count == 2


def test_pose_listing_reports_storage_failure():
    bridge, _, future, events = make_pose_listing_bridge()
    bridge.list_poses('poses-1')
    future.set_result(SimpleNamespace(success=False, names=[], message='Storage unavailable'))
    assert events[0][1]['success'] is False
    assert events[0][1]['names'] == []
    assert events[0][1]['error'] == {
        'code': 'pose_listing_failed', 'message': 'Storage unavailable',
    }


def test_pose_listing_reports_service_exception():
    bridge, _, future, events = make_pose_listing_bridge()
    bridge.list_poses()
    future.set_exception(RuntimeError('service lost'))
    assert events[0][1]['success'] is False
    assert events[0][1]['error']['code'] == 'pose_listing_failed'


def test_pose_listing_rejects_unavailable_service():
    bridge, client, _, events = make_pose_listing_bridge()
    client.service_is_ready.return_value = False
    assert bridge.list_poses()['error']['code'] == 'pose_listing_unavailable'
    client.call_async.assert_not_called()
    assert events == []


def test_pose_listing_reports_dispatch_exception():
    bridge, client, _, events = make_pose_listing_bridge()
    client.call_async.side_effect = RuntimeError('service lost')
    assert bridge.list_poses()['error']['code'] == 'pose_listing_unavailable'
    assert events == []


def test_pose_listing_rejects_concurrent_lists_but_allows_saving():
    bridge, client, _, _ = make_pose_listing_bridge()
    bridge._client.call_async.return_value = Future()
    assert bridge.command({'pose_name': 'home'})['accepted']
    assert bridge.list_poses()['accepted']
    assert bridge.list_poses()['error']['code'] == 'pose_listing_busy'
    client.call_async.assert_called_once()


def test_pose_listing_timeout_ignores_late_completion_and_allows_retry(monkeypatch):
    bridge, client, future, events = make_pose_listing_bridge()
    monkeypatch.setattr('centauro_hmi_backend.pose_saving.time.monotonic', lambda: 10.0)
    bridge.list_poses('poses-1')
    bridge._expire()
    assert events == []
    future.set_running_or_notify_cancel()
    monkeypatch.setattr('centauro_hmi_backend.pose_saving.time.monotonic', lambda: 41.0)
    bridge._expire()
    client.remove_pending_request.assert_called_once_with(future)
    assert events[0][1]['error']['code'] == 'pose_listing_timeout'
    assert events[0][1]['request_id'] == 'poses-1'
    future.set_result(SimpleNamespace(success=True, names=['home'], message='Loaded'))
    assert len(events) == 1
    client.call_async.return_value = Future()
    assert bridge.list_poses('poses-2')['accepted']


def test_mock_poses_list_keeps_in_memory_behavior():
    backend = make_backend()
    backend.pose_saving = Mock()
    websocket = FakeWebSocket()
    send(backend, websocket, {'request_id': 'mock-1', 'payload': {'name': 'poses.list'}})
    backend.pose_saving.list_poses.assert_not_called()
    response = json.loads(websocket.messages[0])
    assert response['payload']['accepted']
    assert response['payload']['result'] == backend.robot.list_poses()


def test_mock_pose_get_and_remove_use_in_memory_storage():
    backend = make_backend()
    websocket = FakeWebSocket()
    send(backend, websocket, {
        'request_id': 'mock-get-1', 'payload': {'name': 'poses.get', 'pose_name': 'home'},
    })
    get_response = json.loads(websocket.messages[-1])
    assert get_response['payload']['accepted'] is True
    assert get_response['payload']['result']['pose_name'] == 'home'
    assert get_response['payload']['result']['pose']['is_home'] is True

    send(backend, websocket, {
        'request_id': 'mock-remove-1', 'payload': {'name': 'poses.remove', 'pose_name': 'home'},
    })
    remove_response = json.loads(websocket.messages[-1])
    assert remove_response['payload']['accepted'] is True
    assert remove_response['payload']['result'] == {'pose_name': 'home'}
    assert backend.robot.poses == {}


def make_pose_saving_bridge():
    node = Mock()
    future = Future()
    node.create_client.return_value.call_async.return_value = future
    events = []
    bridge = PoseSavingBridge(
        node, lambda kind, payload: events.append((kind, payload)), '/save_pose', 30.0,
    )
    return bridge, node, future, events


def test_pose_retrieval_returns_all_saved_pose_components():
    bridge, node, future, events = make_pose_saving_bridge()
    result = bridge.get_pose({'pose_name': 'home'}, 'get-1')
    request = node.create_client.return_value.call_async.call_args.args[0]
    assert request.name == 'home'
    assert result['accepted']
    tf_pose = SimpleNamespace(
        translation=SimpleNamespace(x=1.0, y=2.0, z=3.0),
        rotation=SimpleNamespace(x=0.1, y=0.2, z=0.3, w=0.4),
    )
    rpy_pose = SimpleNamespace(x=1.0, y=2.0, z=3.0, roll=0.4, pitch=0.5, yaw=0.6)
    joint_pose = SimpleNamespace(
        header=SimpleNamespace(stamp=SimpleNamespace(sec=7, nanosec=8), frame_id='base'),
        name=['joint_a'], position=[0.7], velocity=[0.8], effort=[0.9],
    )
    future.set_result(SimpleNamespace(
        success=True, message='Loaded', tf_pose=tf_pose,
        rpy_pose=rpy_pose, joint_pose=joint_pose,
    ))

    kind, event = events[0]
    assert kind == 'pose_retrieved'
    assert event['get_id'] == result['result']['get_id']
    assert event['request_id'] == 'get-1'
    assert event['pose_name'] == 'home'
    assert event['success'] is True
    assert event['pose']['tf_pose']['translation'] == {'x': 1.0, 'y': 2.0, 'z': 3.0}
    assert event['pose']['rpy_pose']['yaw'] == 0.6
    assert event['pose']['joint_pose']['header']['stamp'] == {'sec': 7, 'nanosec': 8}
    assert event['pose']['joint_pose']['position'] == [0.7]


def test_pose_retrieval_reports_storage_failure():
    bridge, _, future, events = make_pose_saving_bridge()
    bridge.get_pose({'pose_name': 'missing'}, 'get-1')
    future.set_result(SimpleNamespace(success=False, message='Pose does not exist'))
    assert events[0][0] == 'pose_retrieved'
    assert events[0][1]['success'] is False
    assert events[0][1]['error'] == {
        'code': 'pose_retrieval_failed', 'message': 'Pose does not exist',
    }


def test_pose_removal_reports_service_result():
    bridge, node, future, events = make_pose_saving_bridge()
    result = bridge.remove_pose({'pose_name': 'home'}, 'remove-1')
    request = node.create_client.return_value.call_async.call_args.args[0]
    assert request.name == 'home'
    assert result['accepted']
    future.set_result(SimpleNamespace(success=True, message='Removed'))
    kind, event = events[0]
    assert kind == 'pose_removed'
    assert event['remove_id'] == result['result']['remove_id']
    assert event['request_id'] == 'remove-1'
    assert event['pose_name'] == 'home'
    assert event['success'] is True
    assert event['message'] == 'Removed'


@pytest.mark.parametrize('method', ['get_pose', 'remove_pose'])
def test_pose_database_commands_reject_invalid_names(method):
    bridge, node, _, _ = make_pose_saving_bridge()
    result = getattr(bridge, method)({'pose_name': '  '})
    assert result['error']['code'] == 'invalid_pose_name'
    node.create_client.return_value.call_async.assert_not_called()


@pytest.mark.parametrize(('method', 'event_name', 'error_code'), [
    ('get_pose', 'pose_retrieved', 'pose_retrieval_timeout'),
    ('remove_pose', 'pose_removed', 'pose_removal_timeout'),
])
def test_pose_database_operations_timeout_and_ignore_late_response(
    method, event_name, error_code, monkeypatch,
):
    bridge, node, future, events = make_pose_saving_bridge()
    monkeypatch.setattr('centauro_hmi_backend.pose_saving.time.monotonic', lambda: 10.0)
    result = getattr(bridge, method)({'pose_name': 'home'}, 'pose-db-1')
    assert result['accepted']
    future.set_running_or_notify_cancel()

    monkeypatch.setattr('centauro_hmi_backend.pose_saving.time.monotonic', lambda: 41.0)
    bridge._expire()

    assert node.create_client.return_value.remove_pending_request.called
    assert events[0][0] == event_name
    assert events[0][1]['request_id'] == 'pose-db-1'
    assert events[0][1]['error']['code'] == error_code
    future.set_result(SimpleNamespace(success=True, message='Completed late'))
    assert len(events) == 1


@pytest.mark.parametrize('success', [0, 1])
def test_pose_saving_reports_service_result(success):
    bridge, node, future, events = make_pose_saving_bridge()
    result = bridge.command({'pose_name': 'inspection_home'}, 'pose-1')

    request = node.create_client.return_value.call_async.call_args.args[0]
    assert request.name == 'inspection_home'
    assert result['accepted']
    assert events == []
    future.set_result(SimpleNamespace(success=success))

    kind, payload = events[0]
    assert kind == 'pose_saved'
    assert payload['save_id'] == result['result']['save_id']
    assert payload['request_id'] == 'pose-1'
    assert payload['pose_name'] == 'inspection_home'
    assert payload['success'] is bool(success)
    assert ('error' in payload) is (not bool(success))


@pytest.mark.parametrize('pose_name', [None, '', '  ', 1, False, {}])
def test_pose_saving_rejects_invalid_name(pose_name):
    bridge, node, _, _ = make_pose_saving_bridge()
    result = bridge.command({'pose_name': pose_name})
    assert not result['accepted']
    assert result['error']['code'] == 'invalid_pose_name'
    node.create_client.return_value.call_async.assert_not_called()


def test_pose_saving_rejects_unavailable_service():
    bridge, node, _, _ = make_pose_saving_bridge()
    node.create_client.return_value.service_is_ready.return_value = False
    result = bridge.command({'pose_name': 'home'})
    assert result['error']['code'] == 'pose_saving_unavailable'
    node.create_client.return_value.call_async.assert_not_called()


def test_pose_saving_rejects_concurrent_requests():
    bridge, node, future, _ = make_pose_saving_bridge()
    assert bridge.command({'pose_name': 'home'})['accepted']
    assert bridge.command({'pose_name': 'other'})['error']['code'] == 'pose_saving_busy'
    node.create_client.return_value.call_async.assert_called_once()
    future.set_result(SimpleNamespace(success=1))
    node.create_client.return_value.call_async.return_value = Future()
    assert bridge.command({'pose_name': 'other'})['accepted']


def test_pose_saving_reports_async_service_exception():
    bridge, _, future, events = make_pose_saving_bridge()
    bridge.command({'pose_name': 'home'})
    future.set_exception(RuntimeError('service lost'))
    assert events[0][1]['success'] is False
    assert events[0][1]['error']['code'] == 'pose_saving_failed'


def test_pose_saving_reports_dispatch_exception():
    bridge, node, _, events = make_pose_saving_bridge()
    node.create_client.return_value.call_async.side_effect = RuntimeError('service lost')
    result = bridge.command({'pose_name': 'home'})
    assert result['error']['code'] == 'pose_saving_unavailable'
    assert events == []


def test_pose_saving_timeout_ignores_late_completion(monkeypatch):
    bridge, node, future, events = make_pose_saving_bridge()
    monkeypatch.setattr('centauro_hmi_backend.pose_saving.time.monotonic', lambda: 10.0)
    bridge.command({'pose_name': 'home'}, 'pose-1')
    bridge._expire()
    assert events == []
    monkeypatch.setattr('centauro_hmi_backend.pose_saving.time.monotonic', lambda: 41.0)
    future.set_running_or_notify_cancel()
    bridge._expire()
    node.create_client.return_value.remove_pending_request.assert_called_once_with(future)
    assert events[0][1]['error']['code'] == 'pose_saving_timeout'
    future.set_result(SimpleNamespace(success=1))
    assert len(events) == 1


def test_mock_poses_save_keeps_in_memory_behavior():
    backend = make_backend()
    backend.pose_saving = Mock()
    send(backend, FakeWebSocket(), {
        'payload': {'name': 'poses.save', 'pose_name': 'mock_home', 'pose': {}},
    })
    backend.pose_saving.command.assert_not_called()
    assert 'mock_home' in backend.robot.poses


@pytest.mark.parametrize('name,method', [('tf.lookup', 'command'), ('tf.cancel', 'cancel')])
def test_tf_commands_forward_to_action_bridge(name, method):
    backend = make_backend()
    websocket = FakeWebSocket()
    bridge_method = getattr(backend.tf_observation, method)
    bridge_method.return_value = {'accepted': True, 'result': {'observation_id': 'obs-1'}}
    payload = {'name': name, 'reference_frame': 'world', 'observed_frame': 'tool0'}

    send(backend, websocket, {'request_id': 'tf-1', 'payload': payload})

    if method == 'command':
        bridge_method.assert_called_once_with(payload, 'tf-1', websocket)
    else:
        bridge_method.assert_called_once_with(payload, websocket)
    response = json.loads(websocket.messages[0])
    assert response['request_id'] == 'tf-1'
    assert response['payload']['result']['observation_id'] == 'obs-1'


def test_cartesian_target_reset_routes_to_ik_bridge():
    backend = make_backend()
    websocket = FakeWebSocket()
    backend.ik_bridge = Mock()
    backend.ik_bridge.reset_to_current_tcp.return_value = {
        'accepted': True, 'result': {'observation_id': 'obs-1'},
    }

    send(backend, websocket, {
        'request_id': 'ik-reset-1',
        'payload': {'name': 'arm.cartesian_target.reset'},
    })

    backend.ik_bridge.reset_to_current_tcp.assert_called_once_with(
        backend.tf_observation, 'ik-reset-1')
    response = json.loads(websocket.messages[0])
    assert response['type'] == 'ack'
    assert response['request_id'] == 'ik-reset-1'
    assert response['payload'] == {
        'name': 'arm.cartesian_target.reset',
        'accepted': True,
        'result': {'observation_id': 'obs-1'},
    }


def test_reference_frame_command_routes_to_real_robot_adapter():
    backend = make_backend()
    websocket = FakeWebSocket()
    backend.robot.is_real = True
    backend.robot.set_reference_frame = AsyncMock(return_value={
        'accepted': True,
        'result': {'mode': 'cartesian_tcp', 'frame_id': 'camera_link'},
    })

    send(backend, websocket, {
        'request_id': 'frame-1',
        'payload': {
            'name': 'teleoperation.set_reference_frame',
            'mode': 'cartesian_tcp',
            'frame_id': 'camera_link',
        },
    })

    backend.robot.set_reference_frame.assert_awaited_once_with({
        'name': 'teleoperation.set_reference_frame',
        'mode': 'cartesian_tcp',
        'frame_id': 'camera_link',
    })
    response = json.loads(websocket.messages[0])
    assert response['type'] == 'ack'
    assert response['request_id'] == 'frame-1'
    assert response['payload']['accepted'] is True
    assert response['payload']['result']['frame_id'] == 'camera_link'


def test_disconnect_cancels_clients_tf_observations():
    backend = make_backend()
    websocket = FakeWebSocket()
    backend.transport.clients = set()
    backend.get_logger = lambda: Mock()

    asyncio.run(backend.ws_disconnected(websocket))

    backend.tf_observation.cancel_owner.assert_called_once_with(websocket)


def test_invalid_json_returns_invalid_command_error():
    backend = make_backend()
    websocket = FakeWebSocket()

    asyncio.run(backend.ws_command(websocket, '{'))

    response = json.loads(websocket.messages[0])
    assert response['type'] == 'error'
    assert response['payload']['code'] == 'invalid_command'


def test_new_websocket_client_receives_current_real_robot_status():
    backend = make_backend()
    websocket = FakeWebSocket()
    backend.transport.clients = {websocket}
    backend.get_logger = lambda: type('Logger', (), {'info': lambda self, _: None})()
    backend.real_status = type(
        'StatusBridge',
        (),
        {'snapshot': lambda self: ({'robot_mode': {'mode': 7}}, [])},
    )()

    asyncio.run(backend.ws_connected(websocket))

    response = json.loads(websocket.messages[0])
    assert response['type'] == 'robot_status'
    assert response['payload']['robot_mode']['mode'] == 7


def test_new_mock_websocket_client_receives_robot_description():
    backend = make_backend()
    websocket = FakeWebSocket()
    backend.transport.clients = {websocket}
    backend.get_logger = lambda: Mock()
    backend.real_status = None
    backend.robot_description = '<robot name="rbkairos_plus"/>'

    asyncio.run(backend.ws_connected(websocket))

    response = json.loads(websocket.messages[0])
    assert response['type'] == 'robot_description'
    assert response['payload'] == {
        'topic': '/robot/robot_description',
        'data': backend.robot_description,
    }


def test_periodic_command_does_not_return_ack():
    backend = make_backend()
    websocket = FakeWebSocket()

    send(backend, websocket, {
        'type': 'command',
        'payload': {
            'name': 'teleoperation.deadman',
            'active': True,
        },
    })

    assert websocket.messages == []
    assert backend.robot.deadman


@pytest.mark.parametrize('robot_type', ['real', 'mock'])
def test_every_websocket_connection_receives_current_tf_frames(robot_type):
    backend = make_backend()
    backend.transport.clients = set()
    backend.get_logger = lambda: Mock()
    backend.real_status = Mock() if robot_type == 'real' else None
    if backend.real_status is not None:
        backend.real_status.snapshot.return_value = ({}, [])
    frames = {'frames': ['base_link', 'tool0', 'world']}
    backend.tf_frames.snapshot.return_value = frames
    backend._last_tf_frames = frames

    for _ in range(2):
        websocket = FakeWebSocket()
        asyncio.run(backend.ws_connected(websocket))
        response = json.loads(websocket.messages[-1])
        assert response['type'] == 'tf_frames'
        assert response['payload'] == frames


@pytest.mark.parametrize('robot_type', ['real', 'mock'])
def test_publisher_sends_tf_frames_only_when_list_changes(monkeypatch, robot_type):
    from centauro_hmi_backend import node as node_module

    backend = make_backend()
    backend.transport.publish = AsyncMock()
    backend.get_parameter = lambda _: SimpleNamespace(value=20.0)
    backend.real_status = Mock() if robot_type == 'real' else None
    if backend.real_status is not None:
        backend.real_status.snapshot.return_value = ({}, [])
    backend.mock_camera = None
    initial = {'frames': []}
    discovered = {'frames': ['base_link', 'world']}
    cleared = {'frames': []}
    backend.tf_frames.snapshot.side_effect = [initial, discovered, discovered, cleared]
    monkeypatch.setattr(node_module.rclpy, 'ok', Mock(side_effect=[True] * 4 + [False]))
    monkeypatch.setattr(node_module.asyncio, 'sleep', AsyncMock())

    asyncio.run(backend.publisher_loop())

    messages = [
        json.loads(call.args[0])
        for call in backend.transport.publish.call_args_list
    ]
    assert [
        msg['payload'] for msg in messages if msg['type'] == 'tf_frames'
    ] == [initial, discovered, cleared]
    assert len([msg for msg in messages if msg['type'] == 'telemetry']) == 4


@pytest.mark.parametrize('robot_type', ['real', 'mock'])
def test_tf_frames_reach_websocket_clients_and_reconnects(monkeypatch, robot_type):
    from centauro_hmi_backend import node as node_module

    backend = make_backend()
    backend.get_logger = lambda: Mock()
    backend.get_parameter = lambda _: SimpleNamespace(value=20.0)
    backend.real_status = Mock() if robot_type == 'real' else None
    if backend.real_status is not None:
        backend.real_status.snapshot.return_value = ({}, [])
    backend._last_real_robot_status = None
    backend.mock_camera = None
    monkeypatch.setattr(node_module.rclpy, 'ok', lambda: True)
    backend.transport = WebSocketTransport(
        '127.0.0.1', 0, backend.ws_command, backend.ws_connected,
    )

    async def receive_frames(client):
        while True:
            msg = json.loads(await client.recv())
            if msg['type'] == 'tf_frames':
                return msg['payload']

    async def run():
        await backend.transport.start()
        publisher = asyncio.create_task(backend.publisher_loop())
        port = backend.transport._server.sockets[0].getsockname()[1]
        url = f'ws://127.0.0.1:{port}'
        try:
            async with websockets.connect(url) as first, websockets.connect(url) as second:
                assert await asyncio.wait_for(receive_frames(first), 2.0) == {'frames': []}
                assert await asyncio.wait_for(receive_frames(second), 2.0) == {'frames': []}
                expected = {'frames': ['base_link', 'tool0', 'world']}
                backend.tf_frames.snapshot.return_value = expected
                for client in (first, second):
                    while await asyncio.wait_for(receive_frames(client), 2.0) != expected:
                        pass
            async with websockets.connect(url) as reconnected:
                assert await asyncio.wait_for(receive_frames(reconnected), 2.0) == expected
        finally:
            publisher.cancel()
            await asyncio.gather(publisher, return_exceptions=True)
            await backend.transport.stop()

    asyncio.run(run())


def test_mock_base_joystick_uses_periodic_websocket_interface():
    backend = make_backend()
    websocket = FakeWebSocket()

    send(backend, websocket, {
        'type': 'command',
        'payload': {
            'name': 'base.joystick',
            'twist': {'linear': [0.5, -0.25, 0.0], 'angular': [0.0, 0.0, 0.4]},
        },
    })

    assert websocket.messages == []
    assert backend.robot._base_velocity == pytest.approx([0.5, -0.25, 0.6])


def test_invalid_mock_base_joystick_returns_protocol_error():
    backend = make_backend()
    websocket = FakeWebSocket()

    send(backend, websocket, {
        'type': 'command',
        'payload': {'name': 'base.joystick', 'twist': {'linear': [2, 0, 0], 'angular': [0, 0, 0]}},
    })

    assert json.loads(websocket.messages[0])['payload']['code'] == 'invalid_base_joystick'
    assert backend.inbound_stats.take_interval()['errors'] == 1


def test_sim_base_tf_uses_elapsed_time_and_keeps_publishing_when_stopped():
    backend = make_backend()
    now = Time(seconds=10.0)
    backend.get_clock = lambda: SimpleNamespace(now=lambda: now)
    backend._last_sim_base_update = Time(seconds=9.8)
    backend._sim_base_broadcaster = Mock()
    backend.robot.command('base.joystick', {
        'twist': {'linear': [0.5, -0.25, 0.0], 'angular': [0.0, 0.0, 0.0]},
    })

    backend.publish_sim_base()

    transform = backend._sim_base_broadcaster.sendTransform.call_args.args[0]
    assert transform.header.stamp == now.to_msg()
    assert transform.header.frame_id == 'base_link'
    assert transform.child_frame_id == 'sim_base'
    assert transform.transform.translation.x == pytest.approx(0.1)
    assert transform.transform.translation.y == pytest.approx(-0.05)
    assert transform.transform.translation.z == 0.0
    assert transform.transform.rotation.w == 1.0

    backend.robot._last_base_command -= 1.0
    now = Time(seconds=10.2)
    backend.publish_sim_base()

    assert backend._sim_base_broadcaster.sendTransform.call_count == 2
    stopped = backend._sim_base_broadcaster.sendTransform.call_args.args[0]
    assert stopped.header.stamp == now.to_msg()
    assert stopped.transform == transform.transform


def test_sim_base_tf_encodes_yaw_as_unit_quaternion():
    backend = make_backend()
    now = Time(seconds=10.0)
    backend.get_clock = lambda: SimpleNamespace(now=lambda: now)
    backend._last_sim_base_update = now
    backend._sim_base_broadcaster = Mock()
    backend.robot.base_pose = [1.0, 2.0, math.pi / 2.0]

    backend.publish_sim_base()

    transform = backend._sim_base_broadcaster.sendTransform.call_args.args[0]
    rotation = transform.transform.rotation
    assert [rotation.x, rotation.y, rotation.z, rotation.w] == pytest.approx(
        [0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)]
    )


def test_command_without_name_is_rejected_and_counted_as_error():
    backend = make_backend()
    websocket = FakeWebSocket()

    send(backend, websocket, {'type': 'command', 'payload': {}})

    assert json.loads(websocket.messages[0])['payload']['code'] == 'invalid_command'
    assert backend.inbound_stats.take_interval()['errors'] == 1


def test_model_get_returns_manifest():
    backend = make_backend()
    websocket = FakeWebSocket()

    send(backend, websocket, {'type': 'command', 'request_id': 'model-1', 'payload': {'name': 'robot.model.get'}})

    response = json.loads(websocket.messages[0])
    assert response['payload']['result']['model_id'] == 'model-1'


def test_model_download_sends_ack_then_chunks():
    backend = make_backend()
    websocket = FakeWebSocket()

    send(backend, websocket, {'type': 'command', 'request_id': 'model-2', 'payload': {'name': 'robot.model.download'}})

    assert json.loads(websocket.messages[0])['type'] == 'ack'
    assert json.loads(websocket.messages[1])['type'] == 'robot_model_chunk'


@pytest.mark.parametrize('name', ['robot.model.get', 'robot.model.download'])
def test_real_model_commands_wait_for_description(name):
    backend = make_backend()
    backend.robot.is_real = True
    backend.robot_model = None
    websocket = FakeWebSocket()

    send(backend, websocket, {'request_id': 'model', 'payload': {'name': name}})

    response = json.loads(websocket.messages[0])
    assert response['request_id'] == 'model'
    assert response['payload']['accepted'] is False
    assert response['payload']['error']['code'] == 'robot_model_unavailable'


def test_real_description_provides_updated_model_and_download(tmp_path):
    backend = make_backend()
    backend.robot.is_real = True
    backend.robot_model = None
    backend._robot_model_root = tmp_path
    backend.get_parameter = lambda name: SimpleNamespace(value={
        'robot_model_max_size_bytes': 100000,
        'robot_model_chunk_size': 100,
    }[name])
    websocket = FakeWebSocket()

    backend._on_robot_description(SimpleNamespace(data='<robot name="first"/>'))
    send(backend, websocket, {'request_id': 'first', 'payload': {'name': 'robot.model.get'}})
    first = json.loads(websocket.messages[-1])['payload']['result']['model_id']
    backend._on_robot_description(SimpleNamespace(data='<robot name="second"/>'))
    send(backend, websocket, {'request_id': 'second', 'payload': {'name': 'robot.model.download'}})

    response = json.loads(websocket.messages[1])
    assert response['payload']['accepted'] is True
    assert response['payload']['result']['model_id'] != first
    chunks = [json.loads(raw)['payload'] for raw in websocket.messages[2:]]
    assert all(chunk['model_id'] == response['payload']['result']['model_id'] for chunk in chunks)
    data = b''.join(base64.b64decode(chunk['data']) for chunk in chunks)
    with zipfile.ZipFile(io.BytesIO(data)) as archive:
        assert b'name="second"' in archive.read('robot.urdf')


def test_real_empty_description_clears_previous_model():
    backend = make_backend()
    backend.robot_description = '<robot/>'
    backend.get_logger = lambda: Mock()
    websocket = FakeWebSocket()

    backend._on_robot_description(SimpleNamespace(data=''))
    send(backend, websocket, {'request_id': 'model', 'payload': {'name': 'robot.model.get'}})

    assert backend.robot_description is None
    assert json.loads(websocket.messages[0])['payload']['error']['code'] == 'robot_model_unavailable'


def test_invalid_real_description_is_reported_in_ack(tmp_path):
    backend = make_backend()
    backend._robot_model_root = tmp_path
    backend.get_parameter = lambda name: SimpleNamespace(value=100000)
    websocket = FakeWebSocket()

    backend._on_robot_description(SimpleNamespace(data='<robot>'))
    send(backend, websocket, {'request_id': 'model', 'payload': {'name': 'robot.model.get'}})

    assert json.loads(websocket.messages[0])['payload']['error']['code'] == 'robot_model_error'


def test_model_errors_are_reported_in_ack():
    backend = make_backend()
    backend.robot_model.manifest = Mock(side_effect=FileNotFoundError('missing mesh'))
    websocket = FakeWebSocket()

    send(backend, websocket, {'request_id': 'model', 'payload': {'name': 'robot.model.get'}})

    response = json.loads(websocket.messages[0])
    assert response['request_id'] == 'model'
    assert response['payload']['error'] == {'code': 'robot_model_error', 'message': 'missing mesh'}


def test_shutdown_timeout_still_stops_loop_and_destroys_node(monkeypatch):
    from unittest.mock import Mock
    from centauro_hmi_backend import node as node_module

    # Python 3.10's concurrent.futures.TimeoutError isn't builtins.TimeoutError.
    class LegacyFutureTimeoutError(Exception):
        pass

    monkeypatch.setattr(node_module, 'FutureTimeoutError', LegacyFutureTimeoutError)
    backend = HmiBackend.__new__(HmiBackend)
    backend._shutting_down = False
    backend.loop = Mock()
    future = Mock()
    future.result.side_effect = LegacyFutureTimeoutError

    def submit(coroutine, loop):
        coroutine.close()
        return future

    monkeypatch.setattr(node_module.asyncio, 'run_coroutine_threadsafe', submit)
    destroy = Mock()
    monkeypatch.setattr(node_module.Node, 'destroy_node', destroy)

    backend.destroy_node()

    future.cancel.assert_called_once_with()
    backend.loop.call_soon_threadsafe.assert_called_once_with(backend.loop.stop)
    destroy.assert_called_once_with()
