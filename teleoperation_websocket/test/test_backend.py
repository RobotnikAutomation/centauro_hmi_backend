import asyncio
import base64
from concurrent.futures import Future
import io
import json
import math
import threading
import uuid
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock
import zipfile

import pytest
import rclpy
import websockets
import yaml
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Image
from manipulation_msgs.srv import SavePose

from teleoperation_backend.teleoperation_backend import TeleoperationBackend
from teleoperation_backend.pose_saving import PoseSavingBridge
from teleoperation_backend.stats import InboundStats
from teleoperation_websocket.adapter import WebSocketAdapter
from teleoperation_websocket.transport import WebSocketTransport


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
    backend = TeleoperationBackend.__new__(TeleoperationBackend)
    backend.adapter = WebSocketAdapter(backend, '127.0.0.1', 0)
    backend.lock = threading.Lock()
    backend.robot = Mock()
    backend.robot.command.return_value = {'accepted': True}
    backend.robot.take_events.return_value = []
    backend.robot.availability.return_value = {'available': True, 'error': None}
    backend.robot.snapshot.return_value = {'teleoperation': {'available': True, 'error': None}}
    backend.adapter.transport = FakeTransport()
    backend.robot_model = FakeModelProvider()
    backend.robot_description = None
    backend.robot_description_topic = '/robot/robot_description'
    backend.live_point_cloud = Mock()
    backend.live_point_cloud.snapshot.return_value = []
    backend.real_status = Mock()
    backend.real_status.snapshot.return_value = ({}, [])
    backend.real_status.snapshot_constraints.return_value = None
    backend._last_real_robot_status = None
    backend.tf_frames = Mock()
    backend.tf_observation = Mock()
    backend.tf_observation.availability.return_value = {'available': True, 'error': None}
    backend.ik_bridge = Mock()
    backend.ik_bridge.availability.return_value = {'available': True, 'error': None}
    backend.pose_saving = Mock()
    backend.pose_saving.availability.return_value = {}
    backend.sensor_availability = Mock()
    backend.sensor_availability.snapshot.return_value = {}
    backend._last_dependency_availability = None
    backend.arm_goals = Mock()
    backend.arm_goals.availability.return_value = {
        'available': True, 'planning_available': True, 'execution_available': True, 'error': None,
    }
    backend.arm_goals.initial_messages.return_value = []
    backend.tf_frames.snapshot.return_value = {'frames': []}
    backend._last_tf_frames = None
    backend.inbound_stats = InboundStats()
    backend.events = []
    backend.publish_event = lambda kind, payload: backend.events.append((kind, payload))
    return backend


def send(backend, websocket, data):
    asyncio.run(backend.adapter.command(websocket, json.dumps(data)))


def test_backend_reads_resource_locations_from_ros_parameters(tmp_path, monkeypatch):
    from teleoperation_backend import teleoperation_backend as backend_module
    from teleoperation_backend import pad_config

    pad_path = tmp_path / 'custom' / 'controller' / 'gamepad.yaml'
    pad_path.parent.mkdir(parents=True)
    pad_path.write_text(yaml.safe_dump({'/**': {'robotnik_pad': {'ros__parameters': {
        'Movement': {'max_linear_speed': 0.7, 'max_angular_speed': 1.2},
    }}}}))
    config = tmp_path / 'backend.yaml'
    config.write_text(yaml.safe_dump({'teleoperation_backend': {'ros__parameters': {
        'robot.pad_model': 'gamepad',
        'robot.pad_config_package': 'custom_bringup',
        'robot.pad_config_directory': 'custom/controller',
        'robot_model.package': 'custom_model',
        'robot_model.urdf': 'models/custom.urdf',
        'robot_model.meshes': 'assets',
    }}}))
    pad_lookup = Mock(return_value=str(tmp_path))
    model_lookup = Mock(return_value=str(tmp_path))
    monkeypatch.setattr(pad_config, 'get_package_share_directory', pad_lookup)
    monkeypatch.setattr(backend_module, 'get_package_share_directory', model_lookup)
    robot_factory = Mock()
    monkeypatch.setattr(backend_module, 'RobotnikTeleoperationRobot', robot_factory)
    for name in ('LivePointCloudBridge', 'RealStatusBridge', 'PoseSavingBridge',
                 'TfFramesBridge', 'TfObservationBridge', 'CartesianIkBridge', 'ArmGoalsBridge'):
        if name == 'RealStatusBridge':
            monkeypatch.setattr(backend_module.RealStatusBridge, '__init__', lambda *args, **kwargs: None)
        else:
            monkeypatch.setattr(backend_module, name, Mock())

    rclpy.init(args=['--ros-args', '--params-file', str(config)])
    backend = None
    try:
        backend = TeleoperationBackend()
        pad_lookup.assert_called_once_with('custom_bringup')
        model_lookup.assert_called_once_with('custom_model')
        assert robot_factory.call_args.kwargs['base_max_linear_speed'] == 0.7
        assert robot_factory.call_args.kwargs['base_max_angular_speed'] == 1.2
        assert backend._robot_model_urdf == 'models/custom.urdf'
        assert backend._robot_model_meshes == 'assets'
    finally:
        if backend is not None:
            backend.destroy_node()
        rclpy.shutdown()


def test_decoded_command_dispatch_returns_events_without_transport():
    backend = make_backend()
    backend.adapter.transport = None
    event = ('operation_status', {'operation_id': 'old', 'status': 'cancelled'})
    backend.robot.take_events.return_value = [event]

    outcome = asyncio.run(backend.execute_command(
        'example.command', {'value': 1},
    ))

    assert outcome.result == {'accepted': True}
    assert outcome.events == [event]
    backend.robot.command.assert_called_once_with('example.command', {'value': 1})
    assert backend.events == []


def test_full_backend_websocket_starts_without_arm_providers(tmp_path, monkeypatch):
    from teleoperation_backend import pad_config
    from teleoperation_backend import teleoperation_backend as backend_module

    prefix = '/hmi_unavailable_' + uuid.uuid4().hex
    (tmp_path / 'test_pad.yaml').write_text(yaml.safe_dump({
        '/**': {'robotnik_pad': {'ros__parameters': {
            'Movement': {'max_linear_speed': 0.7, 'max_angular_speed': 1.2},
        }}},
    }))
    config = tmp_path / 'backend.yaml'
    config.write_text(yaml.safe_dump({'teleoperation_backend': {'ros__parameters': {
        'robot_model.package': 'test_model',
        'robot.pad_model': 'test_pad',
        'robot.pad_config_package': 'test_pad_package',
        'robot.pad_config_directory': '.',
        'robot.teleoperation_node_name': prefix + '/servo',
        'robot.base_cmd_vel_topic': prefix + '/base_cmd_vel',
        'robot.joint_states_topic': prefix + '/joint_states',
        'robot.description_topic': prefix + '/robot_description',
        'robot.image_streams': ['front_camera=' + prefix + '/image'],
        'robot.scans_topic': prefix + '/scans',
        'robot.pointcloud_topic': prefix + '/pointcloud',
        'robot.battery_topic': prefix + '/battery',
        'ik.namespace': prefix.strip('/'),
        'tf.action_name': prefix + '/observe_transform',
        'pose_saving.service_name': prefix + '/pose_save',
        'pose_saving.list_service_name': prefix + '/pose_list',
        'pose_saving.get_service_name': prefix + '/pose_get',
        'pose_saving.remove_service_name': prefix + '/pose_remove',
        'sensor_freshness_timeout_sec': 0.4,
        'arm_goals.move_action_name': prefix + '/move',
        'arm_goals.approve_service_name': prefix + '/approve',
        'arm_goals.abort_action_name': prefix + '/abort',
        'arm_goals.resume_service_name': prefix + '/resume',
        'arm_goals.preview_topic_name': prefix + '/preview',
    }}}))
    monkeypatch.setattr(pad_config, 'get_package_share_directory', lambda _: str(tmp_path))
    monkeypatch.setattr(backend_module, 'get_package_share_directory', lambda _: str(tmp_path))
    rclpy.init(args=['--ros-args', '--params-file', str(config)])
    backend = None
    executor = None
    executor_thread = None

    async def check():
        image_publisher = backend.create_publisher(Image, prefix + '/image', 10)
        adapter = WebSocketAdapter(backend, '127.0.0.1', 0)
        try:
            await adapter.start()
            port = adapter.transport._server.sockets[0].getsockname()[1]
            async with websockets.connect(f'ws://127.0.0.1:{port}') as client:
                initial = {}
                while 'joint_limit_thresholds' not in initial:
                    reply = json.loads(await asyncio.wait_for(client.recv(), 3.0))
                    initial[reply['type']] = reply['payload']
                assert not initial['teleoperation_status']['available']
                assert not initial['arm_availability']['available']
                dependencies = initial['dependency_availability']
                assert set(dependencies['pose_services']) == {'save', 'list', 'get', 'remove'}
                assert not dependencies['pose_services']['save']['available']
                assert set(dependencies['sensors']) == {
                    'battery', 'joint_states', 'scans', 'pointcloud', 'camera.front_camera',
                }
                assert all(not status['available'] for status in dependencies['sensors'].values())
                for name, fields, error_code in [
                    ('teleoperation.enable', {}, 'teleoperation_unavailable'),
                    ('arm.plan_to_named_pose', {'pose_name': 'home'}, 'arm_action_unavailable'),
                    ('joint_limits.slowdown.get', {}, None),
                ]:
                    await client.send(json.dumps({
                        'request_id': name, 'payload': {'name': name, **fields},
                    }))
                    while True:
                        reply = json.loads(await asyncio.wait_for(client.recv(), 3.0))
                        if reply['type'] == 'ack' and reply.get('request_id') == name:
                            break
                    assert reply['payload']['accepted'] is (error_code is None)
                    if error_code is not None:
                        assert reply['payload']['error']['code'] == error_code

                async def publish_images():
                    while True:
                        image_publisher.publish(Image())
                        await asyncio.sleep(0.1)

                async def wait_for_camera(available):
                    while True:
                        event = json.loads(await asyncio.wait_for(client.recv(), 3.0))
                        if event['type'] == 'dependency_availability':
                            camera = event['payload']['sensors']['camera.front_camera']
                            if camera['available'] == available:
                                return camera

                publisher_task = asyncio.create_task(publish_images())
                try:
                    assert (await asyncio.wait_for(wait_for_camera(True), 5.0))['error'] is None
                finally:
                    publisher_task.cancel()
                    await asyncio.gather(publisher_task, return_exceptions=True)
                stale = await asyncio.wait_for(wait_for_camera(False), 5.0)
                assert stale['error']['code'] == 'sensor_unavailable'
                assert stale['error']['message'].endswith('message stream is stale')
                publisher_task = asyncio.create_task(publish_images())
                try:
                    recovered = await asyncio.wait_for(wait_for_camera(True), 5.0)
                    assert recovered['error'] is None
                finally:
                    publisher_task.cancel()
                    await asyncio.gather(publisher_task, return_exceptions=True)

                async def wait_for_pose_save(available):
                    while True:
                        event = json.loads(await asyncio.wait_for(client.recv(), 3.0))
                        if event['type'] == 'dependency_availability':
                            save = event['payload']['pose_services']['save']
                            if save['available'] == available:
                                return save

                service = backend.create_service(
                    SavePose, prefix + '/pose_save', lambda request, response: response,
                )
                try:
                    assert (await asyncio.wait_for(wait_for_pose_save(True), 5.0))['error'] is None
                finally:
                    backend.destroy_service(service)
                unavailable = await asyncio.wait_for(wait_for_pose_save(False), 5.0)
                assert unavailable['error']['code'] == 'pose_saving_unavailable'
        finally:
            await adapter.stop()

    try:
        backend = TeleoperationBackend()
        executor = SingleThreadedExecutor()
        executor.add_node(backend)
        executor_thread = threading.Thread(target=executor.spin)
        executor_thread.start()
        asyncio.run(check())
    finally:
        if executor is not None:
            executor.shutdown()
        if executor_thread is not None:
            executor_thread.join(timeout=3.0)
        if backend is not None:
            backend.destroy_node()
        rclpy.shutdown()


def test_decoded_tf_command_keeps_request_and_owner():
    backend = make_backend()
    owner = object()
    payload = {'reference_frame': 'base', 'observed_frame': 'tool'}
    backend.tf_observation.command.return_value = {'accepted': True}

    outcome = asyncio.run(backend.execute_command('tf.lookup', payload, 'req-1', owner))

    assert outcome.result == {'accepted': True}
    backend.tf_observation.command.assert_called_once_with(payload, 'req-1', owner)


@pytest.mark.parametrize('name', [
    'arm.plan_to_named_pose', 'poses.execute', 'arm.plan_to_joint_configuration',
    'arm.plan_to_cartesian_quaternion', 'arm.plan_to_cartesian_rpy',
    'arm.plan_to_cartesian_euler_xyz', 'arm.get_planned_trajectory',
    'arm.confirm_plan', 'arm.execute_trajectory', 'arm.execute_pending_trajectory',
    'arm.cancel_plan', 'operation.cancel', 'arm.abort_execution', 'arm.resume_execution',
    'arm.trajectory_deadman',
])
def test_arm_commands_route_to_ros_bridge_without_servo_or_transport_ownership(name):
    backend = make_backend()
    backend.arm_goals.command.return_value = {'accepted': True, 'result': {'operation_id': 'arm-1'}}
    payload = {'name': name, 'operation_id': 'arm-1'}
    owner = object()
    result = asyncio.run(backend.execute_command(name, payload, 'req-arm', owner))
    backend.arm_goals.command.assert_called_once_with(name, payload, 'req-arm', owner)
    backend.robot.command.assert_not_called()
    assert result.result['accepted']


def test_reconnect_receives_current_arm_preview_and_disconnect_revokes_supervision():
    backend = make_backend()
    preview = {'operation_id': 'arm-1', 'trajectory_id': 'plan-1'}
    backend.arm_goals.initial_messages.return_value = [('planned_trajectory', preview)]
    assert ('planned_trajectory', preview) in backend.initial_messages()
    owner = object()
    backend.disconnect_owner(owner)
    backend.arm_goals.disconnect_owner.assert_called_once_with(owner)
    backend.arm_goals.shutdown.assert_not_called()


def test_websocket_connects_with_dependency_errors_and_keeps_unrelated_endpoints():
    backend = make_backend()
    backend.get_logger = lambda: Mock()
    backend.adapter.transport.clients = set()
    servo_error = {'code': 'teleoperation_unavailable', 'message': 'Servo node is unavailable'}
    arm_error = {'code': 'arm_action_unavailable', 'message': 'Universal interface is unavailable'}
    backend.robot.availability.return_value = {'available': False, 'error': servo_error}
    backend.robot.snapshot.return_value = {
        'teleoperation': {'available': False, 'error': servo_error},
    }
    backend.arm_goals.availability.return_value = {
        'available': False, 'planning_available': False,
        'execution_available': False, 'error': arm_error,
    }
    backend.tf_observation.command.return_value = {'accepted': True}
    client = FakeWebSocket()
    asyncio.run(backend.adapter.connected(client))
    initial = {message['type']: message['payload']
               for raw in client.messages if (message := json.loads(raw))}
    assert initial['teleoperation_status']['error'] == servo_error
    assert initial['arm_availability']['error'] == arm_error
    assert 'joint_limit_thresholds' in initial

    for name in ('arm.cartesian_target', 'arm.cartesian_target.reset'):
        send(backend, client, {'request_id': 'denied', 'payload': {'name': name}})
        response = json.loads(client.messages[-1])
        assert response['request_id'] == 'denied'
        if name == 'arm.cartesian_target':
            assert response['type'] == 'error'
            assert response['payload'] == servo_error
        else:
            assert not response['payload']['accepted']
            assert response['payload']['error'] == servo_error
    backend.ik_bridge.command.assert_not_called()
    backend.ik_bridge.reset_to_current_tcp.assert_not_called()
    send(backend, client, {'payload': {
        'name': 'tf.lookup', 'reference_frame': 'base', 'observed_frame': 'tool',
    }})
    assert json.loads(client.messages[-1])['payload']['accepted']
    send(backend, client, {'payload': {'name': 'robot.model.get'}})
    assert json.loads(client.messages[-1])['payload']['accepted']


@pytest.mark.parametrize('kind, correlation', [
    ('ik_solution', {}),
    ('cartesian_target_reset', {'request_id': 'reset-1'}),
])
def test_inflight_ik_results_do_not_expose_data_after_servo_loss(kind, correlation):
    backend = make_backend()
    error = {'code': 'teleoperation_unavailable', 'message': 'Servo node is unavailable'}
    backend.robot.availability.return_value = {'available': False, 'error': error}
    backend._publish_ik_event(kind, {
        'final': False, 'positions': [0.2] * 6, 'joint_names': ['joint'] * 6, **correlation,
    })
    assert backend.events == [(kind, {
        'final': False, 'success': False, 'error': error, 'message': error['message'],
        **correlation,
    })]


def test_dependency_status_changes_are_broadcast_with_errors_and_recovery():
    backend = make_backend()
    backend.get_parameter = lambda _: SimpleNamespace(value=20.0)
    backend._last_teleoperation_status = backend._last_arm_availability = None
    backend.robot.operation = None
    backend.ik_bridge = Mock()
    backend.state_pub = Mock()
    backend.robot.snapshot.return_value = {
        'feedback_available': False, 'teleoperation': {'available': True, 'error': None},
    }
    ready = dict(backend.arm_goals.availability.return_value)
    error = {'code': 'arm_action_unavailable', 'message': 'Universal interface is unavailable'}
    unavailable = {
        'available': False, 'planning_available': False,
        'execution_available': False, 'error': error,
    }

    backend.tick()
    backend.tick()
    backend.get_logger = lambda: Mock()
    backend.arm_goals.availability.return_value = unavailable
    backend.tick()
    backend.arm_goals.availability.return_value = ready
    backend.tick()

    assert [payload for kind, payload in backend.events if kind == 'arm_availability'] == [
        ready, unavailable, ready,
    ]


def test_dependency_status_broadcasts_only_changes():
    backend = make_backend()
    initial = backend.dependency_availability()
    backend._publish_dependency_availability()
    backend._publish_dependency_availability()
    error = {'code': 'tf_unavailable', 'message': 'TF action unavailable'}
    backend.tf_observation.availability.return_value = {'available': False, 'error': error}
    backend._publish_dependency_availability()
    backend.tf_observation.availability.return_value = {'available': True, 'error': None}
    backend._publish_dependency_availability()
    statuses = [payload for kind, payload in backend.events if kind == 'dependency_availability']
    assert statuses[0] == initial
    assert statuses[1]['tf'] == {'available': False, 'error': error}
    assert statuses[2] == initial
    assert len(statuses) == 3


def test_decoded_model_download_returns_chunks_to_adapter():
    backend = make_backend()
    outcome = asyncio.run(backend.execute_command('robot.model.download', {}))

    assert outcome.result['accepted']
    assert outcome.model_chunks is not None
    assert list(outcome.model_chunks) == [{
        'model_id': 'model-1', 'sequence': 0, 'total': 1, 'data': 'emlw',
    }]


def test_disconnect_owner_cancels_owned_observations():
    backend = make_backend()
    owner = object()

    backend.disconnect_owner(owner)

    backend.tf_observation.cancel_owner.assert_called_once_with(owner)
    backend.arm_goals.disconnect_owner.assert_called_once_with(owner)


def test_event_is_forwarded_to_ros_and_registered_listeners():
    backend = TeleoperationBackend.__new__(TeleoperationBackend)
    backend.event_pub = Mock()
    backend._event_listeners = []
    backend._event_listeners_lock = threading.Lock()
    listener = Mock()
    backend.add_event_listener(listener)

    payload = {'ready': [True]}
    backend.publish_event('status', payload)
    payload['ready'][0] = False
    ros_event = json.loads(backend.event_pub.publish.call_args.args[0].data)
    assert listener.call_args.args[0] == ros_event
    assert ros_event['type'] == 'status'
    assert ros_event['payload'] == {'ready': [True]}
    backend.remove_event_listener(listener)
    backend.publish_event('other', {})
    listener.assert_called_once()


def test_ros_command_dispatches_without_a_adapter():
    backend = make_backend()
    del backend.adapter
    backend.get_logger = lambda: Mock()

    asyncio.run(backend._handle_ros_command(
        '{"request_id":"r1","payload":{"name":"teleoperation.deadman","active":true}}'))

    backend.robot.command.assert_called_once_with(
        'teleoperation.deadman', {'name': 'teleoperation.deadman', 'active': True},
    )
    stats = backend.inbound_stats.take_interval()
    assert stats['by_source'] == {'ros2': 1}
    assert stats['errors'] == 0


def test_ros_command_logs_invalid_input():
    backend = make_backend()
    logger = Mock()
    backend.get_logger = lambda: logger

    asyncio.run(backend._handle_ros_command('{"payload":{"name":[]}}'))

    logger.warning.assert_called_once()
    assert backend.inbound_stats.take_interval()['errors'] == 1


def test_initial_messages_do_not_require_transport():
    backend = make_backend()
    backend.adapter.transport = None
    backend.robot_description = '<robot/>'
    backend.real_status = Mock()
    backend.real_status.snapshot.return_value = ({'battery_percentage': 50.0}, [])

    assert backend.initial_messages() == [
        ('robot_description', {'topic': '/robot/robot_description', 'data': '<robot/>'}),
        ('robot_status', {'battery_percentage': 50.0}),
        ('tf_frames', {'frames': []}),
        ('teleoperation_status', {'available': True, 'error': None}),
        ('arm_availability', {
            'available': True, 'planning_available': True, 'execution_available': True, 'error': None,
        }),
        ('dependency_availability', {
            'ik': {'available': True, 'error': None},
            'tf': {'available': True, 'error': None},
            'pose_services': {}, 'sensors': {},
        }),
    ]


def test_telemetry_batches_report_changes_and_consume_new_sensor_frames():
    backend = make_backend()
    backend.adapter.transport = None
    backend.real_status = Mock()
    backend.real_status.snapshot.side_effect = [
        ({'battery_percentage': 50.0}, [{'stream_id': 'camera'}]),
        ({'battery_percentage': 50.0}, []),
    ]
    backend.live_point_cloud = Mock()
    backend.live_point_cloud.snapshot.side_effect = [[{'source': 'scans'}], []]
    backend._last_real_robot_status = None

    first = backend.telemetry_messages()
    second = backend.telemetry_messages()

    assert [kind for kind, _ in first] == [
        'telemetry', 'tf_frames', 'robot_status', 'tool_camera', 'point_cloud',
    ]
    assert [kind for kind, _ in second] == ['telemetry']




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


def test_pose_services_report_independent_availability_and_recovery():
    bridge, list_client, _, _ = make_pose_listing_bridge()
    for client in (bridge._client, list_client, bridge._get_client, bridge._remove_client):
        client.service_is_ready.return_value = True
    list_client.service_is_ready.return_value = False
    status = bridge.availability()
    assert status['list']['error']['code'] == 'pose_listing_unavailable'
    assert '/custom/list_poses' in status['list']['error']['message']
    assert all(status[name]['available'] for name in ('save', 'get', 'remove'))
    assert bridge.list_poses()['error']['code'] == status['list']['error']['code']
    list_client.service_is_ready.return_value = True
    assert bridge.availability()['list'] == {'available': True, 'error': None}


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
    monkeypatch.setattr('teleoperation_backend.pose_saving.time.monotonic', lambda: 10.0)
    bridge.list_poses('poses-1')
    bridge._expire()
    assert events == []
    future.set_running_or_notify_cancel()
    monkeypatch.setattr('teleoperation_backend.pose_saving.time.monotonic', lambda: 41.0)
    bridge._expire()
    client.remove_pending_request.assert_called_once_with(future)
    assert events[0][1]['error']['code'] == 'pose_listing_timeout'
    assert events[0][1]['request_id'] == 'poses-1'
    future.set_result(SimpleNamespace(success=True, names=['home'], message='Loaded'))
    assert len(events) == 1
    client.call_async.return_value = Future()
    assert bridge.list_poses('poses-2')['accepted']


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
    monkeypatch.setattr('teleoperation_backend.pose_saving.time.monotonic', lambda: 10.0)
    result = getattr(bridge, method)({'pose_name': 'home'}, 'pose-db-1')
    assert result['accepted']
    future.set_running_or_notify_cancel()

    monkeypatch.setattr('teleoperation_backend.pose_saving.time.monotonic', lambda: 41.0)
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
    monkeypatch.setattr('teleoperation_backend.pose_saving.time.monotonic', lambda: 10.0)
    bridge.command({'pose_name': 'home'}, 'pose-1')
    bridge._expire()
    assert events == []
    monkeypatch.setattr('teleoperation_backend.pose_saving.time.monotonic', lambda: 41.0)
    future.set_running_or_notify_cancel()
    bridge._expire()
    node.create_client.return_value.remove_pending_request.assert_called_once_with(future)
    assert events[0][1]['error']['code'] == 'pose_saving_timeout'
    future.set_result(SimpleNamespace(success=1))
    assert len(events) == 1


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
    backend.adapter.transport.clients = set()
    backend.get_logger = lambda: Mock()

    asyncio.run(backend.adapter.disconnected(websocket))

    backend.tf_observation.cancel_owner.assert_called_once_with(websocket)


def test_invalid_json_returns_invalid_command_error():
    backend = make_backend()
    websocket = FakeWebSocket()

    asyncio.run(backend.adapter.command(websocket, '{'))

    response = json.loads(websocket.messages[0])
    assert response['type'] == 'error'
    assert response['payload']['code'] == 'invalid_command'


def test_new_websocket_client_receives_current_real_robot_status():
    backend = make_backend()
    websocket = FakeWebSocket()
    backend.adapter.transport.clients = {websocket}
    backend.get_logger = lambda: type('Logger', (), {'info': lambda self, _: None})()
    backend.real_status = type(
        'StatusBridge',
        (),
        {
            'snapshot': lambda self: ({'robot_mode': {'mode': 7}}, []),
            'snapshot_constraints': lambda self: None,
        },
    )()

    asyncio.run(backend.adapter.connected(websocket))

    response = json.loads(websocket.messages[0])
    assert response['type'] == 'robot_status'
    assert response['payload']['robot_mode']['mode'] == 7


def test_new_websocket_client_receives_robot_description():
    backend = make_backend()
    websocket = FakeWebSocket()
    backend.adapter.transport.clients = {websocket}
    backend.get_logger = lambda: Mock()
    backend.robot_description = '<robot name="rbkairos_plus"/>'

    asyncio.run(backend.adapter.connected(websocket))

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
    backend.robot.command.assert_called_once_with(
        'teleoperation.deadman', {'name': 'teleoperation.deadman', 'active': True},
    )


def test_every_websocket_connection_receives_current_tf_frames():
    backend = make_backend()
    backend.adapter.transport.clients = set()
    backend.get_logger = lambda: Mock()
    frames = {'frames': ['base_link', 'tool0', 'world']}
    backend.tf_frames.snapshot.return_value = frames
    backend._last_tf_frames = frames

    for _ in range(2):
        websocket = FakeWebSocket()
        asyncio.run(backend.adapter.connected(websocket))
        response, = [
            message for raw in websocket.messages
            if (message := json.loads(raw))['type'] == 'tf_frames'
        ]
        assert response['payload'] == frames


def test_publisher_sends_tf_frames_only_when_list_changes(monkeypatch):
    from teleoperation_backend import teleoperation_backend as node_module

    backend = make_backend()
    backend.adapter.transport.publish = AsyncMock()
    backend.get_parameter = lambda _: SimpleNamespace(value=20.0)
    initial = {'frames': []}
    discovered = {'frames': ['base_link', 'world']}
    cleared = {'frames': []}
    backend.tf_frames.snapshot.side_effect = [initial, discovered, discovered, cleared]
    monkeypatch.setattr(node_module.rclpy, 'ok', Mock(side_effect=[True] * 4 + [False]))
    monkeypatch.setattr(node_module.asyncio, 'sleep', AsyncMock())

    asyncio.run(backend.adapter.publisher_loop())

    messages = [
        json.loads(call.args[0])
        for call in backend.adapter.transport.publish.call_args_list
    ]
    assert [
        msg['payload'] for msg in messages if msg['type'] == 'tf_frames'
    ] == [initial, discovered, cleared]
    assert len([msg for msg in messages if msg['type'] == 'telemetry']) == 4


def test_tf_frames_reach_websocket_clients_and_reconnects(monkeypatch):
    from teleoperation_backend import teleoperation_backend as node_module

    backend = make_backend()
    backend.get_logger = lambda: Mock()
    backend.get_parameter = lambda _: SimpleNamespace(value=20.0)
    monkeypatch.setattr(node_module.rclpy, 'ok', lambda: True)
    backend.adapter.transport = WebSocketTransport(
        '127.0.0.1', 0, backend.adapter.command, backend.adapter.connected,
    )

    async def receive_frames(client):
        while True:
            msg = json.loads(await client.recv())
            if msg['type'] == 'tf_frames':
                return msg['payload']

    async def run():
        await backend.adapter.transport.start()
        publisher = asyncio.create_task(backend.adapter.publisher_loop())
        port = backend.adapter.transport._server.sockets[0].getsockname()[1]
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
            await backend.adapter.transport.stop()

    asyncio.run(run())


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
    backend._robot_model_package = 'custom_model'
    backend._robot_model_urdf = 'custom/arm.urdf'
    backend._robot_model_meshes = 'custom/meshes'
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
    backend._robot_model_package = 'custom_model'
    backend._robot_model_urdf = 'custom/arm.urdf'
    backend._robot_model_meshes = 'custom/meshes'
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


def test_shutdown_stops_loop_and_destroys_node(monkeypatch):
    from teleoperation_backend import teleoperation_backend as node_module

    backend = TeleoperationBackend.__new__(TeleoperationBackend)
    backend._shutting_down = False
    backend.loop = Mock()
    backend.loop.is_closed.return_value = False
    backend._loop_thread = Mock()
    backend._loop_thread.is_alive.return_value = False
    backend.arm_goals = Mock()
    destroy = Mock()
    monkeypatch.setattr(node_module.Node, 'destroy_node', destroy)

    backend.destroy_node()

    backend.loop.call_soon_threadsafe.assert_called_once_with(backend.loop.stop)
    backend._loop_thread.join.assert_called_once_with(timeout=2.0)
    backend.arm_goals.shutdown.assert_called_once_with()
    destroy.assert_called_once_with()
