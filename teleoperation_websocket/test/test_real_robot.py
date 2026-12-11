import asyncio
from concurrent.futures import Future
import json
from pathlib import Path
import threading
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest

from teleoperation_backend.robots.real_robot import (
    ROBOT_JOINT_NAMES,
    RobotnikTeleoperationRobot,
)
from teleoperation_backend import pad_config
from teleoperation_backend.sensor_availability import SensorAvailability
from teleoperation_backend.pad_config import load_pad_speed_limits
from teleoperation_websocket.adapter import WebSocketAdapter
from std_msgs.msg import Int32
from rcl_interfaces.msg import ParameterType


class FakePublisher:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class FakeClient:
    ready = True

    def service_is_ready(self):
        return self.ready


class FakeParameterValue:
    def __init__(self, value):
        self.type = (
            ParameterType.PARAMETER_STRING if isinstance(value, str)
            else ParameterType.PARAMETER_DOUBLE
        )
        self.double_value = value if isinstance(value, (int, float)) else 0.0
        self.string_value = value if isinstance(value, str) else ''


class FakeParameterResponse:
    def __init__(self, value=0.1, tcp_frame_id='robot_arm_tool0',
                 base_frame_id='robot_arm_base_link'):
        self.values = [
            FakeParameterValue(value),
            FakeParameterValue(tcp_frame_id),
            FakeParameterValue(base_frame_id),
        ]


class FakeFuture:
    def __init__(self, result):
        self._result = result

    def result(self):
        return self._result

    def exception(self):
        return None

    def add_done_callback(self, callback):
        callback(self)


class FakeParameterClient:
    def __init__(self, value=0.1, ready=True, tcp_frame_id='robot_arm_tool0',
                 base_frame_id='robot_arm_base_link'):
        self.value = value
        self.ready = ready
        self.tcp_frame_id = tcp_frame_id
        self.base_frame_id = base_frame_id
        self.requested_names = []
        self.set_requests = []
        self.set_successful = True
        self.set_reason = ''

    def services_are_ready(self):
        return self.ready

    def get_parameters(self, names):
        self.requested_names = names
        return FakeFuture(FakeParameterResponse(
            self.value, self.tcp_frame_id, self.base_frame_id,
        ))

    def set_parameters(self, parameters):
        self.set_requests.append(parameters)
        return FakeFuture(SimpleNamespace(results=[SimpleNamespace(
            successful=self.set_successful, reason=self.set_reason,
        )]))


class FakeNode:
    def __init__(self):
        self.publishers = {}
        self.subscriptions = {}

    def get_logger(self):
        return Mock()

    def create_publisher(self, message_type, topic, depth):
        publisher = FakePublisher()
        self.publishers[topic] = publisher
        return publisher

    def create_subscription(self, message_type, topic, callback, depth):
        self.subscriptions[topic] = callback
        return callback

    def create_client(self, service_type, service):
        return FakeClient()


def make_robot(parameter_client=None):
    node = FakeNode()
    parameter_client = parameter_client or FakeParameterClient()
    robot = RobotnikTeleoperationRobot(
        node, 0.5, '/robot/joint_states', parameter_client=parameter_client
    )
    return robot, node


def test_real_pad_speed_limits_are_loaded_from_configured_package_and_directory(tmp_path, monkeypatch):
    config_path = tmp_path / 'custom' / 'pads' / 'ps5.yaml'
    config_path.parent.mkdir(parents=True)
    config_path.write_text(
        '"/**":\n'
        '  robotnik_pad:\n'
        '    ros__parameters:\n'
        '      Movement:\n'
        '        max_linear_speed: 0.7\n'
        '        max_angular_speed: 1.2\n',
        encoding='utf-8',
    )
    requested_packages = []

    def get_package_share_directory(package_name):
        requested_packages.append(package_name)
        return str(tmp_path)

    monkeypatch.setattr(pad_config, 'get_package_share_directory', get_package_share_directory)

    assert load_pad_speed_limits('ps5', 'custom_bringup', 'custom/pads') == (0.7, 1.2)
    assert requested_packages == ['custom_bringup']


def test_pad_speed_limits_reject_invalid_model_and_missing_settings():
    with pytest.raises(ValueError, match='invalid pad model'):
        load_pad_speed_limits('../ps5', 'custom_bringup', 'custom/pads')
    with pytest.raises(ValueError, match='package and directory'):
        load_pad_speed_limits('ps5', '', 'custom/pads')


def test_ros_teleoperation_mode_feedback_updates_websocket_snapshot():
    robot, node = make_robot()
    mode_message = Int32()
    mode_message.data = 1

    node.subscriptions['/robot/arm/servo/teleoperation_mode/state'](mode_message)

    assert robot.snapshot()['teleoperation']['mode'] == 'cartesian_base'


def test_real_adapter_loads_teleoperation_parameters():
    node = FakeNode()
    parameter_client = FakeParameterClient()

    robot = RobotnikTeleoperationRobot(
        node, 0.5, '/robot/joint_states', parameter_client=parameter_client,
    )

    assert isinstance(robot, RobotnikTeleoperationRobot)
    assert parameter_client.requested_names == [
        'default_velocity_percentage', 'ee_frame_id', 'planning_frame_id',
    ]
    assert robot.snapshot()['teleoperation']['speed_percentage'] == 10.0


def test_parameter_query_waits_for_teleoperation_node_and_retries_on_tick():
    parameter_client = FakeParameterClient(value=0.35, ready=False)
    robot, _ = make_robot(parameter_client)

    assert robot._teleoperation_speed_loaded is False
    parameter_client.ready = True
    robot.tick(0.05)

    assert robot._teleoperation_speed_loaded is True
    assert robot.snapshot()['teleoperation']['speed_percentage'] == 35.0


def test_enable_is_rejected_until_teleoperation_parameter_is_read():
    parameter_client = FakeParameterClient(ready=False)
    robot, _ = make_robot(parameter_client)

    result = robot.command('teleoperation.enable', {})

    assert result['accepted'] is False
    assert result['error']['code'] == 'teleoperation_unavailable'


@pytest.mark.parametrize('name,payload', [
    ('teleoperation.enable', {}),
    ('teleoperation.set_mode', {'mode': 'joint'}),
    ('teleoperation.set_speed', {'percentage': 30.0}),
    ('teleoperation.deadman', {'active': True}),
    ('teleoperation.freedrive', {'active': True}),
    ('arm.joint_jog', {'velocities': [1.0] * 6}),
    ('arm.cartesian_jog', {}),
])
def test_missing_servo_rejects_arm_commands_but_not_base(name, payload):
    robot, node = make_robot(FakeParameterClient(ready=False))
    result = robot.command(name, payload)
    assert not result['accepted']
    assert result['error']['code'] == 'teleoperation_unavailable'
    assert '/robot/arm_teleoperation_node' in result['error']['message']
    assert robot.command('base.joystick', {
        'twist': {'linear': [0.2, 0.0, 0.0], 'angular': [0.0, 0.0, 0.0]},
    })['accepted']
    robot.publish_base_velocity()
    assert node.publishers['/robot/pad_teleop/cmd_vel'].messages[-1].linear.x == 0.2
    status = robot.snapshot()['teleoperation']
    assert not status['available']
    assert status['speed_percentage'] is None
    assert status['error'] == result['error']


def test_servo_loss_revokes_authorization_and_reloads_parameters_on_recovery():
    parameters = FakeParameterClient()
    robot, node = make_robot(parameters)
    robot.enabled = robot.deadman = robot.freedrive = True
    robot._motion_kind, robot._motion_active = 'joint', True
    parameters.ready = False

    robot.tick(0.05)

    assert not robot.availability()['available']
    assert not robot.enabled and not robot.deadman and not robot.freedrive
    assert node.publishers['/robot/arm/servo/deadman'].messages[-1].data is False
    assert list(node.publishers[
        '/robot/arm/servo/joint_teleoperation'
    ].messages[-1].velocities) == [0.0] * 6
    assert not asyncio.run(robot.set_reference_frame({
        'mode': 'cartesian_tcp', 'frame_id': 'tool',
    }))['accepted']
    parameters.value, parameters.ready = 0.4, True
    robot.tick(0.05)

    status = robot.snapshot()['teleoperation']
    assert status['available'] and status['error'] is None
    assert status['speed_percentage'] == 40.0
    assert not status['enabled'] and not status['deadman']


def test_servo_readiness_requires_enable_and_disable_services():
    robot, _ = make_robot()
    robot._enable_client.ready = False
    assert not robot.availability()['available']
    robot._enable_client.ready = True
    robot._disable_client.ready = False
    robot.tick(0.05)
    assert not robot.availability()['available']
    robot._disable_client.ready = True
    robot.tick(0.05)
    assert robot.availability()['available']


def test_late_enable_response_cannot_reenable_after_servo_recovery():
    parameters = FakeParameterClient()
    robot, _ = make_robot(parameters)
    pending = Future()
    robot._enable_client.call_async = Mock(return_value=pending)
    assert robot.command('teleoperation.enable', {})['accepted']
    parameters.ready = False
    robot.tick(0.05)
    parameters.ready = True
    robot.tick(0.05)
    assert robot.availability()['available']
    pending.set_result(SimpleNamespace(success=True, message='enabled'))
    assert not robot.enabled


@pytest.mark.parametrize('response', [
    FakeParameterResponse('not a double'),
    FakeParameterResponse(float('nan')),
    FakeParameterResponse(tcp_frame_id=''),
])
def test_invalid_servo_parameters_report_error_and_recover(response, monkeypatch):
    parameters = FakeParameterClient()
    parameters.get_parameters = Mock(return_value=FakeFuture(response))
    robot, _ = make_robot(parameters)
    assert not robot.availability()['available']
    assert 'invalid parameter response' in robot.availability()['error']['message']
    parameters.get_parameters.return_value = FakeFuture(FakeParameterResponse())
    monkeypatch.setattr(
        'teleoperation_backend.robots.real_robot.time.monotonic',
        lambda: robot._next_teleoperation_parameter_query + 0.01,
    )
    robot.tick(0.05)
    assert robot.availability()['available']


def test_servo_parameter_timeout_retries_and_ignores_late_response(monkeypatch):
    parameters = FakeParameterClient()
    pending = Future()
    pending.set_running_or_notify_cancel()
    parameters.get_parameters = Mock(return_value=pending)
    clock = [100.0]
    monkeypatch.setattr(
        'teleoperation_backend.robots.real_robot.time.monotonic', lambda: clock[0],
    )
    robot, _ = make_robot(parameters)
    clock[0] += 2.1
    robot.tick(0.05)
    assert 'timed out' in robot.availability()['error']['message']
    pending.set_result(FakeParameterResponse(0.9))
    assert not robot.availability()['available']
    parameters.get_parameters.return_value = FakeFuture(FakeParameterResponse(0.25))
    clock[0] += 1.1
    robot.tick(0.05)
    assert robot.snapshot()['teleoperation']['speed_percentage'] == 25.0


def test_deadman_and_mode_publish_to_teleoperation_topics():
    robot, node = make_robot()

    assert robot.command('teleoperation.deadman', {'active': True})['accepted']
    assert node.publishers['/robot/arm/servo/deadman'].messages[-1].data is True
    assert robot.command('teleoperation.set_mode', {'mode': 'joint'})['accepted']
    assert node.publishers['/robot/arm/servo/teleoperation_mode'].messages[-1].data == 2


def test_joint_jog_reorders_and_normalizes_hmi_axes():
    robot, node = make_robot()
    robot.enabled = True
    robot.deadman = True

    result = robot.command('arm.joint_jog', {'velocities': [0.3, -0.2, 0.0, 0.0, 0.0, 0.0]})

    assert result['accepted']
    command = node.publishers['/robot/arm/servo/joint_teleoperation'].messages[-1]
    assert command.joint_names == ROBOT_JOINT_NAMES
    assert list(command.velocities) == [0.0, -1.0, 1.0, 0.0, 0.0, 0.0]


def test_cartesian_jog_maps_frame_and_direction():
    robot, node = make_robot()
    robot.enabled = True
    robot.deadman = True

    result = robot.command('arm.cartesian_jog', {
        'frame_id': 'robot_arm_tool0',
        'twist': {'linear': [0.05, 0.0, -0.2], 'angular': [0.0, 0.1, 0.0]},
    })

    assert result['accepted']
    assert node.publishers['/robot/arm/servo/teleoperation_mode'].messages[-1].data == 0
    command = node.publishers['/robot/arm/servo/cartesian_teleoperation'].messages[-1]
    assert command.header.frame_id == 'robot_arm_tool0'
    assert [command.twist.linear.x, command.twist.linear.y, command.twist.linear.z,
            command.twist.angular.x, command.twist.angular.y, command.twist.angular.z] == [1.0, 0.0, -1.0, 0.0, 1.0, 0.0]


@pytest.mark.parametrize(
    ('mode', 'frame_parameter', 'frame_id', 'mode_id'),
    [
        ('cartesian_tcp', 'ee_frame_id', 'camera_link', 0),
        ('cartesian_base', 'planning_frame_id', 'odom', 1),
    ],
)
def test_reference_frame_update_sets_dynamic_parameter_and_applies_to_jog(
    mode, frame_parameter, frame_id, mode_id,
):
    robot, node = make_robot()
    result = asyncio.run(robot.set_reference_frame({
        'mode': mode, 'frame_id': frame_id,
    }))

    assert result == {
        'accepted': True,
        'result': {'mode': mode, 'frame_id': frame_id},
    }
    requested_parameter = robot._teleoperation_parameter_client.set_requests[-1][0]
    assert requested_parameter.name == frame_parameter
    assert requested_parameter.value == frame_id

    robot.enabled = True
    robot.deadman = True
    jog_result = robot.command('arm.cartesian_jog', {
        'frame_id': frame_id,
        'twist': {'linear': [0.1, 0.0, 0.0], 'angular': [0.0, 0.0, 0.0]},
    })

    assert jog_result['accepted']
    assert node.publishers['/robot/arm/servo/teleoperation_mode'].messages[-1].data == mode_id
    command = node.publishers['/robot/arm/servo/cartesian_teleoperation'].messages[-1]
    assert command.header.frame_id == frame_id


def test_cartesian_jog_uses_frame_defaults_read_from_servo_parameters():
    parameter_client = FakeParameterClient(
        tcp_frame_id='custom_tcp', base_frame_id='world',
    )
    robot, node = make_robot(parameter_client)
    robot.enabled = True
    robot.deadman = True

    tcp_result = robot.command('arm.cartesian_jog', {
        'frame_id': 'custom_tcp',
        'twist': {'linear': [0.1, 0.0, 0.0], 'angular': [0.0, 0.0, 0.0]},
    })
    base_result = robot.command('arm.cartesian_jog', {
        'frame_id': 'world',
        'twist': {'linear': [0.1, 0.0, 0.0], 'angular': [0.0, 0.0, 0.0]},
    })

    assert tcp_result['accepted']
    assert base_result['accepted']
    assert [message.data for message in node.publishers[
        '/robot/arm/servo/teleoperation_mode'
    ].messages] == [0, 1]


def test_reference_frame_update_rejects_while_deadman_is_active():
    robot, _ = make_robot()
    robot.deadman = True

    result = asyncio.run(robot.set_reference_frame({
        'mode': 'cartesian_tcp', 'frame_id': 'camera_link',
    }))

    assert result['accepted'] is False
    assert result['error']['code'] == 'teleoperation_active'
    assert robot._teleoperation_parameter_client.set_requests == []


def test_deadman_cannot_be_enabled_during_reference_frame_update():
    robot, node = make_robot()
    robot._reference_frame_update_pending = True

    result = robot.command('teleoperation.deadman', {'active': True})

    assert result['accepted'] is False
    assert result['error']['code'] == 'reference_frame_update_busy'
    assert node.publishers['/robot/arm/servo/deadman'].messages == []


@pytest.mark.parametrize(
    'payload',
    [
        {'mode': 'joint', 'frame_id': 'camera_link'},
        {'mode': 'cartesian_tcp', 'frame_id': ''},
        {'mode': 'cartesian_base', 'frame_id': '/odom'},
        {'mode': 'cartesian_tcp', 'frame_id': 'bad frame'},
    ],
)
def test_reference_frame_update_rejects_invalid_mode_or_frame(payload):
    robot, _ = make_robot()

    result = asyncio.run(robot.set_reference_frame(payload))

    assert result['accepted'] is False
    assert result['error']['code'] == 'invalid_reference_frame'
    assert robot._teleoperation_parameter_client.set_requests == []


def test_reference_frame_update_reports_parameter_rejection():
    parameter_client = FakeParameterClient()
    parameter_client.set_successful = False
    parameter_client.set_reason = 'frame parameter rejected'
    robot, _ = make_robot(parameter_client)

    result = asyncio.run(robot.set_reference_frame({
        'mode': 'cartesian_tcp', 'frame_id': 'camera_link',
    }))

    assert result['accepted'] is False
    assert result['error']['code'] == 'reference_frame_update_failed'
    assert result['error']['message'] == 'frame parameter rejected'


def test_base_joystick_scales_planar_axes_and_publishes_twist():
    robot, node = make_robot()

    result = robot.command('base.joystick', {
        'twist': {'linear': [0.5, -0.25, 0.0], 'angular': [0.0, 0.0, 0.4]},
    })
    robot.publish_base_velocity()

    assert result['accepted']
    command = node.publishers['/robot/pad_teleop/cmd_vel'].messages[-1]
    assert (command.linear.x, command.linear.y, command.linear.z) == (0.5, -0.25, 0.0)
    assert (command.angular.x, command.angular.y, command.angular.z) == pytest.approx((0.0, 0.0, 0.6))


def test_base_joystick_rejects_out_of_range_axes():
    robot, node = make_robot()

    result = robot.command('base.joystick', {
        'twist': {'linear': [1.1, 0.0, 0.0], 'angular': [0.0, 0.0, 0.0]},
    })

    assert result['accepted'] is False
    assert result['error']['code'] == 'invalid_base_joystick'
    assert node.publishers['/robot/pad_teleop/cmd_vel'].messages == []


def test_base_joystick_watchdog_publishes_zero(monkeypatch):
    robot, node = make_robot()
    robot.command('base.joystick', {
        'twist': {'linear': [1.0, 0.0, 0.0], 'angular': [0.0, 0.0, 0.0]},
    })
    monkeypatch.setattr('teleoperation_backend.robots.real_robot.time.monotonic', lambda: robot._last_base_command + 1.0)

    robot.publish_base_velocity()

    command = node.publishers['/robot/pad_teleop/cmd_vel'].messages[-1]
    assert (command.linear.x, command.linear.y, command.angular.z) == (0.0, 0.0, 0.0)


def test_joint_state_feedback_is_reordered_to_hmi_order():
    robot, node = make_robot()
    expected_names = [
        'robot_arm_shoulder_pan_joint',
        'robot_arm_shoulder_lift_joint',
        'robot_arm_elbow_joint',
        'robot_arm_wrist_1_joint',
        'robot_arm_wrist_2_joint',
        'robot_arm_wrist_3_joint',
    ]
    assert robot.snapshot()['joint_names'] == expected_names
    assert robot.snapshot()['feedback_available'] is False

    sample = type('JointStateSample', (), {})()
    sample.name = list(ROBOT_JOINT_NAMES)
    sample.position = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
    sample.velocity = [10.0, 20.0, 30.0, 40.0, 50.0, 60.0]
    node.subscriptions['/robot/joint_states'](sample)

    snapshot = robot.snapshot()
    assert snapshot['feedback_available'] is True
    assert snapshot['joint_names'] == expected_names
    assert snapshot['positions'] == [3.0, 2.0, 1.0, 4.0, 5.0, 6.0]
    assert snapshot['velocities'] == [30.0, 20.0, 10.0, 40.0, 50.0, 60.0]


def test_only_complete_joint_state_feedback_marks_stream_available():
    node = FakeNode()
    monitor = SensorAvailability(5.0)
    RobotnikTeleoperationRobot(
        node, 0.5, '/joint_states', parameter_client=FakeParameterClient(),
        sensor_availability=monitor,
    )
    callback = node.subscriptions['/joint_states']
    callback(SimpleNamespace(name=['other'], position=[0.1], velocity=[]))
    assert not monitor.snapshot()['joint_states']['available']
    callback(SimpleNamespace(name=ROBOT_JOINT_NAMES, position=[0.1] * 6, velocity=[]))
    assert monitor.snapshot()['joint_states']['available']


def test_real_websocket_telemetry_uses_robot_joint_names(monkeypatch):
    from teleoperation_backend import teleoperation_backend as node_module

    robot, node = make_robot()
    sample = SimpleNamespace(
        name=list(ROBOT_JOINT_NAMES),
        position=[1.0, 2.0, 3.0, 4.0, 5.0, 6.0],
        velocity=[10.0, 20.0, 30.0, 40.0, 50.0, 60.0],
    )
    node.subscriptions['/robot/joint_states'](sample)
    backend = node_module.TeleoperationBackend.__new__(node_module.TeleoperationBackend)
    backend.adapter = WebSocketAdapter(backend, '127.0.0.1', 0)
    backend.robot = robot
    backend.lock = threading.Lock()
    backend.adapter.transport = Mock(publish=AsyncMock())
    backend.get_parameter = lambda _: SimpleNamespace(value=20.0)
    backend.tf_frames = Mock()
    backend.tf_frames.snapshot.return_value = {'frames': []}
    backend._last_tf_frames = {'frames': []}
    backend.real_status = Mock()
    backend.real_status.snapshot.return_value = ({}, [])
    backend.live_point_cloud = Mock()
    backend.live_point_cloud.snapshot.return_value = []
    backend._last_real_robot_status = None
    monkeypatch.setattr(node_module.rclpy, 'ok', Mock(side_effect=[True, False]))
    monkeypatch.setattr(node_module.asyncio, 'sleep', AsyncMock())

    asyncio.run(backend.adapter.publisher_loop())

    message = json.loads(backend.adapter.transport.publish.call_args.args[0])
    assert message['type'] == 'telemetry'
    assert message['payload']['joint_names'] == [
        'robot_arm_shoulder_pan_joint',
        'robot_arm_shoulder_lift_joint',
        'robot_arm_elbow_joint',
        'robot_arm_wrist_1_joint',
        'robot_arm_wrist_2_joint',
        'robot_arm_wrist_3_joint',
    ]
    assert message['payload']['positions'] == [3.0, 2.0, 1.0, 4.0, 5.0, 6.0]
    assert message['payload']['velocities'] == [30.0, 20.0, 10.0, 40.0, 50.0, 60.0]


def test_motion_planning_is_explicitly_unsupported():
    robot, _ = make_robot()

    result = robot.command('arm.plan_to_pose', {'pose': {}})

    assert result['accepted'] is False
    assert result['error']['code'] == 'unsupported_command'


def test_deadman_timeout_publishes_release_and_zero_motion(monkeypatch):
    robot, node = make_robot()
    robot.enabled = True
    robot.deadman = True
    robot._motion_kind = 'joint'
    robot._motion_active = True
    robot.last_deadman = 0.0
    robot.last_motion_command = 0.0
    monkeypatch.setattr('teleoperation_backend.robots.real_robot.time.monotonic', lambda: 1.0)

    robot.tick(0.05)

    assert robot.deadman is False
    assert node.publishers['/robot/arm/servo/deadman'].messages[-1].data is False
    assert list(
        node.publishers['/robot/arm/servo/joint_teleoperation'].messages[-1].velocities
    ) == [0.0] * 6
