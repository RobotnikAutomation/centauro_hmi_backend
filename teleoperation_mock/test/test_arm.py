import importlib.util
from pathlib import Path
from unittest.mock import Mock

from control_msgs.msg import JointJog
from launch import LaunchContext
import pytest
from rclpy.parameter import Parameter
from std_msgs.msg import Bool, Float32
from std_srvs.srv import Trigger
import yaml

from teleoperation_mock.arm import JOINT_NAMES, MockArm


def make_arm():
    arm = MockArm.__new__(MockArm)
    arm._enabled = False
    arm._deadman = False
    arm._freedrive = False
    arm._speed = 0.1
    arm._joint_velocity_min = 0.1
    arm._joint_velocity_max = 2.0
    arm._timeout = 0.5
    arm._positions = [0.0] * 6
    arm._velocities = [0.0] * 6
    arm._last_tick = 100.0
    arm._last_deadman = 100.0
    arm._last_freedrive = 100.0
    arm._last_motion = 100.0
    arm._joint_publisher = None
    return arm


def test_joint_jog_interlocks_order_and_watchdog(monkeypatch):
    now = [100.0]
    monkeypatch.setattr('teleoperation_mock.arm.time.monotonic', lambda: now[0])
    arm = make_arm()
    jog = JointJog(
        joint_names=list(reversed(JOINT_NAMES)), velocities=[1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    )
    arm._on_joint_jog(jog)
    assert arm._velocities == [0.0] * 6

    assert arm._enable(Trigger.Request(), Trigger.Response()).success
    arm._on_deadman(Bool(data=True))
    arm._on_joint_jog(jog)
    now[0] += 0.1
    arm._tick()
    assert arm._positions[-1] == pytest.approx(0.029)
    assert arm._positions[:-1] == [0.0] * 5

    now[0] += 0.6
    arm._tick()
    assert not arm._deadman
    assert arm._velocities == [0.0] * 6
    assert arm._positions[-1] == pytest.approx(0.029)


def test_freedrive_and_disable_stop_motion():
    arm = make_arm()
    arm._enable(Trigger.Request(), Trigger.Response())
    arm._on_deadman(Bool(data=True))
    arm._on_joint_jog(JointJog(joint_names=JOINT_NAMES, velocities=[1.0] * 6))
    arm._on_freedrive(Bool(data=True))
    assert arm._velocities == [0.0] * 6
    arm._on_joint_jog(JointJog(joint_names=JOINT_NAMES, velocities=[1.0] * 6))
    assert arm._velocities == [0.0] * 6
    assert arm._disable(Trigger.Request(), Trigger.Response()).success
    assert not arm._enabled and not arm._deadman and not arm._freedrive


def test_speed_and_reference_frame_updates():
    arm = make_arm()
    arm._enable(Trigger.Request(), Trigger.Response())
    arm._on_speed(Float32(data=0.25))
    assert arm._speed == pytest.approx(0.35)
    frame = Parameter('ee_frame_id', value='camera_link')
    assert arm._validate_parameter_changes([frame]).successful
    assert not arm._validate_parameter_changes([
        Parameter('ee_frame_id', value='/invalid'),
    ]).successful
    arm._on_deadman(Bool(data=True))
    assert not arm._validate_parameter_changes([frame]).successful


@pytest.mark.parametrize(('servo', 'feedback', 'name'), [
    (False, False, None),
    (False, True, 'mock_joint_states'),
    (True, False, 'arm_teleoperation_node'),
    (True, True, 'arm_teleoperation_node'),
])
def test_arm_launch_respects_independent_flags(tmp_path, servo, feedback, name):
    path = Path(__file__).parents[1] / 'launch' / 'mock.launch.py'
    spec = importlib.util.spec_from_file_location('mock_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    config = tmp_path / 'arm.yaml'
    config.write_text(yaml.safe_dump({'mock_arm': {'ros__parameters': {
        'servo.enabled': servo, 'joint_states.enabled': feedback,
    }}}))
    context = LaunchContext()
    context.launch_configurations.update({
        'config': str(config),
        'teleoperation_node_name': '/robot/robot/arm_teleoperation_node',
    })
    node_factory = Mock()
    module.Node = node_factory
    module.launch_arm(context)

    assert node_factory.call_count == (0 if name is None else 1)
    if name is not None:
        assert node_factory.call_args.kwargs['name'] == name


def test_visualization_launch_uses_selected_urdf_and_rviz_config(tmp_path):
    path = Path(__file__).parents[1] / 'launch' / 'mock_visualization.launch.py'
    spec = importlib.util.spec_from_file_location('mock_visualization_launch', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    urdf = tmp_path / 'custom.urdf'
    urdf.write_text('<robot name="custom"/>')
    context = LaunchContext()
    context.launch_configurations.update({
        'urdf_file': str(urdf),
        'rviz_config': '/custom/view.rviz',
    })
    node_factory = Mock()
    module.Node = node_factory
    module.launch_visualization(context)

    assert node_factory.call_args_list[0].kwargs['parameters'] == [
        {'robot_description': '<robot name="custom"/>'},
    ]
    assert node_factory.call_args_list[1].kwargs['arguments'][1].perform(context) == '/custom/view.rviz'
