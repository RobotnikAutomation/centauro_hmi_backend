import pytest
import rclpy
from manipulation_msgs.srv import GetListOfPoses, GetPose, RemovePose, SavePose

from teleoperation_mock import placeholders


@pytest.mark.parametrize(('option', 'service_type', 'method'), [
    ('save', SavePose, '_save'),
    ('list', GetListOfPoses, '_list'),
    ('get', GetPose, '_get'),
    ('remove', RemovePose, '_remove'),
])
def test_pose_placeholders_use_configured_real_service_types(option, service_type, method):
    name = f'/test/mock_pose/{option}'
    rclpy.init(args=[
        '--ros-args', '-p', f'poses.{option}.enabled:=true',
        '-p', f'poses.{option}.service:={name}',
    ])
    node = None
    try:
        node = placeholders.MockPoseServices()
        assert [(service.srv_name, service.srv_type) for service in node._pose_services] == [
            (name, service_type),
        ]
        result = getattr(node, method)(service_type.Request(), service_type.Response())
        assert not result.success
        if option != 'save':
            assert 'not implemented' in result.message
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


def test_pose_placeholders_disabled_by_default():
    rclpy.init()
    node = None
    try:
        node = placeholders.MockPoseServices()
        assert node._pose_services == []
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


@pytest.mark.parametrize('name', [
    'plan_to_pose', 'plan_to_joint_configuration', 'execute_trajectory',
    'execute_pending_trajectory', 'cancel_operation', 'execute_pose', 'set_home',
])
def test_unwired_mock_only_callbacks_fail_explicitly(name):
    with pytest.raises(NotImplementedError, match='not implemented'):
        getattr(placeholders, name)(None)
