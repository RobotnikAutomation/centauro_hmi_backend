"""Explicit placeholders for mock functionality not implemented yet."""

import rclpy
from manipulation_msgs.srv import GetListOfPoses, GetPose, RemovePose, SavePose
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.validate_full_topic_name import validate_full_topic_name


class MockPoseServices(Node):
    """Provide optional, explicitly unsuccessful pose service placeholders."""

    def __init__(self):
        super().__init__('mock_pose_services')
        services = (
            ('save', SavePose, '/robot/arm/database_pose_manager/save_arm_pose', self._save),
            ('list', GetListOfPoses, '/robot/pose_saver/list_poses_names', self._list),
            ('get', GetPose, '/robot/pose_saver/get_pose', self._get),
            ('remove', RemovePose, '/robot/pose_saver/remove_pose', self._remove),
        )
        enabled = []
        for name, service_type, default, callback in services:
            self.declare_parameter(f'poses.{name}.enabled', False, ParameterDescriptor(read_only=True))
            self.declare_parameter(f'poses.{name}.service', default, ParameterDescriptor(read_only=True))
            if self.get_parameter(f'poses.{name}.enabled').value:
                service_name = self.get_parameter(f'poses.{name}.service').value
                validate_full_topic_name(service_name, is_service=True)
                enabled.append((service_name, service_type, callback))
        if len({name for name, _, _ in enabled}) != len(enabled):
            raise ValueError('Enabled pose services must use distinct names')
        self._pose_services = [
            self.create_service(service_type, name, callback)
            for name, service_type, callback in enabled
        ]

    def _save(self, request, response):
        self.get_logger().warning('Mock pose saving is not implemented')
        response.success = 0
        return response

    def _list(self, request, response):
        self.get_logger().warning('Mock pose listing is not implemented')
        response.success = False
        response.message = 'Mock pose listing is not implemented'
        return response

    def _get(self, request, response):
        self.get_logger().warning('Mock pose retrieval is not implemented')
        response.success = False
        response.message = 'Mock pose retrieval is not implemented'
        return response

    def _remove(self, request, response):
        self.get_logger().warning('Mock pose removal is not implemented')
        response.success = False
        response.message = 'Mock pose removal is not implemented'
        return response


def plan_to_pose(request):
    raise NotImplementedError('Mock pose planning is not implemented')


def plan_to_joint_configuration(request):
    raise NotImplementedError('Mock joint planning is not implemented')


def execute_trajectory(request):
    raise NotImplementedError('Mock trajectory execution is not implemented')


def execute_pending_trajectory(request):
    raise NotImplementedError('Mock pending trajectory execution is not implemented')


def cancel_operation(request):
    raise NotImplementedError('Mock operation cancellation is not implemented')


def execute_pose(request):
    raise NotImplementedError('Mock pose execution is not implemented')


def set_home(request):
    raise NotImplementedError('Mock home setting is not implemented')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MockPoseServices()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
