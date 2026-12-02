"""Shared ROS support nodes for backend compositions."""

import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node


def backend_actions(backend_node, parameters):
    ik_config = os.path.join(
        get_package_share_directory(parameters['ik.config_package']),
        parameters['ik.config_file'],
    )
    ik_node = Node(
        package='cartesian_kinematics_for_hmi_teleoperation',
        executable='ik_action_server',
        name='cartesian_ik_action_server',
        namespace=parameters.get('ik.namespace', 'robot'),
        output='screen',
        parameters=[ik_config, {
            'target_frame': parameters.get('ik.target_frame', 'hmi_tcp_target'),
            'tcp_frame': parameters.get('ik.tcp_frame', 'robot_arm_tool0'),
            'joint_states_topic': parameters.get('robot.joint_states_topic', '/robot/joint_states'),
        }],
    )
    tf_node = Node(
        package='hmi_tfs_manager',
        executable='tf_action_server',
        output='screen',
        remappings=[('observe_transform', parameters.get('tf.action_name', '/observe_transform'))],
    )
    waiter = Node(
        package='teleoperation_hmi_backend',
        executable='wait_for_teleoperation',
        name='wait_for_teleoperation_node',
        output='screen',
        parameters=[{
            'robot.teleoperation_node_name': parameters.get(
                'robot.teleoperation_node_name', '/robot/arm_teleoperation_node'),
        }],
    )

    def start_after_waiter(event, context):
        if event.returncode == 0:
            return [backend_node]
        return [Shutdown(reason='Teleoperation is unavailable; backend was not started')]

    return [
        RegisterEventHandler(OnProcessExit(target_action=waiter, on_exit=start_after_waiter)),
        waiter,
        ik_node,
        tf_node,
    ]
