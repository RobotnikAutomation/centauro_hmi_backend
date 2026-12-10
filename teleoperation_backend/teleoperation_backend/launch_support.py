"""Shared ROS support nodes for backend compositions."""

import os

from ament_index_python.packages import get_package_share_directory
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
    return [backend_node, ik_node, tf_node]
