import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('teleoperation_mock')
    return LaunchDescription([
        DeclareLaunchArgument(
            'media_config', default_value=os.path.join(share, 'config', 'media.yaml'),
            description='YAML parameters for standalone mock media replay',
        ),
        DeclareLaunchArgument(
            'arm_config', default_value=os.path.join(share, 'config', 'arm.yaml'),
            description='YAML parameters for the standalone mock arm',
        ),
        DeclareLaunchArgument(
            'base_config', default_value=os.path.join(share, 'config', 'base.yaml'),
            description='YAML parameters for the standalone mock base',
        ),
        DeclareLaunchArgument(
            'placeholders_config', default_value=os.path.join(share, 'config', 'placeholders.yaml'),
            description='YAML parameters for optional pose service placeholders',
        ),
        DeclareLaunchArgument(
            'description_config', default_value=os.path.join(share, 'config', 'description.yaml'),
            description='YAML parameters for the standalone mock robot description',
        ),
        DeclareLaunchArgument(
            'teleoperation_node_name', default_value='/robot/robot/arm_teleoperation_node',
            description='Fully qualified mock servo node name, matching the backend setting',
        ),
        Node(
            package='teleoperation_mock',
            executable='media_replay',
            name='mock_media_replay',
            output='screen',
            parameters=[LaunchConfiguration('media_config')],
        ),
        OpaqueFunction(function=launch_arm),
        OpaqueFunction(function=launch_base),
        OpaqueFunction(function=launch_placeholders),
        OpaqueFunction(function=launch_description),
    ])


def launch_arm(context):
    config_path = LaunchConfiguration('arm_config').perform(context)
    with open(config_path, encoding='utf-8') as config_file:
        params = yaml.safe_load(config_file)['/**']['ros__parameters']
    if not all(isinstance(params[key], bool) for key in ('servo.enabled', 'joint_states.enabled')):
        raise ValueError('servo.enabled and joint_states.enabled must be booleans')
    if not params['servo.enabled'] and not params['joint_states.enabled']:
        return []
    if params['servo.enabled']:
        full_name = LaunchConfiguration('teleoperation_node_name').perform(context)
        if not full_name.startswith('/') or full_name.endswith('/'):
            raise ValueError('teleoperation_node_name must be a fully qualified node name')
        namespace, name = full_name.rsplit('/', 1)
        namespace = namespace or '/'
    else:
        namespace, name = '/', 'mock_joint_states'
    return [Node(
        package='teleoperation_mock',
        executable='arm',
        name=name,
        namespace=namespace,
        output='screen',
        parameters=[config_path],
    )]


def launch_base(context):
    config_path = LaunchConfiguration('base_config').perform(context)
    with open(config_path, encoding='utf-8') as config_file:
        params = yaml.safe_load(config_file)['mock_base']['ros__parameters']
    if not all(isinstance(params[key], bool) for key in ('base.enabled', 'base.tf_enabled')):
        raise ValueError('base.enabled and base.tf_enabled must be booleans')
    if not params['base.enabled'] and not params['base.tf_enabled']:
        return []
    return [Node(
        package='teleoperation_mock',
        executable='base',
        name='mock_base',
        output='screen',
        parameters=[config_path],
    )]


def launch_placeholders(context):
    config_path = LaunchConfiguration('placeholders_config').perform(context)
    with open(config_path, encoding='utf-8') as config_file:
        params = yaml.safe_load(config_file)['mock_pose_services']['ros__parameters']
    flags = [params[f'poses.{name}.enabled'] for name in ('save', 'list', 'get', 'remove')]
    if not all(isinstance(flag, bool) for flag in flags):
        raise ValueError('Pose placeholder enabled flags must be booleans')
    if not any(flags):
        return []
    return [Node(
        package='teleoperation_mock',
        executable='placeholders',
        name='mock_pose_services',
        output='screen',
        parameters=[config_path],
    )]


def launch_description(context):
    config_path = LaunchConfiguration('description_config').perform(context)
    with open(config_path, encoding='utf-8') as config_file:
        enabled = yaml.safe_load(config_file)['mock_description']['ros__parameters']['description.enabled']
    if not isinstance(enabled, bool):
        raise ValueError('description.enabled must be a boolean')
    if not enabled:
        return []
    return [Node(
        package='teleoperation_mock',
        executable='description',
        name='mock_description',
        output='screen',
        parameters=[config_path],
    )]
