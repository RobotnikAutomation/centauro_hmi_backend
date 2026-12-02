import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from teleoperation_hmi_backend.launch_support import backend_actions


def launch_backend(context):
    config_path = LaunchConfiguration('config_file').perform(context)
    with open(config_path, encoding='utf-8') as config_file:
        parameters = yaml.safe_load(config_file)['teleoperation_hmi_backend']['ros__parameters']
    backend = Node(
        package='teleoperation_hmi_backend',
        executable='hmi_backend',
        name='teleoperation_hmi_backend',
        output='screen',
        parameters=[config_path],
    )
    return backend_actions(backend, parameters)


def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('teleoperation_hmi_backend'), 'config', 'backend.yaml',
    )
    return LaunchDescription([
        DeclareLaunchArgument('config_file', default_value=config),
        OpaqueFunction(function=launch_backend),
    ])
