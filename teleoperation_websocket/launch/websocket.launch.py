import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from teleoperation_hmi_backend.launch_support import backend_actions


def launch_websocket(context):
    backend_config = LaunchConfiguration('backend_config').perform(context)
    websocket_config = LaunchConfiguration('websocket_config').perform(context)
    with open(backend_config, encoding='utf-8') as config_file:
        parameters = yaml.safe_load(config_file)['teleoperation_hmi_backend']['ros__parameters']
    with open(websocket_config, encoding='utf-8') as config_file:
        websocket_parameters = yaml.safe_load(config_file)['teleoperation_hmi_backend']['ros__parameters']
    camera_config = os.path.join(
        get_package_share_directory(websocket_parameters['webrtc.config_package']),
        websocket_parameters['webrtc.config_file'],
    )
    backend = Node(
        package='teleoperation_websocket',
        executable='hmi_websocket',
        name='teleoperation_hmi_backend',
        output='screen',
        parameters=[backend_config, websocket_config],
    )
    webrtc = Node(
        package='centauro_packages_kairos',
        executable='webrtc_video_stream_node.py',
        name='webrtc_video_stream_node',
        output='screen',
        parameters=[{
            'config_file': camera_config,
            'host': '127.0.0.1',
            'port': 8081,
            'enable_audio': False,
            'video_codec': 'VP8',
        }],
    )
    return [webrtc, *backend_actions(backend, parameters)]


def generate_launch_description():
    backend_share = get_package_share_directory('teleoperation_hmi_backend')
    websocket_share = get_package_share_directory('teleoperation_websocket')
    return LaunchDescription([
        DeclareLaunchArgument(
            'backend_config', default_value=os.path.join(backend_share, 'config', 'backend.yaml'),
        ),
        DeclareLaunchArgument(
            'websocket_config', default_value=os.path.join(
                websocket_share, 'config', 'websocket.yaml'),
        ),
        OpaqueFunction(function=launch_websocket),
    ])
