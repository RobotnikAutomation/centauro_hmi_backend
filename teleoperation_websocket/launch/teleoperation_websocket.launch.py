import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from teleoperation_backend.launch_support import backend_actions


def launch_websocket(context):
    backend_config = LaunchConfiguration('backend_config').perform(context)
    websocket_config = LaunchConfiguration('websocket_config').perform(context)
    with open(backend_config, encoding='utf-8') as config_file:
        parameters = yaml.safe_load(config_file)['teleoperation_backend']['ros__parameters']
    bringup_share = get_package_share_directory('centauro_kairos_bringup')
    camera_config = os.path.join(
        bringup_share, 'config', 'devices', 'sensors', 'webrtc', 'example.yaml',
    )
    backend = Node(
        package='teleoperation_websocket',
        executable='teleoperation_websocket',
        name='teleoperation_backend',
        output='screen',
        parameters=[backend_config, websocket_config],
    )
    webrtc = GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            bringup_share,
            'launch', 'devices', 'sensors', 'camera', 'webrtc_video_stream.launch.py',
        )),
        launch_arguments={
            'config_file': camera_config,
            'host': '127.0.0.1',
            'port': '8081',
            'enable_audio': 'false',
            'video_codec': 'VP8',
        }.items(),
    )], scoped=True)
    return [webrtc, *backend_actions(backend, parameters)]


def generate_launch_description():
    backend_share = get_package_share_directory('teleoperation_backend')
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
