import importlib.util
from pathlib import Path
from unittest.mock import Mock

import pytest
from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction


ROOT = Path(__file__).resolve().parents[2]


def test_support_nodes_start_backend_without_waiting_for_arm_providers(monkeypatch):
    from teleoperation_backend import launch_support

    factory = Mock()
    monkeypatch.setattr(launch_support, 'Node', factory)
    monkeypatch.setattr(launch_support, 'get_package_share_directory', lambda _: '/tmp/ik')
    backend = object()

    actions = launch_support.backend_actions(backend, {
        'ik.config_package': 'ik', 'ik.config_file': 'config.yaml',
    })

    assert actions[0] is backend
    assert len(actions) == 3
    assert [call.kwargs['executable'] for call in factory.call_args_list] == [
        'ik_action_server', 'tf_action_server',
    ]


def test_backend_launch_uses_renamed_node_and_config(monkeypatch):
    launch_file = ROOT / 'teleoperation_backend' / 'launch' / 'teleoperation_backend.launch.py'
    spec = importlib.util.spec_from_file_location('backend_launch', launch_file)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    node_factory = Mock()
    backend_actions = Mock(return_value=[])
    monkeypatch.setattr(module, 'Node', node_factory)
    monkeypatch.setattr(module, 'backend_actions', backend_actions)
    config = str(ROOT / 'teleoperation_backend' / 'config' / 'backend.yaml')
    context = LaunchContext()
    context.launch_configurations['config_file'] = config

    module.launch_backend(context)

    assert node_factory.call_args.kwargs['package'] == 'teleoperation_backend'
    assert node_factory.call_args.kwargs['executable'] == 'teleoperation_backend'
    assert node_factory.call_args.kwargs['name'] == 'teleoperation_backend'
    assert backend_actions.call_args.args[1]['robot_model.package'] == 'teleoperation_backend'


@pytest.mark.parametrize('use_bundled_config', [False, True])
def test_websocket_launch_composes_backend_and_separate_config(monkeypatch, tmp_path, use_bundled_config):
    launch_file = ROOT / 'teleoperation_websocket' / 'launch' / 'teleoperation_websocket.launch.py'
    spec = importlib.util.spec_from_file_location('websocket_launch', launch_file)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(
        module, 'get_package_share_directory',
        lambda name: (
            get_package_share_directory(name)
            if name == 'centauro_kairos_bringup' else str(ROOT / name)
        ),
    )
    node_factory = Mock()
    monkeypatch.setattr(module, 'Node', node_factory)
    monkeypatch.setattr(module, 'backend_actions', Mock(return_value=[]))
    backend_config = str(ROOT / 'teleoperation_backend' / 'config' / 'backend.yaml')
    camera_config = (
        Path(get_package_share_directory('centauro_kairos_bringup'))
        / 'config' / 'devices' / 'sensors' / 'webrtc' / 'example.yaml'
    )
    assert camera_config.is_file()
    if use_bundled_config:
        websocket_config = str(ROOT / 'teleoperation_websocket' / 'config' / 'websocket.yaml')
    else:
        websocket_config = str(tmp_path / 'websocket.yaml')
        (tmp_path / 'websocket.yaml').write_text(
            'teleoperation_backend:\n  ros__parameters:\n'
            '    webrtc.config_package: custom_camera\n'
            '    webrtc.config_file: custom/camera.yaml\n'
        )
    context = LaunchContext()
    context.launch_configurations.update({
        'backend_config': backend_config,
        'websocket_config': websocket_config,
    })

    actions = module.launch_websocket(context)

    backend = node_factory.call_args_list[0].kwargs
    assert backend['package'] == 'teleoperation_websocket'
    assert backend['executable'] == 'teleoperation_websocket'
    assert backend['name'] == 'teleoperation_backend'
    assert backend['parameters'] == [backend_config, websocket_config]
    assert node_factory.call_count == 1
    include, = [
        action for action in actions[0].get_sub_entities()
        if isinstance(action, IncludeLaunchDescription)
    ]
    webrtc_node_factory = Mock()
    with monkeypatch.context() as include_patches:
        include_patches.setattr('launch_ros.actions.Node', webrtc_node_factory)
        description = include.launch_description_source.get_launch_description(context)
    assert include.launch_description_source.location == str(
        Path(get_package_share_directory('centauro_kairos_bringup'))
        / 'launch' / 'devices' / 'sensors' / 'camera'
        / 'webrtc_video_stream.launch.py'
    )
    assert dict(include.launch_arguments) == {
        'config_file': str(camera_config),
        'host': '127.0.0.1',
        'port': '8081',
        'enable_audio': 'false',
        'video_codec': 'VP8',
    }
    declared_arguments = {
        action.name for action in description.entities if isinstance(action, DeclareLaunchArgument)
    }
    assert dict(include.launch_arguments).keys() <= declared_arguments
    for action in include.execute(context)[:-1]:
        action.execute(context)
    for action in description.entities:
        if isinstance(action, (DeclareLaunchArgument, OpaqueFunction)):
            action.execute(context)
    webrtc = webrtc_node_factory.call_args.kwargs
    assert webrtc['package'] == 'webrtc_video_stream'
    assert webrtc['parameters'] == [{
        'config_file': str(camera_config),
        'host': '127.0.0.1',
        'port': 8081,
        'enable_audio': False,
        'video_codec': 'VP8',
    }]
    assert 'robot.type' not in module.backend_actions.call_args.args[1]
