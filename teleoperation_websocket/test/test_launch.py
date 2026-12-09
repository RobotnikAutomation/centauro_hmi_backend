import importlib.util
from pathlib import Path
from unittest.mock import Mock

import pytest
from launch import LaunchContext


ROOT = Path(__file__).resolve().parents[2]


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
        lambda name: str(ROOT / name),
    )
    node_factory = Mock()
    monkeypatch.setattr(module, 'Node', node_factory)
    monkeypatch.setattr(module, 'backend_actions', Mock(return_value=[]))
    backend_config = str(ROOT / 'teleoperation_backend' / 'config' / 'backend.yaml')
    if use_bundled_config:
        websocket_config = str(ROOT / 'teleoperation_websocket' / 'config' / 'websocket.yaml')
        camera_config = ROOT / 'teleoperation_websocket' / 'config' / 'camera_webrtc.yaml'
    else:
        websocket_config = str(tmp_path / 'websocket.yaml')
        (tmp_path / 'websocket.yaml').write_text(
            'teleoperation_backend:\n  ros__parameters:\n'
            '    webrtc.config_package: custom_camera\n'
            '    webrtc.config_file: custom/camera.yaml\n'
        )
        camera_config = ROOT / 'custom_camera' / 'custom/camera.yaml'
    context = LaunchContext()
    context.launch_configurations.update({
        'backend_config': backend_config,
        'websocket_config': websocket_config,
    })

    module.launch_websocket(context)

    backend = node_factory.call_args_list[0].kwargs
    assert backend['package'] == 'teleoperation_websocket'
    assert backend['executable'] == 'teleoperation_websocket'
    assert backend['name'] == 'teleoperation_backend'
    assert backend['parameters'] == [backend_config, websocket_config]
    assert node_factory.call_args_list[1].kwargs['parameters'][0]['config_file'] == str(camera_config)
    assert 'robot.type' not in module.backend_actions.call_args.args[1]
