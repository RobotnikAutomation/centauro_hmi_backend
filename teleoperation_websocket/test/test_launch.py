import importlib.util
from pathlib import Path
from unittest.mock import Mock

from launch import LaunchContext


ROOT = Path(__file__).resolve().parents[2]


def test_websocket_launch_composes_backend_and_separate_config(monkeypatch, tmp_path):
    launch_file = ROOT / 'teleoperation_websocket' / 'launch' / 'websocket.launch.py'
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
    backend_config = str(ROOT / 'teleoperation_hmi_backend' / 'config' / 'backend.yaml')
    websocket_config = str(tmp_path / 'websocket.yaml')
    (tmp_path / 'websocket.yaml').write_text(
        'teleoperation_hmi_backend:\n  ros__parameters:\n'
        '    webrtc.config_package: custom_camera\n'
        '    webrtc.config_file: custom/camera.yaml\n'
    )
    context = LaunchContext()
    context.launch_configurations.update({
        'backend_config': backend_config,
        'websocket_config': websocket_config,
    })

    module.launch_websocket(context)

    backend = node_factory.call_args_list[0].kwargs
    assert backend['package'] == 'teleoperation_websocket'
    assert backend['executable'] == 'hmi_websocket'
    assert backend['parameters'] == [backend_config, websocket_config]
    assert node_factory.call_args_list[1].kwargs['parameters'][0]['config_file'] == str(
        ROOT / 'custom_camera' / 'custom/camera.yaml')
    assert 'robot.type' not in module.backend_actions.call_args.args[1]
