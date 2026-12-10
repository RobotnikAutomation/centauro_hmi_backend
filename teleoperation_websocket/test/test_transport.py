import asyncio
import errno
import json
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest
import websockets

from teleoperation_websocket.adapter import WebSocketAdapter
from teleoperation_websocket.transport import WebSocketTransport


def test_adapter_uses_node_parameter_overrides():
    parameters = {
        'websocket_host': '0.0.0.0',
        'websocket_port': 9000,
        'websocket_ping_timeout_sec': 45.0,
        'joint_limits.slowdown_threshold_deg': 12.0,
        'joint_limits.slowdown_speed_percentage': 0.35,
        'joint_limits.stop_threshold_deg': 4.0,
    }
    node = Mock()
    node.get_parameter.side_effect = lambda name: SimpleNamespace(value=parameters[name])

    adapter = WebSocketAdapter.from_node(node)

    assert adapter.transport.host == '0.0.0.0'
    assert adapter.transport.port == 9000
    assert adapter.transport.ping_timeout_sec == 45.0
    assert adapter.joint_limit_thresholds == {
        'slowdown': {'threshold_deg': 12.0, 'speed_percentage': 0.35},
        'stop': {'threshold_deg': 4.0},
    }
    assert [call.args[0] for call in node.declare_parameter.call_args_list] == list(parameters)


def test_joint_limit_settings_load_from_bundled_ros_yaml():
    from rclpy.context import Context
    from rclpy.node import Node

    config = Path(__file__).resolve().parents[1] / 'config' / 'websocket.yaml'
    with Context() as context:
        node = Node(
            'teleoperation_backend', context=context,
            cli_args=['--ros-args', '--params-file', str(config)],
            enable_rosout=False, start_parameter_services=False,
        )
        try:
            adapter = WebSocketAdapter.from_node(node)
            assert adapter.joint_limit_thresholds == {
                'slowdown': {'threshold_deg': 10.0, 'speed_percentage': 0.2},
                'stop': {'threshold_deg': 3.0},
            }
        finally:
            node.destroy_node()


@pytest.mark.parametrize('overrides, expected', [
    ({}, {
        'slowdown': {'threshold_deg': 10.0, 'speed_percentage': 0.2},
        'stop': {'threshold_deg': 3.0},
    }),
    ({
        'slowdown_threshold_deg': 15.0, 'slowdown_speed_percentage': 0.4,
        'stop_threshold_deg': 2.0,
    }, {
        'slowdown': {'threshold_deg': 15.0, 'speed_percentage': 0.4},
        'stop': {'threshold_deg': 2.0},
    }),
])
def test_joint_limit_settings_on_connection_and_query(overrides, expected):
    backend = Mock()
    backend.initial_messages.return_value = [('status', {'ready': True})]
    backend.execute_command = AsyncMock()
    adapter = WebSocketAdapter(backend, '127.0.0.1', 0, **overrides)
    adapter.transport.send_to_client = AsyncMock()
    client = Mock()

    async def check():
        await adapter.connected(client)
        initial = [
            json.loads(call.args[1])
            for call in adapter.transport.send_to_client.await_args_list
        ]
        assert initial[0]['type'] == 'status'
        assert initial[1]['type'] == 'joint_limit_thresholds'
        assert initial[1]['payload'] == expected
        for kind in ('slowdown', 'stop'):
            name = f'joint_limits.{kind}.get'
            await adapter.command(client, json.dumps({
                'request_id': kind, 'payload': {'name': name},
            }))
            response = json.loads(adapter.transport.send_to_client.await_args.args[1])
            assert response['type'] == 'ack'
            assert response['request_id'] == kind
            assert response['payload'] == {
                'name': name, 'accepted': True, 'result': expected[kind],
            }
        backend.execute_command.assert_not_awaited()
        assert backend.inbound_stats.record.call_count == 2
        backend.publish_event.assert_not_called()

    asyncio.run(check())


@pytest.mark.parametrize('overrides', [
    {'slowdown_threshold_deg': float('nan')},
    {'slowdown_threshold_deg': float('inf')},
    {'stop_threshold_deg': -1.0},
    {'stop_threshold_deg': 10.0},
    {'stop_threshold_deg': 11.0},
    {'stop_threshold_deg': float('nan')},
    {'slowdown_speed_percentage': 0.0},
    {'slowdown_speed_percentage': -0.2},
    {'slowdown_speed_percentage': 20.0},
    {'slowdown_speed_percentage': float('nan')},
    {'slowdown_speed_percentage': float('inf')},
])
def test_invalid_joint_limit_settings_fail_before_opening_transport(overrides):
    with pytest.raises(ValueError, match='joint_limits'):
        WebSocketAdapter(Mock(), '127.0.0.1', 0, **overrides)


def test_adapter_publishes_event_envelope_without_changing_it():
    adapter = WebSocketAdapter(Mock(), '127.0.0.1', 0)
    adapter.transport.publish = AsyncMock()
    event = {'type': 'status', 'timestamp': 1.0, 'request_id': 'req', 'payload': {'ok': True}}

    asyncio.run(adapter.publish_event(event))

    assert json.loads(adapter.transport.publish.call_args.args[0]) == event


def test_adapter_registers_and_removes_event_listener():
    backend = Mock()
    backend.mock_point_cloud = None
    adapter = WebSocketAdapter(backend, '127.0.0.1', 0)
    adapter.transport.start = AsyncMock()
    adapter.transport.stop = AsyncMock()

    async def check():
        await adapter.start()
        backend.add_event_listener.assert_called_once_with(adapter.forward_event)
        await adapter.stop()
        backend.remove_event_listener.assert_called_once_with(adapter.forward_event)
        adapter.transport.stop.assert_awaited_once()

    asyncio.run(check())


def test_transport_accepts_client_and_forwards_messages():
    received = []

    async def on_message(websocket, raw):
        received.append(raw)

    async def run():
        transport = WebSocketTransport('127.0.0.1', 0, on_message)
        try:
            await transport.start()
        except OSError as exc:
            if exc.errno == errno.EPERM or 'could not bind on any address' in str(exc):
                pytest.skip('el entorno no permite abrir sockets locales')
            raise
        port = transport._server.sockets[0].getsockname()[1]
        try:
            async with websockets.connect(f'ws://127.0.0.1:{port}') as client:
                await client.send('{"hello":"world"}')
                await asyncio.wait_for(_wait_for_value(received), 1.0)
                assert len(transport.clients) == 1
        finally:
            await transport.stop()

    asyncio.run(run())


async def _wait_for_value(values):
    while not values:
        await asyncio.sleep(0.01)
