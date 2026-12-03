import asyncio
import errno
import json
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest
import websockets

from teleoperation_websocket.frontend import WebSocketFrontend
from teleoperation_websocket.transport import WebSocketTransport


def test_frontend_uses_node_parameter_overrides():
    parameters = {
        'websocket_host': '0.0.0.0',
        'websocket_port': 9000,
        'websocket_ping_timeout_sec': 45.0,
        'webrtc.config_package': '',
        'webrtc.config_file': '',
    }
    node = Mock()
    node.get_parameter.side_effect = lambda name: SimpleNamespace(value=parameters[name])

    frontend = WebSocketFrontend.from_node(node)

    assert frontend.transport.host == '0.0.0.0'
    assert frontend.transport.port == 9000
    assert frontend.transport.ping_timeout_sec == 45.0
    assert [call.args[0] for call in node.declare_parameter.call_args_list] == list(parameters)


def test_frontend_publishes_event_envelope_without_changing_it():
    frontend = WebSocketFrontend(Mock(), '127.0.0.1', 0)
    frontend.transport.publish = AsyncMock()
    event = {'type': 'status', 'timestamp': 1.0, 'request_id': 'req', 'payload': {'ok': True}}

    asyncio.run(frontend.publish_event(event))

    assert json.loads(frontend.transport.publish.call_args.args[0]) == event


def test_frontend_registers_and_removes_event_listener():
    backend = Mock()
    backend.mock_point_cloud = None
    frontend = WebSocketFrontend(backend, '127.0.0.1', 0)
    frontend.transport.start = AsyncMock()
    frontend.transport.stop = AsyncMock()

    async def check():
        await frontend.start()
        backend.add_event_listener.assert_called_once_with(frontend.forward_event)
        await frontend.stop()
        backend.remove_event_listener.assert_called_once_with(frontend.forward_event)
        frontend.transport.stop.assert_awaited_once()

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
