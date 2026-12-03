import asyncio
import json
from unittest.mock import AsyncMock

import pytest

from centauro_hmi_ws_examples import protocol_smoke_test
from centauro_hmi_ws_examples.common.client import receive_until, trajectory_deadman


@pytest.mark.parametrize('event_first', [False, True])
def test_list_poses_accepts_service_event_before_or_after_ack(monkeypatch, event_first):
    monkeypatch.setattr(protocol_smoke_test, 'send_command', AsyncMock(return_value='request'))
    ack = {
        'type': 'ack', 'request_id': 'request',
        'payload': {'accepted': True, 'result': {'list_id': 'list'}},
    }
    event = {
        'type': 'poses_list',
        'payload': {'request_id': 'request', 'list_id': 'list', 'success': True, 'names': ['home']},
    }
    messages = [event, ack] if event_first else [ack, event]
    socket = AsyncMock()
    socket.recv.side_effect = [json.dumps(message) for message in messages]
    assert asyncio.run(protocol_smoke_test.list_poses(socket, 1.0)) == ['home']


def test_list_poses_reports_service_failure(monkeypatch):
    monkeypatch.setattr(protocol_smoke_test, 'send_command', AsyncMock(return_value='request'))
    socket = AsyncMock()
    socket.recv.side_effect = [
        json.dumps({
            'type': 'ack', 'request_id': 'request',
            'payload': {'accepted': True, 'result': {'list_id': 'list'}},
        }),
        json.dumps({
            'type': 'poses_list',
            'payload': {
                'request_id': 'request', 'list_id': 'list', 'success': False,
                'error': {'message': 'service failed'},
            },
        }),
    ]
    with pytest.raises(RuntimeError, match='service failed'):
        asyncio.run(protocol_smoke_test.list_poses(socket, 1.0))


def test_control_event_before_ack_is_available_to_next_wait():
    socket = AsyncMock()
    preview = {'type': 'planned_trajectory', 'payload': {'trajectory_id': 'plan'}}
    ack = {'type': 'ack', 'request_id': 'request', 'payload': {'accepted': True}}
    socket.recv.side_effect = [json.dumps(preview), json.dumps(ack)]

    async def receive():
        assert await receive_until(socket, lambda msg: msg['type'] == 'ack', 1.0) == ack
        assert await receive_until(socket, lambda msg: msg['type'] == 'planned_trajectory', 1.0) == preview

    asyncio.run(receive())
    assert socket.recv.await_count == 2


def test_trajectory_deadman_sends_periodically_and_releases_on_exit():
    socket = AsyncMock()

    async def supervise():
        async with trajectory_deadman(socket):
            assert json.loads(socket.send.call_args.args[0])['payload'] == {
                'name': 'arm.trajectory_deadman', 'active': True}
            await asyncio.sleep(0.22)

    asyncio.run(supervise())
    payloads = [json.loads(call.args[0])['payload'] for call in socket.send.call_args_list]
    assert len(payloads) >= 4
    assert all(payload['active'] for payload in payloads[:-1])
    assert payloads[-1] == {'name': 'arm.trajectory_deadman', 'active': False}


def test_trajectory_deadman_releases_when_workflow_fails():
    socket = AsyncMock()

    async def supervise():
        async with trajectory_deadman(socket):
            raise ValueError('workflow failed')

    with pytest.raises(ValueError, match='workflow failed'):
        asyncio.run(supervise())
    assert json.loads(socket.send.call_args.args[0])['payload']['active'] is False


def test_trajectory_deadman_sender_failure_interrupts_workflow():
    socket = AsyncMock()
    socket.send.side_effect = [None, OSError('socket lost')]

    async def supervise():
        async with trajectory_deadman(socket):
            await asyncio.sleep(5)

    with pytest.raises(RuntimeError, match='Trajectory heartbeat failed: socket lost'):
        asyncio.run(supervise())
