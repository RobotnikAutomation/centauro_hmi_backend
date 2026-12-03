import asyncio
import json
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock

import pytest

from teleoperation_websocket.command import handle_command


def test_response_precedes_immediate_events():
    client = object()
    actions = []
    outcome = SimpleNamespace(
        result={'accepted': True, 'result': {'id': 'plan'}},
        model_chunks=None,
        events=[('operation_status', {'status': 'cancelled'})],
    )
    execute = AsyncMock(return_value=outcome)
    stats = Mock()

    async def send(recipient, raw):
        actions.append(('response', recipient, json.loads(raw)))

    transport = SimpleNamespace(send_to_client=send)
    raw = json.dumps({
        'request_id': 'req-1',
        'payload': {'name': 'arm.plan_to_pose', 'operation_id': 'plan'},
    })
    asyncio.run(handle_command(
        client, raw, 'websocket', execute, transport, stats,
        lambda kind, payload: actions.append(('event', kind, payload)),
    ))

    execute.assert_awaited_once_with(
        'arm.plan_to_pose', {'name': 'arm.plan_to_pose', 'operation_id': 'plan'},
        'req-1', client,
    )
    assert actions[0][0:2] == ('response', client)
    assert actions[0][2]['payload'] == {
        'name': 'arm.plan_to_pose', 'accepted': True,
        'operation_id': 'plan', 'result': {'id': 'plan'},
    }
    assert actions[1] == ('event', 'operation_status', {'status': 'cancelled'})


def test_periodic_rejection_sends_error_and_records_failure():
    client = object()
    transport = SimpleNamespace(send_to_client=AsyncMock())
    stats = Mock()
    execute = AsyncMock(return_value=SimpleNamespace(
        result={'accepted': False, 'error': {'code': 'invalid_joint_jog'}},
        model_chunks=None, events=[],
    ))
    raw = '{"payload":{"name":"arm.joint_jog"}}'

    asyncio.run(handle_command(client, raw, 'websocket', execute, transport, stats, Mock()))

    response = json.loads(transport.send_to_client.await_args.args[1])
    assert response['type'] == 'error'
    assert response['payload']['code'] == 'invalid_joint_jog'
    stats.record.assert_called_once_with(
        'websocket', 'arm.joint_jog', raw, {'name': 'arm.joint_jog'}, True,
    )


def test_invalid_json_does_not_dispatch():
    client = object()
    transport = SimpleNamespace(send_to_client=AsyncMock())
    execute = AsyncMock()
    stats = Mock()

    asyncio.run(handle_command(client, '{', 'websocket', execute, transport, stats, Mock()))

    execute.assert_not_awaited()
    assert json.loads(transport.send_to_client.await_args.args[1])['payload']['code'] == (
        'invalid_command'
    )
    stats.record.assert_called_once_with('websocket', None, '{', None, True)


def test_non_string_command_name_is_rejected():
    client = object()
    transport = SimpleNamespace(send_to_client=AsyncMock())
    execute = AsyncMock()
    stats = Mock()
    raw = '{"payload":{"name":["invalid"]}}'

    asyncio.run(handle_command(client, raw, 'websocket', execute, transport, stats, Mock()))

    execute.assert_not_awaited()
    assert json.loads(transport.send_to_client.await_args.args[1])['payload']['code'] == (
        'invalid_command'
    )
    stats.record.assert_called_once_with(
        'websocket', None, raw, {'name': ['invalid']}, True,
    )


@pytest.mark.parametrize('accepted', [True, False])
def test_trajectory_heartbeat_has_no_success_ack_but_reports_rejection(accepted):
    client = object()
    transport = SimpleNamespace(send_to_client=AsyncMock())
    result = {'accepted': accepted}
    if not accepted:
        result['error'] = {'code': 'invalid_trajectory_deadman', 'message': 'invalid heartbeat'}
    execute = AsyncMock(return_value=SimpleNamespace(
        result=result, model_chunks=None, events=[]))
    raw = '{"payload":{"name":"arm.trajectory_deadman","active":true}}'
    asyncio.run(handle_command(client, raw, 'websocket', execute, transport, Mock(), Mock()))
    if accepted:
        transport.send_to_client.assert_not_awaited()
    else:
        message = json.loads(transport.send_to_client.await_args.args[1])
        assert message['type'] == 'error'
        assert message['payload']['code'] == 'invalid_trajectory_deadman'
