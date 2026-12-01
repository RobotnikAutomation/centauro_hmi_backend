import asyncio
import json
from unittest.mock import AsyncMock

import pytest

from centauro_hmi_ws_examples import protocol_smoke_test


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
