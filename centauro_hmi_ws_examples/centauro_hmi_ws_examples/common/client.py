import asyncio
from contextlib import asynccontextmanager
import inspect
import json
import uuid
from weakref import WeakKeyDictionary

import websockets
from websockets.exceptions import ConnectionClosed


_pending_messages = WeakKeyDictionary()
_CONTROL_EVENTS = {
    'ack', 'error', 'planned_trajectory', 'operation_status',
    'arm_plan_confirmation', 'arm_plan_cancellation',
    'arm_execution_aborted', 'arm_execution_resumed', 'arm_execution_status',
    'trajectory_deadman_status',
}


async def send_command(socket, name, **payload):
    request_id = str(uuid.uuid4())
    await socket.send(json.dumps({
        'type': 'command',
        'request_id': request_id,
        'payload': {'name': name, **payload},
    }))
    return request_id


async def receive_until(socket, predicate, timeout):
    async def receive():
        pending = _pending_messages.setdefault(socket, [])
        for index, message in enumerate(pending):
            if predicate(message):
                return pending.pop(index)
        while True:
            message = json.loads(await socket.recv())
            if predicate(message):
                return message
            # ROS callbacks can publish a plan/result before the command ack.
            if message.get('type') in _CONTROL_EVENTS:
                if len(pending) >= 128:
                    raise RuntimeError('Too many unmatched command events; check request/operation identifiers')
                pending.append(message)

    return await asyncio.wait_for(receive(), timeout)


async def request_ack(socket, name, timeout, **payload):
    request_id = await send_command(socket, name, **payload)
    return await receive_until(
        socket,
        lambda message: message.get('type') == 'ack' and message.get('request_id') == request_id,
        timeout,
    )


def require_accepted(ack):
    payload = ack['payload']
    if not payload.get('accepted'):
        raise RuntimeError(payload.get('error', {}).get('message', 'comando rechazado'))
    return payload


@asynccontextmanager
async def trajectory_deadman(socket):
    """Supervise a workflow at 10 Hz; sender failure interrupts the caller."""
    await send_command(socket, 'arm.trajectory_deadman', active=True)
    supervising_task = asyncio.current_task()
    failure = []

    async def heartbeat():
        try:
            while True:
                await asyncio.sleep(0.1)
                await send_command(socket, 'arm.trajectory_deadman', active=True)
        except (OSError, ConnectionClosed) as exc:
            failure.append(exc)
            supervising_task.cancel()

    task = asyncio.create_task(heartbeat())
    try:
        yield
    finally:
        task.cancel()
        try:
            await task
        except asyncio.CancelledError:
            pass
        if failure:
            raise RuntimeError(f'Trajectory heartbeat failed: {failure[0]}') from failure[0]
        # A terminal workflow is already disarmed. Otherwise this requests stopping.
        await send_command(socket, 'arm.trajectory_deadman', active=False)


@asynccontextmanager
async def connect(url, timeout):
    parameters = inspect.signature(websockets.connect).parameters

    if 'open_timeout' in parameters:
        async with websockets.connect(url, open_timeout=timeout, max_size=None) as socket:
            yield socket
        return

    socket = await asyncio.wait_for(websockets.connect(url, max_size=None), timeout)
    try:
        yield socket
    finally:
        await socket.close()
