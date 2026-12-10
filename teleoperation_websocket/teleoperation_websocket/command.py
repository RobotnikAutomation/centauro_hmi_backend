import json

from .protocol import encode, message


PERIODIC_COMMANDS = {
    'teleoperation.deadman',
    'arm.trajectory_deadman',
    'arm.joint_jog',
    'arm.cartesian_jog',
    'arm.cartesian_target',
    'teleoperation.freedrive',
    'base.joystick',
}


async def handle_command(
    client, raw, source, execute, transport, stats, publish_event, *,
    query_results: dict[str, dict] | None = None,
):
    """Answer adapter queries or dispatch backend commands using the same envelope."""
    name = None
    payload = None
    outcome = None
    invalid = False
    try:
        data = json.loads(raw)
        if not isinstance(data, dict):
            raise TypeError('el mensaje debe ser un objeto JSON')
        payload = data.get('payload', {})
        if not isinstance(payload, dict):
            raise TypeError('payload debe ser un objeto JSON')
        name = payload.get('name') or data.get('name')
        if not isinstance(name, str) or not name:
            name = None
            raise ValueError('payload.name es obligatorio')
        if query_results is not None and name in query_results:
            result = {'accepted': True, 'result': query_results[name]}
        else:
            outcome = await execute(name, payload, data.get('request_id'), client)
            result = outcome.result
        response = None
        if name not in PERIODIC_COMMANDS:
            ack_payload = {'name': name, 'accepted': result['accepted']}
            if 'operation_id' in payload:
                ack_payload['operation_id'] = payload['operation_id']
            if result.get('result') is not None:
                ack_payload['result'] = result['result']
            if result.get('error') is not None:
                ack_payload['error'] = result['error']
            response = message('ack', ack_payload, data.get('request_id'))
            invalid = not result['accepted']
        elif not result['accepted']:
            invalid = True
            response = message('error', result['error'], data.get('request_id'))
    except (OSError, ValueError, TypeError, json.JSONDecodeError) as exc:
        invalid = True
        response = message('error', {'code': 'invalid_command', 'message': str(exc)})
    stats.record(source, name, raw, payload, invalid)
    if client is not None and response is not None:
        await transport.send_to_client(client, encode(response))
    if client is not None and outcome is not None and outcome.model_chunks is not None:
        for chunk in outcome.model_chunks:
            await transport.send_to_client(client, encode(message('robot_model_chunk', chunk)))
    if outcome is not None:
        for kind, event_payload in outcome.events:
            publish_event(kind, event_payload)
