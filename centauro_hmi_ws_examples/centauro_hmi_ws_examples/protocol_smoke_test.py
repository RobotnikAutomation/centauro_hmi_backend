import argparse
import asyncio
import json

from .common.client import connect, receive_until, require_accepted, send_command


async def list_poses(socket, timeout):
    request_id = await send_command(socket, 'poses.list')

    async def receive_result():
        accepted = None
        result = None
        while accepted is None or result is None:
            message = json.loads(await socket.recv())
            payload = message.get('payload', {})
            if message.get('type') == 'ack' and message.get('request_id') == request_id:
                accepted = require_accepted(message)
            elif message.get('type') == 'poses_list' and payload.get('request_id') == request_id:
                result = payload
        if accepted['result']['list_id'] != result['list_id']:
            raise RuntimeError('El identificador de la lista de poses no coincide')
        if not result.get('success'):
            raise RuntimeError(result.get('error', {}).get('message', 'falló la consulta de poses'))
        return result['names']

    return await asyncio.wait_for(receive_result(), timeout)


async def run(args):
    async with connect(args.url, args.timeout) as socket:
        telemetry = await receive_until(socket, lambda message: message.get('type') == 'telemetry', args.timeout)
        print('Telemetría recibida:')
        print(json.dumps(telemetry, indent=2))
        poses = await list_poses(socket, args.timeout)
        print(f'Catálogo recibido con {len(poses)} pose(s).')


def main():
    parser = argparse.ArgumentParser(description='Comprueba conectividad y mensajes WebSocket sin mover el robot.')
    parser.add_argument('--url', default='ws://127.0.0.1:8765')
    parser.add_argument('--timeout', type=float, default=5.0)
    args = parser.parse_args()
    asyncio.run(run(args))


if __name__ == '__main__':
    main()
