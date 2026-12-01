import asyncio

from .command import handle_command
from .protocol import encode, message
from .transport import WebSocketTransport


class WebSocketFrontend:
    """Expose a backend's command and state interfaces over WebSocket."""

    def __init__(self, backend, host, port, ping_timeout_sec=1800.0):
        self.backend = backend
        self.transport = WebSocketTransport(
            host, port, self.command, self.connected, self.disconnected,
            ping_timeout_sec=ping_timeout_sec,
        )
        self._publisher_task = None
        self._loop = None
        self._listening = False

    @classmethod
    def from_node(cls, backend):
        backend.declare_parameter('websocket_host', '127.0.0.1')
        backend.declare_parameter('websocket_port', 8765)
        backend.declare_parameter('websocket_ping_timeout_sec', 1800.0)
        backend.declare_parameter('webrtc.config_package', '')
        backend.declare_parameter('webrtc.config_file', '')
        return cls(
            backend,
            str(backend.get_parameter('websocket_host').value),
            int(backend.get_parameter('websocket_port').value),
            ping_timeout_sec=float(backend.get_parameter('websocket_ping_timeout_sec').value),
        )

    async def start(self):
        self._loop = asyncio.get_running_loop()
        await self.transport.start()
        self.backend.add_event_listener(self.forward_event)
        self._listening = True
        self.backend.get_logger().info(
            f'WebSocket escuchando en ws://{self.transport.host}:{self.transport.port}'
        )
        self._publisher_task = asyncio.create_task(self.publisher_loop())
        self._publisher_task.add_done_callback(self._report_task_failure)

    async def stop(self):
        if self._listening:
            self.backend.remove_event_listener(self.forward_event)
            self._listening = False
        tasks = [task for task in (self._publisher_task,) if task is not None and not task.done()]
        for task in tasks:
            task.cancel()
        if tasks:
            await asyncio.gather(*tasks, return_exceptions=True)
        await self.transport.stop()

    async def command(self, client, raw, source='websocket'):
        await handle_command(
            client, raw, source, self.backend.execute_command, self.transport,
            self.backend.inbound_stats, self.backend.publish_event,
        )

    async def connected(self, client):
        self.backend.get_logger().info(
            f'Cliente WebSocket conectado: {client.remote_address}; '
            f'clientes={len(self.transport.clients)}'
        )
        for kind, payload in self.backend.initial_messages():
            await self.transport.send_to_client(client, encode(message(kind, payload)))

    async def disconnected(self, client):
        self.backend.disconnect_owner(client)
        self.backend.get_logger().info(
            f'Cliente WebSocket desconectado: {client.remote_address}; '
            f'clientes={len(self.transport.clients)}'
        )

    async def publisher_loop(self):
        while self.backend.is_running():
            await asyncio.sleep(1.0 / float(self.backend.get_parameter('telemetry_hz').value))
            for kind, payload in self.backend.telemetry_messages():
                await self.transport.publish(encode(message(kind, payload)))

    async def publish_event(self, event):
        await self.transport.publish(encode(event))

    def forward_event(self, event):
        if self._loop is None or self._loop.is_closed():
            self.backend.get_logger().error('Cannot forward event: WebSocket loop is closed')
            return
        future = asyncio.run_coroutine_threadsafe(self.publish_event(event), self._loop)
        future.add_done_callback(self._report_task_failure)

    def _report_task_failure(self, task):
        if not task.cancelled():
            error = task.exception()
            if error is not None:
                self.backend.get_logger().error(f'WebSocket frontend task failed: {error}')
