# teleoperation_websocket

ROS 2 Python package containing the HMI WebSocket server and message encoding.
It manages client connections and delivers messages through callbacks. The
`hmi_websocket` entry point composes the ROS backend with the frontend; the
backend can also run without it. The frontend owns WebSocket parsing, response
handling and connection lifecycle. Its host, port and ping timeout are set in
`config/websocket.yaml`.

```bash
ros2 launch teleoperation_websocket websocket.launch.py
```

This starts the ROS backend, IK and TF support nodes, and a WebRTC video
streamer in addition to the WebSocket server. Do not start it alongside the
ROS-only backend launch. The launch accepts `backend_config` and
`websocket_config` paths. In `config/websocket.yaml`, `webrtc.config_package`
and `webrtc.config_file` select the WebRTC configuration relative to a package
share directory. The bundled configuration defaults to the real front-camera
topic; it can also receive a standalone mock replay on that topic.

The supplied WebSocket configuration listens on all addresses at port 8765
with a 1800-second ping timeout. It has no built-in authentication or TLS.
Restrict access or add deployment-level security. The mock is never launched
by this package.

Decoded commands are handled by the backend's `execute_command` method. It
returns the command result, any immediate events, and optional model chunks;
the adapter sends the response before publishing those events. An opaque owner
identifies client-scoped TF observations and is passed to `disconnect_owner`
when the client disconnects.

The transport requires `python3-websockets`. Its tests are run with
`colcon test --packages-select teleoperation_websocket` in a sourced workspace.
