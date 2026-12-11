# teleoperation_websocket

ROS 2 Python package containing the HMI WebSocket server and message encoding.
It manages client connections and delivers messages through callbacks. The
`teleoperation_websocket` entry point composes the ROS backend with the adapter; the
backend can also run without it. The adapter owns WebSocket parsing, response
handling and connection lifecycle. Its host, port and ping timeout are set in
`config/websocket.yaml`.

```bash
ros2 launch teleoperation_websocket teleoperation_websocket.launch.py
```

This starts the ROS backend, IK and TF support nodes, and a WebRTC video
streamer in addition to the WebSocket server. Do not start it alongside the
ROS-only backend launch. The streamer is started through
`centauro_kairos_bringup`'s `webrtc_video_stream.launch.py`, with host
`127.0.0.1`, port `8081`, audio disabled, and codec `VP8`. The launch accepts
`backend_config` and `websocket_config` paths. The WebRTC configuration is
`config/devices/sensors/webrtc/example.yaml` in the `centauro_kairos_bringup`
package. It uses the real front-camera topic; it can also receive a standalone
mock replay on that topic.

The supplied WebSocket configuration listens on all addresses at port 8765
with a 1800-second ping timeout. It has no built-in authentication or TLS.
Restrict access or add deployment-level security. The mock is never launched
by this package.

## Startup and unavailable arm providers

The backend and WebSocket server start fully even if the configured arm
teleoperation node or `move_arm_universal_interface` is absent. All commands
remain registered. Each connection receives `teleoperation_status` and
`arm_availability`, including `available` and an `error` object when a dependency
is missing; changes are broadcast as providers disappear or recover.
Servo commands and Cartesian IK targets/reset fail with
`teleoperation_unavailable`. Planning, confirmation/execution and cached-plan
queries fail with `arm_action_unavailable` when the universal action is absent;
confirmation also requires its approval service (`arm_approval_unavailable`).
Non-periodic commands report these errors in `ack.payload.error`; periodic
commands report them in an `error` message. No failed motion request is queued.

Base, sensors, joint states, TF, model and pose storage endpoints remain
independent. Dependency recovery does not require restarting the backend or
reconnecting WebSocket, and never automatically resumes motion.
See the [availability contract](../teleoperation_backend/docs/WEBSOCKET_PROTOCOL.md#arm-provider-availability)
and [backend readiness details](../teleoperation_backend/README.md).

`dependency_availability` supplies connection-time and change notifications for
IK, TF observation, the individual pose services, and configured camera, scan,
point-cloud, joint-state and battery streams. Sensor receipt freshness defaults
to 5 seconds and is configured by `sensor_freshness_timeout_sec` in the backend
YAML. Existing sensor data is not suppressed when stale; clients must consult
the status. ROS image freshness does not confirm WebRTC health. See the
[schema and timeout semantics](../teleoperation_backend/docs/WEBSOCKET_PROTOCOL.md#other-dependency-availability).

## Joint limit thresholds

The adapter exposes read-only HMI settings loaded at startup from ROS 2
parameters in `config/websocket.yaml`:

| Parameter | Default | Meaning |
| --- | --- | --- |
| `joint_limits.slowdown_threshold_deg` | `10.0` | Remaining angular distance to a joint limit at which the HMI should indicate slower movement, in **degrees**. |
| `joint_limits.slowdown_speed_percentage` | `0.2` | Slow movement speed fraction: `0.2` means **20%**, not `20`. |
| `joint_limits.stop_threshold_deg` | `3.0` | Remaining angular distance to a joint limit at which the HMI should indicate stopping, in **degrees**. |

Both angular thresholds are in degrees, not radians. They must be finite and
satisfy `0 <= stop < slowdown`; the speed fraction must be finite and in
`(0, 1]`. Invalid settings prevent WebSocket startup. To use different settings,
copy the YAML, edit its values under `teleoperation_backend.ros__parameters`,
and launch with `websocket_config:=/absolute/path/to/websocket.yaml`. Restart
the node after configuration changes; these settings are a startup snapshot,
not dynamically updated parameters.

Each connection receives a `joint_limit_thresholds` message containing both
thresholds and the slowdown speed fraction. Query them individually using
`joint_limits.slowdown.get` or `joint_limits.stop.get`; the normal `ack` contains
the setting in `payload.result`. See the
[protocol and JSON examples](../teleoperation_backend/docs/WEBSOCKET_PROTOCOL.md#joint-limit-threshold-settings).
These settings are informational only: they do not enforce slowdown or stopping,
change robot controllers, or provide a safety mechanism. They are WebSocket
interfaces, not ROS topics or services.

For example, query both settings from a terminal:

```bash
python3 - <<'PY'
import asyncio
import json
import websockets

async def main():
    async with websockets.connect("ws://127.0.0.1:8765", max_size=None) as ws:
        for request_id, name in enumerate(
            ("joint_limits.slowdown.get", "joint_limits.stop.get")
        ):
            await ws.send(json.dumps({
                "request_id": request_id, "payload": {"name": name},
            }))
            while True:
                reply = json.loads(await ws.recv())
                if reply.get("type") == "ack" and reply.get("request_id") == request_id:
                    print(json.dumps(reply))
                    break

asyncio.run(main())
PY
```

Other decoded commands are handled by the backend's `execute_command` method. It
returns the command result, any immediate events, and optional model chunks;
the adapter sends the response before publishing those events. An opaque owner
identifies client-scoped TF observations and trajectory supervision, and is passed to `disconnect_owner`
when the client disconnects.

Arm goal commands are routed to the backend's ROS arm bridge, not the Servo
adapter. Named poses default to stored joints and ROS/ROS execution; direct
joint, quaternion, RPY and XYZ Euler goals also require plan confirmation.
`planned_trajectory` and operation/control outcomes use the existing event
broadcasts. Send the separate periodic `arm.trajectory_deadman` (`active: true`)
at 10 Hz before submitting a goal and throughout planning, review and execution.
It shares the teleoperation timeout (`command_timeout_sec`, default 0.5 s),
but not authorization. Accepted heartbeats have no ack.

Any client may cancel exact backend-owned plan IDs. Confirmation requires the
confirming connection's fresh heartbeat and transfers supervision to it.
Supervisor heartbeat expiry, release or disconnect requests manager-wide abort;
an unrelated client's disconnect does not. Recovery needs explicit resume,
a fresh heartbeat and a new workflow. The backend owns all watchdog logic;
this transport only forwards commands and connection lifecycle notifications.
It is not a safety-rated watchdog: backend/host failure or ROS loss can prevent
stop delivery. The manager-wide abort and
explicit operator resume commands are described in the
[protocol](../teleoperation_backend/docs/WEBSOCKET_PROTOCOL.md).

The transport requires `python3-websockets`. Its tests are run with
`colcon test --packages-select teleoperation_websocket` in a sourced workspace.
