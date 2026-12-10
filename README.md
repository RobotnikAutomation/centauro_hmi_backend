# Teleoperation HMI

The packages in this repository separate ROS interaction, the WebSocket
transport, independently launched mock providers, and example clients:

| Package | Purpose |
| --- | --- |
| [teleoperation_backend](teleoperation_backend/README.md) | ROS-facing commands, state, sensors and robot interfaces; no WebSocket dependency. |
| [teleoperation_websocket](teleoperation_websocket/README.md) | WebSocket server composing the backend, plus WebRTC camera streaming. |
| [teleoperation_mock](teleoperation_mock/README.md) | Selectively enabled ROS mock interfaces, launched independently. |
| [teleoperation_examples](teleoperation_examples/README.md) | Example WebSocket clients. |

Build the packages with their declared ROS 2 Jazzy dependencies in a sourced
colcon workspace. Custom robot, IK, TF, message and WebRTC packages must also
be available in the workspace or a sourced overlay.

```bash
source /opt/ros/jazzy/setup.bash
cd "$ROS_WS"
colcon build --packages-up-to manipulation_handle move_arm_universal_interface teleoperation_websocket teleoperation_mock teleoperation_examples
source install/setup.bash
```

Rebuild the manipulation interfaces and execution manager with the HMI: old
manager binaries do not provide the new arm-wide abort/resume endpoints.
The backend does not launch these manipulation providers automatically.

Choose **one** HMI composition:

```bash
ros2 launch teleoperation_backend teleoperation_backend.launch.py   # ROS-only
ros2 launch teleoperation_websocket teleoperation_websocket.launch.py   # ROS + WebSocket
```

Both compositions use the ROS node name `teleoperation_backend`. Custom
node-specific parameter YAML files must use that name as their top-level key.
Python imports, executables and launch files also use the new names.

Both start immediately, including the IK and TF observation support nodes,
even when arm providers are unavailable. WebSocket clients receive dependency
status and explicit errors for unavailable arm commands; unrelated endpoints
remain usable. Providers can recover without restarting the backend.
Do not start both compositions together. The
WebSocket server listens on `0.0.0.0:8765` by default (local clients can use
`ws://127.0.0.1:8765`); see the
[protocol](teleoperation_backend/docs/WEBSOCKET_PROTOCOL.md).
The server does not itself provide authentication or TLS; restrict network
access or provide those protections at deployment.

The mock is never started by either HMI launch:

```bash
ros2 launch teleoperation_mock mock.launch.py
```

All mock interfaces default to disabled. Configure selected features first and
start the mock independently; the same backend interfaces are used for mock
and real providers. See the [mock README](teleoperation_mock/README.md).
Only one provider should own any given topic, service, node name or TF frame.
Never enable a mock command interface against a live robot inadvertently.

The optional visualization can be launched separately:

```bash
ros2 launch teleoperation_mock mock_visualization.launch.py
```

It starts `robot_state_publisher` and RViz for the simplified mock arm model;
disable RViz with `rviz:=false` if only the publisher is needed.

The backend supports arm goals through the production universal interface with
mandatory plan confirmation and manager-wide ROS trajectory abort/resume.
Its separate `arm.trajectory_deadman` must run at 10 Hz from before goal
submission through terminal completion. Supervisor expiry, release or disconnect
shares the Abort button's manager-wide stop path; explicit resume and a new
workflow are required afterward. Both deadmen share `command_timeout_sec`
(0.5 s by default), but do not renew each other. This backend watchdog is not
safety-rated and cannot cover backend/host failure or loss of ROS communication.
Planning/trajectory execution mock callbacks remain placeholders; no new mock
features are implemented. Missing production providers are reported explicitly.
Home setting remains unsupported. Optional mock pose-storage services explicitly
report failure.
