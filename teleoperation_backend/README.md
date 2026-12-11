# teleoperation_backend

ROS-facing teleoperation backend, independent of the WebSocket transport. It
uses the robotnik arm teleoperation interface and observes ROS state, images,
point clouds, robot description and TF. A transport calls the decoded command
API and subscribes to backend events; the WebSocket composition is provided
by the separate `teleoperation_websocket` package.

```bash
ros2 launch teleoperation_backend teleoperation_backend.launch.py
```

`config_file:=/absolute/path/backend.yaml` selects another configuration. The
launch starts the backend and the TF observation and Cartesian IK action servers
immediately; missing arm providers do not delay startup or remove endpoints.
The supplied `robot.teleoperation_node_name` is
`/robot/robot/arm_teleoperation_node`. A real teleoperation node or an enabled
standalone mock servo must provide that interface before arm teleoperation is
available.

Servo readiness requires its parameter, enable, and disable services plus valid
`default_velocity_percentage` (double), `ee_frame_id`, and `planning_frame_id`
(strings). Parameter requests are asynchronous, time out after two seconds, and
retry after one second on timeout/failure. `teleoperation_status` and
`telemetry.teleoperation` include `available` and `error`. When unavailable,
Servo commands and Cartesian IK target/reset commands return
`teleoperation_unavailable`; mode is `unknown` and speed is `null`, not cached
data. Loss of readiness clears enabled/deadman/freedrive state and stops local
jog output. Recovery reloads settings but never automatically re-enables motion.

The universal arm interface is checked independently through
`arm_goals.move_action_name` and `arm_goals.approve_service_name`, not Servo
readiness. `arm_availability` reports planning/execution readiness and explicit
errors at connection time and on changes. Without the action server, planning,
confirmation/execution and cached-plan queries fail with
`arm_action_unavailable`; cached previews are not sent on connection. A missing
approval service produces `arm_approval_unavailable` for confirmation.
Provider loss during an active workflow requests the existing manager-wide
stop/cancel path; recovery still requires explicit operator resume and a new
workflow.

Base joystick, sensors, joint-state feedback, TF, model access and pose storage
remain independent, subject to their own providers. In particular, real joint
states are not hidden just because Servo is down. Cancellation, manager-wide
abort, explicit resume and trajectory heartbeats remain registered independently
of the universal interface so stop/recovery attempts are never gated by it.
See the [WebSocket availability contract](docs/WEBSOCKET_PROTOCOL.md#arm-provider-availability).

`dependency_availability` additionally reports IK and TF action discovery, each
pose save/list/get/remove service, and freshness for each configured camera,
scans, point cloud, joint states, and battery. It is sent on WebSocket connection
and published on `/centauro/hmi/events` when its snapshot changes. Availability
is rechecked every 0.5 seconds using steady time; unavailable services retain
their normal command errors. Stop and recovery remain independent.

`sensor_freshness_timeout_sec` in `config/backend.yaml` defaults to **5.0**
seconds and must be positive and finite. Each sensor becomes unavailable until
its first message and again if receipt stops for longer than the timeout; the
receipt clock is monotonic. Adjust the parameter to match the slowest monitored
sensor and restart the node. Status is informational: cached sensor data and
existing delivery are unchanged. Latched status and constraints are not monitored;
camera freshness does not verify the WebRTC server. See the
[message schema and examples](docs/WEBSOCKET_PROTOCOL.md#other-dependency-availability).

The backend subscribes to the same configured interfaces regardless of their
provider. Important defaults include `/robot/joint_states`,
`/robot/robot_description`, `/robot/front_rgbd_camera/color/image_raw`,
`/robot/laser/filtered_scan`, and `/robot/top_3d_laser/points`. Base joystick
commands publish `geometry_msgs/Twist` to `/robot/pad_teleop/cmd_vel`; pad speed
limits come from `robot_bringup/config/base/pad/<pad_model>.yaml`. See
`config/backend.yaml` for the complete settings. The backend does not launch a
mock or replay bags.

Set `robot.pad_config_package` and `robot.pad_config_directory` to select the
package and directory containing `<pad_model>.yaml`; `robot.pad_model` defaults
to `JOY_CONFIG` or `ps5`. Set `ik.config_package` and `ik.config_file` to select
the IK server's parameter file. The legacy file-based model provider uses
`robot_model.package`, `robot_model.urdf`, and `robot_model.meshes`; live
robot descriptions resolve their own `package://` asset references. Paths are
relative to the corresponding package share directory.

These resource parameters are required when starting the backend directly;
pass the supplied parameter file with `--ros-args --params-file`, or use the
launch file. Launch-time configuration file paths themselves are selected by
launch arguments, since they are needed before the nodes start.

ROS clients may publish JSON commands on `/centauro/hmi/command` and consume
JSON state and events on `/centauro/hmi/state` and `/centauro/hmi/events`.
The backend also publishes normalized arm feedback on `/joint_states`.
Service-backed pose save/list/get/remove operations depend on their configured
ROS services. Approved arm planning/execution uses the universal arm interface;
home setting and the ambiguous `arm.plan_to_pose` command remain unsupported.

## Approved arm movement

The `arm_goals` bridge forwards named, joint, quaternion, RPY and XYZ Euler
targets to `MoveToUniversalGoal`. Named requests need only `pose_name`: the universal
interface reads stored joints, plans in ROS joint space, and executes through
ROS controllers. Optional `planner_type` and `execution_type` default to `ROS`;
other routes are explicitly rejected until their upstream approval support is
available. All requests require approval; no automatic execution or uploaded
trajectory execution is supported.

The backend never performs database lookup/IK/planning itself and does not
launch the planner, universal interface, manager or pose saver. Start these
production providers separately. No corresponding mock features are provided.
Missing providers produce explicit unavailable errors.

Planning returns `operation_id` and `trajectory_id` (the universal action UUID).
The generated `planned_trajectory` event includes the complete display
trajectory and an `approvable` flag. Confirm the exact IDs with
`arm.confirm_plan`; cancel with `arm.cancel_plan` or `operation.cancel`. Any
connected client can review/cancel backend-owned operations. Confirmation
requires that connection's fresh trajectory heartbeat and transfers supervision
to it. Approval success is not execution success:
continue tracking `operation_status` to its terminal result.

Send `arm.trajectory_deadman` with `active: true` at **10 Hz** on the submitting
connection before sending any goal, throughout planning/review, and until the
terminal result. This is separate from `teleoperation.deadman`; both use
`command_timeout_sec` (default **0.5 s**). Expiry, release (`active: false`) or
supervisor disconnect invokes the same manager-wide stop as the Abort button.
An unrelated idle connection cannot stop a workflow this way. For handover,
keep the submitter alive until another heartbeat-authorized connection confirms.
`trajectory_deadman_status` reports changes and is included in initial snapshots;
valid periodic heartbeats have no ack. Receipt time is monotonic, and the watchdog
uses steady time even if ROS simulation time stops.

`arm.abort_execution` calls the execution manager to stop all its active/queued
ROS trajectories, regardless of submitting client, and block new dispatches.
It does not stop direct controller submissions or active URScript movement.
`arm.resume_execution` requires `operator_verified_stop: true` after an operator
verifies the robot stopped. Abort/cancellation are not emergency stops. Use
deployment access controls; the backend does not authenticate operators.
Heartbeat recovery cannot resume an aborted goal: explicitly resume, then
rearm and submit/plan/confirm a new goal. Local blocking/cancellation happen even
when the manager is unavailable; unresolved stops remain explicit errors.
A resume timeout reasserts the manager-wide stop and keeps new goals blocked.
After that stop request reaches a terminal result, resume may be retried only
after verifying the robot stopped; a late response from the timed-out request
can trigger another stop but cannot clear a newer block.
This backend-only watchdog cannot guarantee stopping on process/host failure,
executor starvation or ROS communication loss. Use hardware/controller-side
watchdogs for those failures.

| Parameter | Default |
| --- | --- |
| `arm_goals.move_action_name` | `/robot/arm/move_arm_universal_interface/move_to_universal_goal` |
| `arm_goals.approve_service_name` | `/robot/arm/move_arm_universal_interface/approve_plan` |
| `arm_goals.preview_topic_name` | `/robot/arm/move_arm_universal_interface/planned_trajectory` |
| `arm_goals.abort_action_name` | `/robot/arm/manipulation_handle/abort_arm_trajectories` |
| `arm_goals.resume_service_name` | `/robot/arm/manipulation_handle/resume_execution` |
| `arm_goals.response_timeout_sec` | `5.0` seconds |
| `arm_goals.default_velocity` | `0.2` rad/s |
| `arm_goals.default_acceleration` | `0.2` rad/s squared |
| `command_timeout_sec` | `0.5` seconds, shared independent teleoperation/trajectory watchdogs |

Interface names must be fully qualified. Timeouts and speeds must be positive
and finite. Planning, approval expiry, execution and controller-stop deadlines
remain owned by the universal interface and execution manager.

Approved goal submission and confirmation require a WebSocket owner and
heartbeat; ownerless ROS JSON motion commands are rejected. Use the persistent
[WebSocket examples](../teleoperation_examples/README.md). Read-only queries,
cancellation, abort and explicit resume still accept ROS JSON commands, e.g.:

```bash
ros2 topic pub --once /centauro/hmi/command std_msgs/msg/String \
  '{data: "{\"request_id\":\"abort-1\",\"payload\":{\"name\":\"arm.abort_execution\"}}"}'
ros2 topic echo /centauro/hmi/events
```

Native ROS clients of the upstream universal interface are unchanged and are
not supervised by the backend heartbeat. For these services/actions, see the
[universal interface](../../../manipulation/move_arm_universal_interface/README.md)
and [manager](../../../manipulation/manipulation_handle/README.md).

For WebSocket messages, image and point-cloud formats, and command semantics
see [WEBSOCKET_PROTOCOL.md](docs/WEBSOCKET_PROTOCOL.md). Run only one backend
composition at a time; the WebSocket launch includes its own backend.
