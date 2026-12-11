# HMI ↔ robot backend WebSocket contract

The WebSocket endpoint, secure transport, and authentication are defined for
each deployment. The HMI does not expose or consume ROS 2 interfaces directly.

## HMI → backend message

All commands are JSON objects. The required field is `payload.name`.
`request_id` allows the response to be correlated with the request.

```json
{
  "type": "command",
  "request_id": "c85c351a-84c0-4d30-a318-77ddf7c6307e",
  "timestamp": 1730000000.0,
  "payload": {
    "name": "teleoperation.enable"
  }
}
```

If the connection is still open, the backend responds with an `ack`. The
`accepted` field indicates whether the command was accepted; `result` may include
the result of a query, and `error` may include the reason for rejection:

```json
{
  "type": "ack",
  "request_id": "c85c351a-84c0-4d30-a318-77ddf7c6307e",
  "timestamp": 1730000000.1,
  "payload": {"name": "teleoperation.enable", "accepted": true}
}
```

If the JSON is not an object, `payload` is not an object, or `payload.name` is missing,
the backend returns `type: "error"` with `payload.code: "invalid_command"`.

## Arm provider availability

The backend and WebSocket endpoint start without waiting for arm providers.
Missing dependencies do not remove commands or prevent unrelated endpoints
from working. Every connection receives the current `teleoperation_status` and
`arm_availability`; changes are broadcast using the same message types.

Example payloads while both providers are unavailable:

```json
{"type":"teleoperation_status","payload":{"available":false,"error":{"code":"teleoperation_unavailable","message":"Arm teleoperation is unavailable: required ROS services are unavailable"},"enabled":false,"active":false,"deadman":false,"freedrive":false,"mode":"unknown","speed_percentage":null,"safety":"unknown","reason":"teleoperation_unavailable"}}
{"type":"arm_availability","payload":{"available":false,"planning_available":false,"execution_available":false,"error":{"code":"arm_action_unavailable","message":"Universal arm action server is unavailable: /robot/arm/move_arm_universal_interface/move_to_universal_goal"}}}
```

The normal `timestamp` and `request_id` envelope fields are omitted above.
Error messages identify the configured ROS interface. On recovery, `available`
becomes `true` and `error` becomes `null`. `telemetry.payload.teleoperation`
also contains Servo `available` and `error`; unavailable Servo mode/speed are
`unknown`/`null`, not cached values. Real joint feedback comes from its own ROS
topic and remains available independently.

| Commands | Required provider | Unavailable error |
| --- | --- | --- |
| `teleoperation.enable`, `teleoperation.set_mode`, `teleoperation.set_speed`, `teleoperation.set_reference_frame`, `teleoperation.deadman`, `teleoperation.freedrive`, `arm.joint_jog`, `arm.cartesian_jog`, `arm.cartesian_target`, `arm.cartesian_target.reset` | Configured Servo parameter services, enable/disable services and valid startup parameters | `teleoperation_unavailable` |
| Approved arm goal commands (including `poses.execute`), `arm.get_planned_trajectory`, `arm.confirm_plan`, `arm.execute_trajectory`, `arm.execute_pending_trajectory` | Configured universal arm action | `arm_action_unavailable` |
| Confirmation/execution of a generated plan | Additionally, configured approval service | `arm_approval_unavailable` |

Non-periodic commands return a rejected ack; periodic commands return an
`error` message. For example:

```json
{"type":"command","request_id":"enable-1","payload":{"name":"teleoperation.enable"}}
{"type":"ack","request_id":"enable-1","timestamp":1730000000.1,"payload":{"name":"teleoperation.enable","accepted":false,"error":{"code":"teleoperation_unavailable","message":"Arm teleoperation is unavailable: required ROS services are unavailable"}}}
{"type":"error","request_id":"jog-1","timestamp":1730000000.2,"payload":{"code":"teleoperation_unavailable","message":"Arm teleoperation is unavailable: required ROS services are unavailable"}}
```

No motion request is queued until a provider recovers. Servo recovery reloads
parameters without restarting the backend, but requires fresh enable/deadman
commands. Universal action loss during an active workflow requests the existing
manager-wide abort/cancel path and keeps new motion blocked until explicit
resume and a new workflow. Cached previews are not sent on connection while
the action server is absent.

Base, sensors, TF, model and pose storage commands retain their independent
provider checks. Cancellation, manager-wide abort/resume, and trajectory
heartbeats are not gated by universal-action availability: a stop/recovery
attempt must remain possible even if that interface is down. These commands
still report their own dependency failures and supervision requirements.

## Other dependency availability

The backend sends `dependency_availability` to every WebSocket connection and
broadcasts a new snapshot when any monitored value changes. The same event is
published to `/centauro/hmi/events`. It checks every 0.5 seconds using steady
time, independently of ROS simulation time. Example (envelope timestamp and
request ID omitted):

```json
{
  "type": "dependency_availability",
  "payload": {
    "ik": {"available": false, "error": {"code": "ik_unavailable", "message": "IK action server is unavailable: /robot/follow_tcp_target"}},
    "tf": {"available": true, "error": null},
    "pose_services": {
      "save": {"available": false, "error": {"code": "pose_saving_unavailable", "message": "Pose save service is unavailable: /robot/arm/database_pose_manager/save_arm_pose"}},
      "list": {"available": true, "error": null},
      "get": {"available": true, "error": null},
      "remove": {"available": true, "error": null}
    },
    "sensors": {
      "camera.front_camera": {"topic": "/robot/front_rgbd_camera/color/image_raw", "available": false, "error": {"code": "sensor_unavailable", "message": "camera.front_camera (/robot/front_rgbd_camera/color/image_raw): no message received"}},
      "scans": {"topic": "/robot/laser/filtered_scan", "available": true, "error": null},
      "pointcloud": {"topic": "/robot/top_3d_laser/points", "available": true, "error": null},
      "joint_states": {"topic": "/robot/joint_states", "available": true, "error": null},
      "battery": {"topic": "/robot/battery_estimator/data", "available": true, "error": null}
    }
  }
}
```

`ik` and `tf` reflect action-server discovery; pose save/list/get/remove
reflect their corresponding service discovery individually. Discovery does not
guarantee that a server is healthy or a request will succeed. Commands retain
their existing per-request errors and timeout behavior; cancel, stop and
recovery operations are not gated by this notification. An IK server loss clears
the active/pending IK session and attempts cancellation; a later target starts a
new session after the server recovers. No motion is automatically resumed.

Each configured image stream has its own `camera.<stream_id>` entry. Disabled
scan or point-cloud topics are omitted. Availability becomes true only after a
message is received and becomes false when no new message arrives within
`sensor_freshness_timeout_sec` (default **5.0 seconds**, positive and finite).
Receipt time is monotonic, not the ROS message timestamp. Joint-state freshness
requires a message containing all six expected arm joints. Configuration is
loaded from `teleoperation_backend/config/backend.yaml`; restart to apply changes.
Choose a timeout larger than the expected interval of the slowest monitored
stream, especially the battery. Delayed change notifications can take up to one
poll interval plus executor scheduling time.

Freshness is informational: existing sensor delivery and cached values are
unchanged, so clients must consult this status before relying on them. The
latched robot-status and constraints topics are not freshness-monitored.
Camera status reflects receipt of ROS images, not WebRTC server health or
successful video delivery.

## Joint limit threshold settings

The WebSocket adapter sends the following read-only settings to every newly
connected client (the normal timestamp and request ID envelope fields apply):

```json
{
  "type": "joint_limit_thresholds",
  "timestamp": 1730000000.0,
  "request_id": null,
  "payload": {
    "slowdown": {"threshold_deg": 10.0, "speed_percentage": 0.2},
    "stop": {"threshold_deg": 3.0}
  }
}
```

Both `threshold_deg` values are angular distances remaining to a joint limit,
in **degrees**, not radians. The slowdown `speed_percentage` is a float fraction:
`0.2` means **20%**. These are configuration values for HMI consumers, not
per-joint measurements or motion enforcement. The backend does not slow down or
stop the robot based on these settings.

Two non-periodic query commands are handled locally by the WebSocket adapter,
without invoking a robot command:

```json
{"type":"command","request_id":"limits-1","payload":{"name":"joint_limits.slowdown.get"}}
{"type":"ack","request_id":"limits-1","timestamp":1730000000.1,"payload":{"name":"joint_limits.slowdown.get","accepted":true,"result":{"threshold_deg":10.0,"speed_percentage":0.2}}}
{"type":"command","request_id":"limits-2","payload":{"name":"joint_limits.stop.get"}}
{"type":"ack","request_id":"limits-2","timestamp":1730000000.2,"payload":{"name":"joint_limits.stop.get","accepted":true,"result":{"threshold_deg":3.0}}}
```

Values come from startup ROS 2 parameters in
[`teleoperation_websocket/config/websocket.yaml`](../../teleoperation_websocket/config/websocket.yaml):
`joint_limits.slowdown_threshold_deg` (default `10.0`),
`joint_limits.slowdown_speed_percentage` (default `0.2`), and
`joint_limits.stop_threshold_deg` (default `3.0`). They are not writable over
WebSocket and require a node restart after configuration changes.
Both thresholds must be finite with `0 <= stop < slowdown`; the speed fraction
must be finite and in `(0, 1]`. Invalid settings prevent WebSocket startup.
The ROS-only backend composition does not expose these adapter commands.

## Point cloud stream

The live `robot.scans_topic` (`LaserScan`) and
`robot.pointcloud_topic` (`PointCloud2`) are forwarded concurrently as
`point_cloud` messages. Scans are projected to XYZ in their original frame.
Only the latest message per source is sent each telemetry tick. The backend
does not open bags. Payloads include a per-source `sequence` but no `loop_index`.
The separately launched [mock](../../teleoperation_mock/README.md) can publish
recorded ROS messages on these same topics.

```json
{
  "type": "point_cloud",
  "timestamp": 1792414278.0,
  "payload": {
    "stream_id": "scans",
    "source": "scans",
    "topic": "/robot/laser/filtered_scan",
    "frame_id": "robot_rear_laser_link",
    "encoding": "base64",
    "format": "ros_pointcloud2",
    "data": "AACAPwAAAAAAAAAA",
    "height": 1,
    "width": 1,
    "fields": [
      {"name": "x", "offset": 0, "datatype": 7, "count": 1},
      {"name": "y", "offset": 4, "datatype": 7, "count": 1},
      {"name": "z", "offset": 8, "datatype": 7, "count": 1}
    ],
    "is_bigendian": false,
    "point_step": 12,
    "row_step": 12,
    "is_dense": true,
    "timestamp": {"sec": 1792409862, "nanosec": 123460298},
    "sequence": 1
  }
}
```

`data` is the Base64-encoded **PointCloud2 data buffer**, not serialized CDR
or an array of JSON points. Decode it with the ROS PointField datatype codes,
field offsets, `point_step`, `row_step`, and `is_bigendian`. Coordinates are
meters in `frame_id`; `topic` names the original recorded input. For `scans`,
the original input is LaserScan and only finite, in-range returns are projected
to XYZ (`z=0`, little-endian FLOAT32). For `pointcloud`, all original fields,
bytes, row padding, organization, and header values are preserved, including
invalid points when `is_dense` is false. An empty projected scan has width zero.

`stream_id` and `source` are the selected source (`scans` or `pointcloud`).
`sequence` increases for each received frame. Payload `timestamp` is the
original ROS header stamp; the envelope timestamp is current send time.
Mock replay may repeat recorded header stamps on each loop.

The supplied native clouds exceed 1 MiB per JSON message. Configure client
receive limits accordingly (for example `websockets.connect(url, max_size=None)`).
Mock replay validates selected bags on startup.

## HMI → backend commands

### Non-periodic commands

Arm planning/execution/cancellation use the ROS arm bridge with mandatory
confirmation. Home setting and `arm.plan_to_pose` remain unsupported.
Optional mock pose-storage services return explicit
failure; pose save/list/get/remove always use the configured ROS services.

| Excel ID | Command | Additional payload | Immediate response | Effect |
| --- | --- | --- | --- | --- |
| — | `teleoperation.enable` | — | `ack`, with `accepted: true/false`. | Enables the teleoperation session if the robot's state and safety conditions allow it; it can then accept deadman and jog commands. It has no equivalent H2B ID in the Excel spreadsheet. |
| H2B-001 | `teleoperation.disable` | — | `ack`, with `accepted: true/false`. | Disables teleoperation, revokes deadman authorization, and stops any active jog. |
| H2B-005 | `teleoperation.set_mode` | `mode: string` | `ack`, with `accepted: true/false`. | Changes the teleoperation mode used to interpret subsequent commands. |
| — | `teleoperation.set_reference_frame` | `mode: "cartesian_tcp" \| "cartesian_base"`, `frame_id: string` | `ack`, with `accepted: true/false`; success returns the selected mode and frame. | In real mode, updates the Servo `ee_frame_id` (TCP) or `planning_frame_id` (base) ROS parameter. Requires deadman released, freedrive inactive, and no active jog; the Servo applies the change in its next control-loop update. |
| H2B-006 | `teleoperation.set_speed` | `percentage: number` | `ack`, with `accepted: true/false`. | Updates the maximum speed limit applicable to teleoperation movements. |
| H2B-008, H2B-015 | `arm.plan_to_joint_configuration` and explicit goal formats below | Target and optional operation ID. | `ack` with operation/trajectory IDs. | Plans once and waits for confirmation; `arm.plan_to_pose` remains unsupported. |
| H2B-009 | `arm.confirm_plan`, `arm.execute_trajectory`, `arm.execute_pending_trajectory` | Exact `operation_id`, `trajectory_id`. | `ack`, then confirmation outcome. | Approves the cached plan; uploaded trajectories and ID-less execution are rejected. |
| — | `robot.model.get` | — | `ack` with the manifest in `result`. | Describes the available URDF model and its assets without transferring their bytes. |
| — | `robot.model.download` | — | `ack` with the manifest in `result`, followed by `robot_model_chunk`. | Downloads the model ZIP in Base64 chunks. |
| — | `tf.lookup` | `reference_frame: string`, `observed_frame: string`, optional `continuous: boolean` (false), `timeout_sec: number` (5.0) | `ack` with `result.observation_id`. | Read-only TF action; emits `tf_transform` feedback/result. |
| — | `tf.cancel` | `observation_id: string` | `ack`, with `accepted: true/false`. | Requests cancellation of this connection's observation, including pending goals. |
| — | `arm.save_pose` | `pose_name: string` | `ack` with `result.save_id` if accepted. | Captures the current arm pose via `database_pose_manager`; emits `pose_saved`. Also available as `poses.save`. |
| H2B-010 | `poses.list`, `poses.get`, `poses.remove`, `poses.save`, `poses.execute` | Depends on the operation; saved-pose commands require `pose_name: string` | Storage operations return an ID then a completion event; execution returns operation/trajectory IDs. | `poses.execute` plans stored joints with ROS/ROS and waits for confirmation. |
| H2B-011 | `home.set` | `pose: object`, `frame_id: string` | Rejected: `unsupported_command`. | Not implemented. |
| H2B-014 | `operation.cancel`, `arm.cancel_plan` | Exact `operation_id`, `trajectory_id`. | `ack`, then cancellation outcome and terminal action result. | Discards pending plans or requests queued/active trajectory stopping. |

See the [TF manager documentation](../../../hmi_tfs_manager/README.md)
for the `tf_transform` schema, correlation, broadcasts, disconnect cancellation,
error codes and timeout semantics. Positions are observed-frame coordinates in
the reference frame; TF lookup timeout does not enforce transform freshness.

### Approved arm goals

All goal formats use `manipulation_msgs/action/MoveToUniversalGoal` at
`arm_goals.move_action_name`, default
`/robot/arm/move_arm_universal_interface/move_to_universal_goal`.

| Command | Target fields |
| --- | --- |
| `arm.plan_to_named_pose`, `poses.execute` | `pose_name`: stored joint representation; omitted `pose_type` defaults to `JOINTS` |
| `arm.plan_to_joint_configuration` | `positions`: exactly six finite joint positions |
| `arm.plan_to_cartesian_quaternion` | `position: {x,y,z}`, `orientation: {x,y,z,w}` |
| `arm.plan_to_cartesian_rpy` | `position: {x,y,z}`, `rotation: {roll,pitch,yaw}` |
| `arm.plan_to_cartesian_euler_xyz` | `position: {x,y,z}`, `rotation: {x,y,z}` |

Optional common fields are `operation_id`, `velocity`, `acceleration`,
`planner_type`, `execution_type`, and paired `start_pose_name`/`start_pose_type`.
Velocity/acceleration default to `arm_goals.default_velocity` and
`arm_goals.default_acceleration` (both `0.2`, in rad/s and rad/s squared).
ROS joint-space planning scales these using configured joint limits. Joint order
matches stored poses; the backend does not permute positions. Cartesian values
use the planner's configured reference frame/TCP, metres and radians, with no
backend TF conversion. Euler XYZ retains the universal interface's
`tf2::Quaternion::setEuler(x,y,z)` convention, not an assumed RPY alias.
Quaternion normalization is owned by the universal interface.

Planner/execution selections default independently to `ROS`. Other combinations,
non-joint named representations, attempts to disable execution approval,
ambiguous targets, unsupported fields/frame overrides, invalid numbers and zero
quaternions are rejected explicitly. Named goals forward the name; the universal
interface reads stored joints. Missing joints fail rather than falling back to
Cartesian data.

Start `arm.trajectory_deadman` on the same connection **before** submitting any
goal, then maintain it throughout planning, review and execution (see below).

```json
{"type":"command","request_id":"plan-1","payload":{"name":"arm.plan_to_named_pose","pose_name":"inspection_home"}}
{"type":"ack","request_id":"plan-1","timestamp":0.0,"payload":{"name":"arm.plan_to_named_pose","accepted":true,"result":{"operation_id":"operation-uuid","trajectory_id":"action-goal-uuid"}}}
```

Acceptance confirms local dispatch, not ROS goal acceptance or planning success.
The `trajectory_id` is the UUID generated for the universal action; it cannot
be supplied/replaced by the client. At most one backend approval workflow is
active. Events may arrive before an ack, so clients must retain/correlate them.

`planned_trajectory` broadcasts follow the reliable transient-local
`ArmTrajectoryPreview` topic at `arm_goals.preview_topic_name`. Payload fields:

- `operation_id`, `trajectory_id`, original planning `request_id`, `state`,
  and `approvable`.
- `display_trajectory`: the full ROS `DisplayTrajectory` represented as JSON,
  including `model_id`, `trajectory_start`, and the `trajectory` array. Robot
  trajectories retain joint and multi-DOF headers, names, points, velocities,
  accelerations, effort and exact `{sec,nanosec}` duration stamps.
- `trajectory`: the first robot trajectory's `joint_trajectory` projection for
  convenient joint playback, or null when cleared. It is preview data only.

`arm.get_planned_trajectory` with both exact IDs returns the same snapshot in
`ack.payload.result`; it does not plan. Newly connected clients receive current
previews. Unknown external retained previews have `operation_id: null` and
`approvable: false`; backend restart does not recover ownership of old actions.

Only a ready `WAITING_FOR_APPROVAL` plan is confirmable:

```json
{"type":"command","request_id":"confirm-1","payload":{"name":"arm.confirm_plan","operation_id":"operation-uuid","trajectory_id":"action-goal-uuid"}}
{"type":"command","request_id":"cancel-1","payload":{"name":"arm.cancel_plan","operation_id":"operation-uuid","trajectory_id":"action-goal-uuid"}}
```

Confirmation calls `ApproveArmTrajectory` at `arm_goals.approve_service_name`
with the displayed UUID. `arm.execute_trajectory` and
`arm.execute_pending_trajectory` are aliases requiring the same identifiers;
they cannot execute arbitrary client-uploaded trajectories. Confirmation cannot
change planner/execution selection. `arm_plan_confirmation` reports the service
outcome with IDs, confirmation `request_id`, `success`, `message`/`error`.
Approval acceptance is one-shot and does not imply movement succeeded.

`arm.cancel_plan` and `operation.cancel` request standard universal-action
cancellation, including goals awaiting acceptance. `arm_plan_cancellation`
reports cancellation acceptance or error with the cancellation request ID;
`final: false` means stopping is not yet confirmed. Before approval cancellation
discards the plan; after approval the manager removes queued requests or forwards
stopping to the controller. These commands are not emergency stops.

`operation_status` carries IDs, original planning `request_id`, `state`, `status`,
`final`, selected route/pose type, and terminal `success`/numeric `code`.
Phases are `SUBMITTING`, `PLANNING`, `WAITING_FOR_APPROVAL`, `QUEUED`, `EXECUTING`,
and `STOPPING`; uncertain outcomes may report `UNKNOWN`. Final statuses are
`succeeded`, `cancelled`, and `failed`. No progress percentage is inferred.
`FINISHED` clears the plan display, but only the action result establishes the
terminal outcome. Upstream result codes are preserved, including validation
failure `-81`, manager-wide abort `-83`, and unconfirmed stopping `-82`/`-108`.

All connected clients may cancel exact backend-owned IDs. Confirmation requires
a fresh trajectory heartbeat from the confirming connection and transfers
supervision to it. Losing the supervisor stops the workflow, as described below.
Shutdown requests cancellation but does not claim stop confirmation without a result.
Immediate errors include `invalid_arm_goal`, `arm_action_unavailable`,
`arm_goal_busy`, `duplicate_arm_operation`, `unknown_arm_plan`,
`arm_plan_not_approvable`, and `arm_execution_blocked`.
`arm_goals.response_timeout_sec` (5 seconds) bounds acceptance and service/cancel
responses, not planning/execution. A lost acceptance/result reserves the
workflow because stopping is unknown. Late acceptance is canceled. An approval
timeout requests cancellation because motion may already have started; do not
retry approval or assume the robot stayed still.

### Trajectory deadman

```json
{"type":"command","payload":{"name":"arm.trajectory_deadman","active":true}}
{"type":"command","payload":{"name":"arm.trajectory_deadman","active":false}}
```

- Send `active: true` at **10 Hz**, before goal submission and until the terminal
  action result, including waiting for acceptance, planning, review and queueing.
  `active` must be a boolean; no other payload fields except `name` are allowed.
- Accepted heartbeats have **no ack**; invalid/rejected heartbeats produce
  `error`. They require a WebSocket connection. Missing/inactive/stale
  authorization rejects planning or confirmation with `trajectory_deadman_required`.
- Freshness uses backend monotonic receipt time. A gap **greater than**
  `command_timeout_sec` (default **0.5 seconds**, shared with teleoperation)
  expires authorization. The steady-clock watchdog checks at
  `min(0.05, command_timeout_sec / 5)` seconds, even if ROS simulation time stops.
  WebSocket ping/pong and client timestamps cannot renew authorization.
- This endpoint and `teleoperation.deadman` are independent; neither renews
  the other. Trajectory supervision does not require teleoperation enable.
- The submitting connection supervises immediately. A different connection
  must establish its own heartbeat before confirming; successful approval
  dispatch atomically transfers supervision. Keep both connections alive
  until handover. Synchronous dispatch failure retains the original supervisor;
  after dispatch, the new supervisor remains responsible even while approval
  acceptance is uncertain.
- Supervisor expiry, `active: false`, or disconnect invokes the **same
  manager-wide stop as `arm.abort_execution`**. Local approvals are invalidated,
  local goals are canceled, and new workflows are locally blocked before ROS
  dispatch. Idle/unrelated clients cannot stop another workflow by releasing,
  disconnecting or expiring. Independent ROS goals are not supervised, but the
  manager-wide stop intentionally also affects them.
- Heartbeat recovery never resumes an aborted plan. Verify stopping, explicitly
  resume, then establish a fresh heartbeat and submit/plan/confirm a **new goal**.
  Terminal action results disarm supervision. Reconnecting does not inherit it.
- The ownerless ROS JSON command topic cannot submit goals or confirm plans.
  Queries, cancellation, abort and explicit resume remain available there.
  Native ROS clients of the universal interface are unchanged.

`trajectory_deadman_status` is broadcast on authorization/ownership changes,
expiry and completion, not every heartbeat; a snapshot is sent on connection.
Its payload contains `operation_id`/`trajectory_id` (null when unbound), `active`,
`reason`, `timeout_sec`, `stop_requested`, and `abort_id` (null unless requesting
a stop, otherwise matching the abort feedback/results). This is a shared observation,
not proof that the receiving client owns authorization. Reasons include
`active`, `released`, `goal_submitted`, `confirmation_supervisor`,
`trajectory_deadman_timeout`, `trajectory_deadman_released`,
`trajectory_deadman_disconnected`, `operation_finished`, and
`resume_requires_fresh_heartbeat`.

This backend-only watchdog is **not safety-rated or an emergency stop**.
Backend/host failure, executor starvation or ROS communication loss can prevent
it requesting a stop. Use an independent hardware/controller watchdog when
those failures must also stop motion. Watchdog expiry is not confirmed stopping;
continue following action/abort outcomes.

### Arm-wide abort and resume

```json
{"type":"command","request_id":"abort-1","payload":{"name":"arm.abort_execution"}}
{"type":"command","request_id":"resume-1","payload":{"name":"arm.resume_execution","operator_verified_stop":true}}
```

Abort calls `AbortArmTrajectories` at `arm_goals.abort_action_name`, default
`/robot/arm/manipulation_handle/abort_arm_trajectories`. The ack returns
`result.abort_id`; `arm_execution_aborted` reports that ID, request ID, success,
final flag, manager error code/message, `execution_blocked`, and
`affected_trajectory_ids` (manager action UUIDs, not universal action UUIDs).
The backend also requests cancellation of its own pending approval workflow.
`arm_execution_status` forwards manager feedback with `abort_id`, request ID,
`state` (such as `STOPPING`) and `final: false`.
Abort feedback/results also contain `reasons`, including `operator_abort` or
the trajectory deadman trigger. Automatic stops have no invented request ID.
The Abort button must send `arm.abort_execution`, not release another client's
deadman; Abort works from any client without heartbeat authorization.

Local cancellation and blocking still happen if the manager is unavailable.
Known-unsent/rejected aborts and failed local cancellations are retried on a
bounded cadence. Unknown abort acceptance is retained, not duplicated;
`arm_abort_unconfirmed` means stopping remains unconfirmed.

The manager targets all active/queued ROS trajectories it owns, including
requests from other ROS clients and legacy unvalidated requests. New dispatches
are blocked until explicit resume. Aborted queued trajectories are not replayed.
Direct controller goals and already running URScript movements are not stopped;
queued URScript requests remain blocked. Abort success requires the manager's
terminal outcome and confirmed controller stopping. Unconfirmed outcomes remain
errors and keep dispatch blocked. A lost abort response is not proof of stopping.

Resume calls `std_srvs/Trigger` at `arm_goals.resume_service_name`, default
`/robot/arm/manipulation_handle/resume_execution`. The ack returns
`result.resume_id`; `arm_execution_resumed` reports that ID, request ID, success,
and message/error. It is rejected while abort, resume, or a local workflow is
pending. A resume timeout reasserts the manager-wide stop and keeps new goals
blocked. After the reasserted abort reaches a terminal outcome, resume may be
retried only after verifying the robot stopped. A late response from the timed-out
resume is stale and triggers another stop instead of clearing a newer block.
The operator must verify stopping before setting `operator_verified_stop: true`;
this flag is an acknowledgement, not authentication or a hardware stop
measurement.

Start the planner, universal interface, execution manager and controllers
separately; named goals additionally require pose storage. No mock manipulation
features are added. Interface parameters must be fully qualified; timeouts and
default speeds must be positive and finite. Restrict network/ROS access to
motion-control commands; there is no built-in authentication/TLS.

### Database pose capture

`poses.save` calls `manipulation_msgs/srv/SavePose` at
`pose_saving.service_name` (default
`/robot/arm/database_pose_manager/save_arm_pose`). `arm.save_pose` calls the same
service.
Supply a non-empty `pose_name`; it is forwarded unchanged as the service's
`name`. The manager captures current joint states, TF and the UR TCP pose.
Client-supplied pose coordinates are not used. No motion is commanded.

```json
{"type":"command","request_id":"save-1","payload":{"name":"poses.save","pose_name":"inspection_home"}}
```

```json
{"type":"ack","request_id":"save-1","timestamp":0.0,"payload":{"name":"poses.save","accepted":true,"result":{"save_id":"capture-uuid"}}}
```

Acceptance only confirms dispatch. Completion is broadcast to connected clients
and published on `/centauro/hmi/events`. Correlate using the IDs inside the
event payload; the event envelope's `request_id` is null:

```json
{"type":"pose_saved","timestamp":0.0,"request_id":null,"payload":{"save_id":"capture-uuid","request_id":"save-1","pose_name":"inspection_home","success":true}}
```

Service response `success == 1` is success; other values or exceptions produce
`success: false` with `error: {"code":"pose_saving_failed","message":"..."}`.
Immediate rejections use `accepted: false` and an `error` object with code
`invalid_pose_name`, `pose_saving_unavailable`, or `pose_saving_busy`.
Only one save may be pending per backend. These requests do not require
teleoperation enable or deadman, and disconnecting does not cancel a save.

If the response does not arrive within `pose_saving.timeout_sec` (default
30 seconds), a single failure event uses `pose_saving_timeout`; late responses
are ignored. This is not a storage rollback or ROS service cancellation. The
manager may still save the pose, so inspect storage before retrying.
Run the manager, pose saver, external TCP-pose provider, joint-state publisher
and TF sources separately; the backend does not start them.

### Database pose listing

`poses.list` calls `manipulation_msgs/srv/GetListOfPoses` at
`pose_saving.list_service_name` (default `/robot/pose_saver/list_poses_names`).
No additional payload fields are needed:

```json
{"type":"command","request_id":"list-1","payload":{"name":"poses.list"}}
```

```json
{"type":"ack","request_id":"list-1","timestamp":0.0,"payload":{"name":"poses.list","accepted":true,"result":{"list_id":"list-uuid"}}}
```

On completion, the backend broadcasts `poses_list` and publishes it on
`/centauro/hmi/events`. Correlate using the IDs in the payload:

```json
{"type":"poses_list","timestamp":0.0,"request_id":null,"payload":{"list_id":"list-uuid","request_id":"list-1","success":true,"names":["home","inspection"],"message":"Loaded"}}
```

`names` contains the service's saved pose names, not pose coordinates or joint
states. The saver returns sorted, deduplicated names; `names: []` with
`success: true` is a valid empty database. `message` preserves the service's
message. Service failure or an exception produces `success: false`, `names: []`,
and an `error` object with code `pose_listing_failed`.

Immediate rejections use `accepted: false` with `pose_listing_unavailable` or
`pose_listing_busy`. At most one list request may be pending per backend;
listing and pose saving can run independently. A response timeout uses
`pose_saving.timeout_sec` (default 30 seconds) and emits one failure event with
`pose_listing_timeout`; late responses are ignored and a new list request may
be sent. Disconnecting does not cancel the query.

Every command fetches a fresh list; no polling or automatic loading occurs.
Only the pose saver must be running, not the capture manager or TCP-pose
provider. Listing does not move the robot or require teleoperation/deadman.
An enabled mock placeholder responds with failure.

### Database pose retrieval and removal

`poses.get` calls `manipulation_msgs/srv/GetPose` at
`pose_saving.get_service_name` (default `/robot/pose_saver/get_pose`).
`poses.remove` calls `manipulation_msgs/srv/RemovePose` at
`pose_saving.remove_service_name` (default `/robot/pose_saver/remove_pose`).
Both commands require a non-empty `pose_name` and first return an ack containing
`get_id` or `remove_id` after dispatch:

```json
{"type":"command","request_id":"get-1","payload":{"name":"poses.get","pose_name":"inspection_home"}}
{"type":"ack","request_id":"get-1","timestamp":0.0,"payload":{"name":"poses.get","accepted":true,"result":{"get_id":"get-uuid"}}}
```

The final `pose_retrieved` event carries the original request ID, the pose name,
the saver message, and the saved components. The transform is split into
translation and quaternion rotation; RPY and joint-state fields retain their
ROS names and are represented as JSON values:

```json
{"type":"pose_retrieved","timestamp":0.0,"request_id":null,"payload":{"get_id":"get-uuid","request_id":"get-1","pose_name":"inspection_home","success":true,"message":"Pose retrieved","pose":{"tf_pose":{"translation":{"x":0.4,"y":0.0,"z":0.5},"rotation":{"x":0.0,"y":0.0,"z":0.0,"w":1.0}},"rpy_pose":{"x":0.4,"y":0.0,"z":0.5,"roll":0.0,"pitch":0.0,"yaw":0.0},"joint_pose":{"header":{"stamp":{"sec":0,"nanosec":0},"frame_id":""},"name":["joint_a"],"position":[0.1],"velocity":[],"effort":[]}}}}
```

`pose_retrieved.success: false` includes `error.code: "pose_retrieval_failed"`;
an absent record is reported by the saver as failure. A timeout uses
`pose_retrieval_timeout`. Retrieval does not move the robot.

Removal returns an ack with `remove_id`, then a `pose_removed` event:

```json
{"type":"command","request_id":"remove-1","payload":{"name":"poses.remove","pose_name":"inspection_home"}}
{"type":"ack","request_id":"remove-1","timestamp":0.0,"payload":{"name":"poses.remove","accepted":true,"result":{"remove_id":"remove-uuid"}}}
{"type":"pose_removed","timestamp":0.0,"request_id":null,"payload":{"remove_id":"remove-uuid","request_id":"remove-1","pose_name":"inspection_home","success":true,"message":"Pose removed"}}
```

Removal failures use `pose_removal_failed`; timeouts use
`pose_removal_timeout`. Service unavailability and concurrent operations are
rejected in the immediate ack. Each operation has one pending request per
backend and uses `pose_saving.timeout_sec`. An enabled mock placeholder reports
failure. A
removal timeout stops waiting but does not cancel the saver operation; check the
pose list before retrying, because the pose may already have been deleted.

### Periodic commands

Commands in this section do not generate an `ack` when accepted. The
backend only responds with `error` if it cannot process them.

| Excel ID | Command | Additional payload | Send frequency | Effect | When messages stop |
| --- | --- | --- | --- | --- | --- |
| H2B-002 | `teleoperation.deadman` | `active: boolean` | **10 Hz** recommended; the interval must always be less than `0.5 s`. | Maintains the operator's motion authorization while `active` is `true`. | After `0.5 s` by default, revokes authorization, stops motion, and emits `teleoperation_status` with `active: false` and `reason: "deadman_timeout"`. |
| — | `arm.trajectory_deadman` | `active: boolean` | **10 Hz**, from before goal submission until terminal result. | Authorizes only this connection's approved arm workflow, separately from teleoperation. | Supervisor expiry, release or disconnect requests manager-wide abort and blocks execution until explicit resume. |
| H2B-003 | `arm.joint_jog` | `velocities: [v0, v1, v2, v3, v4, v5]` | **10 Hz** while moving. | Requests velocities for each joint, subject to limits and safety constraints. | After `0.5 s` by default, sets joint velocities to zero. The session and deadman remain active if deadman messages continue to arrive. |
| H2B-004 | `arm.cartesian_jog` | `frame_id: string`, `twist: {"linear": [x, y, z], "angular": [rx, ry, rz]}` | **10 Hz** while moving. | Requests a Cartesian velocity relative to the selected TCP or base frame. Use `teleoperation.set_reference_frame` to change those frame names; the requested frame must match one of the selected frames. | After `0.5 s` by default, sets velocities to zero. The session and deadman remain active if deadman messages continue to arrive. |
| — | `base.joystick` | `twist: {"linear": [x, y, 0], "angular": [0, 0, yaw]}` | Periodically while controlling the base; interval must remain below `command_timeout_sec`. | Scales normalized planar axes and publishes `geometry_msgs/Twist` to `/robot/pad_teleop/cmd_vel` at `base_cmd_vel_hz` (100 Hz by default). | Publishes zero velocity; a separately enabled mock base holds its last pose. |
| H2B-007 | `teleoperation.freedrive` | `active: boolean` | **10 Hz** while `active` is `true`; the interval must always be less than `0.5 s`. | Keeps freedrive active while the periodic command continues to arrive and `active` is `true`. | After `0.5 s` by default, disables freedrive and emits `teleoperation_status` with `freedrive: false` and `reason: "freedrive_timeout"`. |
| — | `arm.cartesian_target` | `pose: {"position": [x, y, z], "orientation": [qx, qy, qz, qw]}`, optional `frame_id: string` (default `ik.base_frame`) | Periodically while following; interval must remain below `command_timeout_sec`. | Broadcasts the pose as TF `ik.target_frame` and keeps a continuous goal on the `cartesian_kinematics_for_hmi_teleoperation` IK action server. IK solutions are streamed back as `ik_solution`. Does not move the robot. | After `0.5 s` by default, cancels the IK goal; a final `ik_solution` is emitted. |
| — | `arm.cartesian_target.reset` | None | Once per reset request. | Snapshots `ik.tcp_frame` in `ik.base_frame`, broadcasts that pose as `ik.target_frame`, and starts or updates the continuous IK goal. Emits `cartesian_target_reset` when the snapshot and target update complete. Does not move the robot. | The IK goal is canceled after `command_timeout_sec` unless fresh Cartesian target commands arrive. |

Set a reference frame in real mode with a one-shot command. Valid frame names
are non-empty and contain neither whitespace nor a leading slash. The named
frame must also be available in TF to MoveIt Servo.

```json
{
  "type": "command",
  "request_id": "frame-001",
  "payload": {
    "name": "teleoperation.set_reference_frame",
    "mode": "cartesian_tcp",
    "frame_id": "robot_arm_tool0"
  }
}
```

Use `"mode": "cartesian_base"` to update `planning_frame_id` instead. These
requests update the running Servo node's ROS parameter; they do not rewrite
the startup YAML file. The update is rejected while deadman, freedrive, or a jog is active, and the
acknowledgement is sent after the ROS parameter service
accepts it.

Joint jog example:

```json
{
  "type": "command",
  "request_id": "jog-001",
  "payload": {
    "name": "arm.joint_jog",
    "velocities": [0.3, 0.0, 0.0, 0.0, 0.0, 0.0]
  }
}
```

Base joystick example (axis values are normalized to `[-1, 1]`):

```json
{
  "type": "command",
  "payload": {
    "name": "base.joystick",
    "twist": {
      "linear": [0.5, -0.25, 0.0],
      "angular": [0.0, 0.0, 0.4]
    }
  }
}
```

With the default PS4/PS5 pad configuration, this converts to
`linear.x = 0.5 m/s`, `linear.y = -0.25 m/s`, and `angular.z = 0.6 rad/s`.
Limits are loaded from `<pad_model>.yaml` in the package and directory selected
by `robot.pad_config_package` and `robot.pad_config_directory` (by default
`robot_bringup/config/base/pad`);
linear z and angular x/y must be zero. The backend republishes the
latest command at 100 Hz and publishes zero after `command_timeout_sec` without
a fresh joystick message. An independently enabled mock base can integrate the
command and broadcast `base_link -> sim_base`. Base control is independent of arm
enable, deadman, freedrive, and speed percentage.

## Backend → HMI messages

Messages emitted by the backend use the same JSON envelope
(`type`, `timestamp`, optional `request_id`, and `payload`).

| Excel ID | Message | Pattern | Minimum content |
| --- | --- | --- | --- |
| — | `ack` | Immediate response to non-periodic commands. | `name`, `accepted: boolean`; `operation_id` when applicable; optional `result` to return query data; optional `error` when `accepted` is `false`. Confirms receipt and the outcome of the request, not completion of an operation. It is part of the WebSocket envelope and has no separate row in the Excel spreadsheet. |
| — | `error` | Envelope error or a periodic command that cannot be processed. | `code`, `message`, and `name` when known. It is part of the WebSocket envelope and has no separate row in the Excel spreadsheet. |
| — | `teleoperation_status` | When teleoperation starts, ends, or its effective state changes. | `enabled`, `active`, `deadman`, `freedrive`, `mode`, `speed_percentage`, safety state, and `reason`. The Excel spreadsheet does not define a specific equivalent B2H message. |
| — | `trajectory_deadman_status` | On connection and trajectory authorization/ownership changes. | `operation_id`, `trajectory_id`, `active`, `reason`, `timeout_sec`, `stop_requested`, `abort_id`; see trajectory deadman section. |
| B2H-001, B2H-002 | `telemetry` | Periodic. | Joint feedback and effective teleoperation state. |
| — | `tf_frames` | On every connection and whenever the discovered frame list changes. | `frames`: sorted, unique TF frame names, including roots. |
| B2H-011 | `robot_status` | On change when ROS status is available. | Latest available `base_status`, `robot_mode`, `robot_program_running`, `safety_mode`, `tool_data`, `safety_module_status`, and `battery` fields; `battery_percentage` is copied from `battery.level`. |
| — | `robot_model_chunk` | After `robot.model.download`. | `model_id`, chunk number, total number of chunks, and Base64 ZIP data. |
| — | `ik_solution` | For each IK solution while `arm.cartesian_target` is active, plus one final message when the goal ends. | `final: boolean`, `joint_names` (ROS joint names), `positions`; non-final messages add `position_error` [m], `orientation_error` [rad], `joint_delta_norm`; final messages add `success` and `message`. |
| B2H-004 | `tool_camera` | Newest received ROS image per stream, at most once per telemetry tick. | `stream_id`, per-stream `sequence`, `topic`, `encoding: "base64"`, `format: "ros_image"`, raw pixel `data`, `image_encoding`, `width`, `height`, `step`, `is_bigendian`, and source `timestamp`. |

Telemetry `joint_names` contains `robot_arm_shoulder_pan_joint`,
`robot_arm_shoulder_lift_joint`, `robot_arm_elbow_joint`,
`robot_arm_wrist_1_joint`, `robot_arm_wrist_2_joint`, and
`robot_arm_wrist_3_joint`, in that order. Positions and velocities follow the
same order. The backend's `/joint_states` output uses these names too, after
the first valid feedback sample.

`telemetry.payload.teleoperation.mode` and
`teleoperation_status.payload.mode` are updated from
`/robot/arm/servo/teleoperation_mode/state`. The ROS integer values map to
`cartesian_tcp` (`0`), `cartesian_base` (`1`), and `joint` (`2`); `-1` maps to
`unknown` until the first mode is selected. Telemetry carries the latest value
periodically, and `teleoperation_status` is emitted when the value changes.

### Robot model
Status fields preserve their ROS message structure rather than
being flattened. Read arm robot mode from `payload.robot_mode.mode`, whether the
external-control program is running from
`payload.robot_program_running.data`, and the UR arm safety mode from
`payload.safety_mode.mode`. Safety-module values are under
`payload.safety_module_status`, including `operation_mode`, `safety_mode`,
`emergency_stop`, `safety_stop`, `current_speed`, `laser_mode`, and
`laser_status`. The two `safety_mode` values are distinct: the top-level one is
the UR arm's numeric mode; the nested one is the safety module's string mode.
Values are the latest received samples and can have different update times;
fields are absent until their topics have delivered a sample.

### Available TF frames

The backend subscribes to `/tf` and `/tf_static`, including latched
static transforms from publishers that started before the backend. Every
connection (including reconnects) receives the current frame list:

```json
{"type":"tf_frames","timestamp":1730000001.0,"payload":{"frames":["base_link","sim_base","tool0"]}}
```

The list is sorted and deduplicated and includes both parent/root and child
names across all discovered TF trees. Changes are broadcast to all clients at
most once per `telemetry_hz` tick; pose updates alone do not resend the list.
Before any TF is received, `frames` is `[]`. This is discovery of the ROS TF
buffer, not a list synthesized from the robot model, and contains no transform
poses. Mock arm frames require a TF publisher such as the mock visualization
launch; the standalone mock base's `sim_base` TF is discovered in the same way.
Frame names remain known to the buffer even after a publisher stops; inclusion
does not guarantee a fresh transform or connectivity to another listed frame.

### Robot model

If a robot description has arrived, the backend sends it on every connection
(including reconnects):

```json
{"type":"robot_description","timestamp":1730000001.0,"payload":{"topic":"/robot/robot_description","data":"<?xml version=\"1.0\"?><robot name=\"rbkairos_plus\">...</robot>"}}
```

The backend subscribes to the robot's description on `robot.description_topic` (default
`/robot/robot_description`), rather than publishing its own. New connections
receive the latest description if it has arrived; existing connections are not
sent updates. The XML uses ROS `package://` asset URIs; use the download below
for a portable copy with meshes and textures.

`robot.model.get` returns only the model manifest. The HMI can
compare `model_id` and `sha256` against its cache before requesting a download:

```json
{"type":"command","request_id":"model-001","payload":{"name":"robot.model.get"}}
```

The result contains `model_id`, `format: "urdf-zip"`, `root_file`, `size`,
`sha256`, `chunk_size`, and the `assets` list, with the size and SHA-256 of each
included file. Requests before the description arrives receive
an `ack` with `accepted: false` and error code `robot_model_unavailable`; retry
after the description is published. Invalid descriptions or missing local
asset packages produce `robot_model_error`.

To download it:

```json
{"type":"command","request_id":"model-002","payload":{"name":"robot.model.download"}}
```

The backend first responds with an `ack` whose `result` contains the manifest,
then sends a sequence of `robot_model_chunk` messages over the same
connection. Each chunk has a zero-based `sequence`, `total`, and Base64-encoded
`data`. The HMI must concatenate the chunks in order, validate
the overall SHA-256, and extract the ZIP. The ZIP contains `robot.urdf` and
`meshes/` with relative paths. The optional mock description publisher uses the
RB-KAIROS+ Xacro; its arm motion remains a simplified simulation.

The maximum ZIP size and chunk size are configured using
`robot_model_max_size_bytes` and `robot_model_chunk_size`, respectively.

## Message examples

The following examples show the complete envelope and representative
values. The `timestamp` and `request_id` values are illustrative.

### HMI → backend

The HMI sends messages with `type: "command"`; the specific command is given in
`payload.name`. The following commands generate an immediate response from the backend.

#### `teleoperation.enable`

Request:

```json
{"type":"command","request_id":"req-001","timestamp":1730000000.0,"payload":{"name":"teleoperation.enable"}}
```

Response:

```json
{"type":"ack","request_id":"req-001","timestamp":1730000000.01,"payload":{"name":"teleoperation.enable","accepted":true}}
```

#### `teleoperation.disable`

Request:

```json
{"type":"command","request_id":"req-002","timestamp":1730000000.1,"payload":{"name":"teleoperation.disable"}}
```

Response:

```json
{"type":"ack","request_id":"req-002","timestamp":1730000000.11,"payload":{"name":"teleoperation.disable","accepted":true}}
```

#### `teleoperation.set_mode`

Request:

```json
{"type":"command","request_id":"req-003","timestamp":1730000000.2,"payload":{"name":"teleoperation.set_mode","mode":"joint"}}
```

Response:

```json
{"type":"ack","request_id":"req-003","timestamp":1730000000.21,"payload":{"name":"teleoperation.set_mode","accepted":true}}
```

#### `teleoperation.set_speed`

Request:

```json
{"type":"command","request_id":"req-004","timestamp":1730000000.3,"payload":{"name":"teleoperation.set_speed","percentage":25.0}}
```

Response:

```json
{"type":"ack","request_id":"req-004","timestamp":1730000000.31,"payload":{"name":"teleoperation.set_speed","accepted":true}}
```

#### Unsupported planning and execution

Planning, trajectory execution, operation cancellation, pose execution and
home-setting return an `ack` with `accepted: false` and error code
`unsupported_command`. See the database pose sections above for supported
service-backed save, list, get and remove requests.

### Periodic HMI → backend messages

The HMI must send these messages repeatedly for as long as it needs to keep the
state or motion active.

#### `teleoperation.deadman`

Request:

```json
{"type":"command","request_id":"hb-001","timestamp":1730000001.0,"payload":{"name":"teleoperation.deadman","active":true}}
```

Immediate response: none. Deadman messages must be sent periodically; if the
timeout expires, the backend publishes `teleoperation_status` with
`reason: "deadman_timeout"`.

#### `arm.joint_jog`

Request:

```json
{"type":"command","request_id":"jog-001","timestamp":1730000001.0,"payload":{"name":"arm.joint_jog","velocities":[0.3,0.0,0.0,0.0,0.0,0.0]}}
```

Immediate response: none. Jog messages must be sent periodically; if the
timeout expires, the backend sets velocities to zero and reflects this in `telemetry`.

#### `arm.cartesian_jog`

Request:

```json
{"type":"command","request_id":"jog-002","timestamp":1730000001.0,"payload":{"name":"arm.cartesian_jog","frame_id":"base_link","twist":{"linear":[0.05,0.0,0.0],"angular":[0.0,0.0,0.0]}}}
```

Immediate response: none. Jog messages must be sent periodically; if the
timeout expires, the backend sets velocities to zero and reflects this in `telemetry`.

#### `arm.cartesian_target`

Request:

```json
{"type":"command","request_id":"ik-001","timestamp":1730000001.0,"payload":{"name":"arm.cartesian_target","frame_id":"robot_arm_base_link","pose":{"position":[0.4,0.0,0.5],"orientation":[0.0,1.0,0.0,0.0]}}}
```

Immediate response: none. The backend streams `ik_solution` messages:

```json
{"type":"ik_solution","timestamp":1730000001.02,"request_id":null,"payload":{"final":false,"joint_names":["robot_arm_shoulder_pan_joint","robot_arm_shoulder_lift_joint","robot_arm_elbow_joint","robot_arm_wrist_1_joint","robot_arm_wrist_2_joint","robot_arm_wrist_3_joint"],"positions":[0.0,-1.2,1.4,-1.8,-1.57,0.0],"position_error":0.0001,"orientation_error":0.0002,"joint_delta_norm":0.003}}
```

#### `arm.cartesian_target.reset`

Request:

```json
{"type":"command","request_id":"ik-reset-001","payload":{"name":"arm.cartesian_target.reset"}}
```

The immediate `ack` confirms that the TCP transform lookup was started. On completion,
the backend emits `cartesian_target_reset` with `final`, `success`, `frame_id`, and,
on success, the captured `position` and `orientation`. The request ID is included in
the event payload for correlation. An IK-unavailable or transform lookup failure is
reported as `success: false` with a `message`.

#### `teleoperation.freedrive`

Request to enable:

```json
{"type":"command","request_id":"fd-001","timestamp":1730000001.0,"payload":{"name":"teleoperation.freedrive","active":true}}
```

Immediate response: none. The command must be sent periodically; if the
timeout expires, the backend disables freedrive and publishes `teleoperation_status` with
`reason: "freedrive_timeout"`.

Request to disable:

```json
{"type":"command","request_id":"fd-002","timestamp":1730000001.1,"payload":{"name":"teleoperation.freedrive","active":false}}
```

Immediate response: none; freedrive is disabled.

### Messages received by the HMI ← backend

Acknowledgment of an accepted command:

```json
{"type":"ack","request_id":"req-001","timestamp":1730000000.01,"payload":{"name":"teleoperation.enable","accepted":true}}
```

Rejection of a command for an unavailable operation:

```json
{"type":"ack","request_id":"req-006","timestamp":1730000000.51,"payload":{"name":"arm.execute_trajectory","accepted":false,"error":{"code":"unsupported_command","message":"arm.execute_trajectory is not supported by the teleoperation node"}}}
```

Effective teleoperation state, emitted on change or when a watchdog expires:

```json
{"type":"teleoperation_status","timestamp":1730000001.05,"payload":{"enabled":true,"active":true,"deadman":true,"freedrive":true,"mode":"joint","speed_percentage":25.0,"safety":"ok","reason":"freedrive_active"}}
```

Joint and session telemetry (example):

```json
{"type":"telemetry","timestamp":1730000001.05,"payload":{"joint_names":["robot_arm_shoulder_pan_joint","robot_arm_shoulder_lift_joint","robot_arm_elbow_joint","robot_arm_wrist_1_joint","robot_arm_wrist_2_joint","robot_arm_wrist_3_joint"],"positions":[0.0,-1.57,0.0,-1.57,0.0,0.0],"velocities":[0.0,0.0,0.0,0.0,0.0,0.0],"teleoperation":{"enabled":true,"active":true,"deadman":true,"freedrive":true,"mode":"joint","speed_percentage":25.0}}}
```

Base64-encoded raw ROS camera image (one RGB8 pixel for illustration):

```json
{"type":"tool_camera","timestamp":1730000001.1,"payload":{"stream_id":"front_camera","sequence":42,"topic":"/robot/front_rgbd_camera/color/image_raw","encoding":"base64","format":"ros_image","data":"AAH/","image_encoding":"rgb8","width":1,"height":1,"step":3,"is_bigendian":false,"timestamp":{"sec":1730000001,"nanosec":100000000}}}
```

`data` contains raw pixels, not a PNG/JPEG file. Use `image_encoding`, `step`,
and byte order to render them. Frames received between telemetry ticks are
replaced by the latest frame; no message is sent without a new image.
The standalone mock can replay a camera bag on the configured ROS image topic;
source timestamps reset when that bag loops, while sequence numbers continue
increasing. The WebSocket launch also starts a separate WebRTC server on port
8081 for the configured front camera.

## Pending Excel mappings

The `Arquitectura HMI - Backend` sheet in the Excel spreadsheet contains messages
that are not yet described as WebSocket messages in this contract:

| Excel ID | Reference interface / message | Status in this contract |
| --- | --- | --- |
| H2B-012 | `/robot/arm/sequence_control` | A command to start, pause, resume, and cancel sequences is missing. |
| B2H-003 | Sensor data for 3D visualization | A message/stream for scene data, depth, and additional sensors is missing. |
| B2H-005 | Video metadata / overlays | A message/stream for detections, references, distances, and zones for overlays is missing. |

`teleoperation.enable` corresponds to H2B-013 and `operation.cancel` to H2B-014
in the Excel spreadsheet.

Periodic commands (`teleoperation.deadman`, `arm.trajectory_deadman`, `arm.joint_jog`,
`arm.cartesian_jog`, and `teleoperation.freedrive`) do not generate an `ack` when
accepted. The HMI must use
`telemetry`, `constraints`, `teleoperation_status`, and `trajectory_deadman_status` to determine the
effective state. The backend only responds with `error` if it cannot accept one of
these commands.

## Frequencies and watchdogs

Default values:

| Item | Frequency or duration |
| --- | --- |
| Backend → HMI telemetry and streams | `telemetry_hz: 20 Hz` (every 50 ms) |
| Telemetry and operation status | `20 Hz` while an operation is active |
| Teleoperation and trajectory deadman timeout | `command_timeout_sec: 0.5 s` |
| Jog timeout | `0.5 s` |
| Freedrive timeout | `0.5 s` |
| Recommended deadman and jog frequency | `10 Hz` (every 100 ms) |
| Incoming-message log summary | `log_stats_period_sec: 5 s` |

On each `telemetry_hz` cycle, the WebSocket emits four messages:

- `telemetry`: joints, velocities, and teleoperation state.
- `constraints`: active constraints and maximum speed percentage.
- `robot_status`: overall robot status.
- `tool_camera`: tool camera image or stream, using the encoding negotiated for the deployment.

### Teleoperation deadman rule

For manual jogging, the HMI must continuously send `teleoperation.deadman`
with `active: true` **and** the jog command. To use freedrive, it must
also continuously send `teleoperation.freedrive` with `active: true`. Each
command has an independent watchdog. The example script uses 10 Hz, giving an interval
shorter than the configured timeout of 0.5 s.

If no `teleoperation.deadman` with `active: true` arrives within the configured
timeout, the backend:

1. Deactivates the deadman.
2. Sets joint velocities to zero.
3. Publishes `telemetry.teleoperation.active: false` on the next cycle.

WebSocket disconnection produces the same result when that timeout expires,
because deadman messages stop arriving. The actual stop must also be
enforced by the robot's control and safety layer.

If deadman messages continue but `arm.joint_jog` or
`arm.cartesian_jog` messages stop arriving, velocities are set to zero when the same
timeout expires. The session remains enabled and the `deadman` field remains active;
the HMI must send periodic jog messages again to resume moving the arm.

### Freedrive rule

Freedrive remains active only while the backend periodically receives
`teleoperation.freedrive` with `active: true`. If the command stops arriving
for the configured timeout, the backend disables freedrive and publishes the
change in `teleoperation_status`. Sending `active: false` disables it
immediately.

### Missing backend → HMI publications

The backend publishes while it remains active. If the client receives no messages or
the connection closes, the backend neither retries nor retains a history. The HMI
should mark telemetry as stale if it receives no messages for
at least three publication periods (150 ms at the default frequency)
and disable its motion controls.
