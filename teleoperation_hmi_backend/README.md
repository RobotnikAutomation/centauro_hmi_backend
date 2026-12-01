# teleoperation_hmi_backend

ROS-facing teleoperation backend, independent of the WebSocket transport. It
uses the robotnik arm teleoperation interface and observes ROS state, images,
point clouds, robot description and TF. A transport calls the decoded command
API and subscribes to backend events; the WebSocket composition is provided
by the separate `teleoperation_websocket` package.

```bash
ros2 launch teleoperation_hmi_backend backend.launch.py
```

`config_file:=/absolute/path/backend.yaml` selects another configuration. The
launch starts the TF observation and Cartesian IK action servers and waits for
the configured `robot.teleoperation_node_name` parameter service before
starting the backend. The supplied configuration uses
`/robot/robot/arm_teleoperation_node`. A real teleoperation node or an enabled
standalone mock servo must provide that endpoint.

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

Set `mock_mode: true` in the backend parameters when running with standalone
mock providers to emit the mock `constraints` and synthetic `robot_status`
telemetry. It defaults to `false`, is read-only at startup, and does not start
mock providers. Leave it false for real-robot operation.

These resource parameters are required when starting the backend directly;
pass the supplied parameter file with `--ros-args --params-file`, or use the
launch file. Launch-time configuration file paths themselves are selected by
launch arguments, since they are needed before the nodes start.

ROS clients may publish JSON commands on `/centauro/hmi/command` and consume
JSON state and events on `/centauro/hmi/state` and `/centauro/hmi/events`.
The backend also publishes normalized arm feedback on `/joint_states`.
Service-backed pose save/list/get/remove operations depend on their configured
ROS services. Commands for planning, trajectory execution, pose execution and
home setting are currently rejected as unsupported.

For WebSocket messages, image and point-cloud formats, and command semantics
see [WEBSOCKET_PROTOCOL.md](docs/WEBSOCKET_PROTOCOL.md). Run only one backend
composition at a time; the WebSocket launch includes its own backend.
