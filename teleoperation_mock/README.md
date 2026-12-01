# teleoperation_mock

Standalone mock components providing looping ROS bag playback, arm/base
interfaces and an optional robot-description publisher. All features are
disabled by default.

```bash
ros2 launch teleoperation_mock mock.launch.py
```

To enable streams, copy
`config/media.yaml`, set the desired `<stream>.enabled` values to `true`, and
launch with `media_config:=/absolute/path/to/config.yaml`. Each stream has a
`bag_path`, recorded `bag_topic` and published `topic` parameter. Output topics
default to the corresponding real-robot names and must be distinct. Enabled
streams require a nonempty matching topic and message type in the selected bag;
invalid paths and names fail startup. Messages retain their recorded headers,
and are published with reliable QoS. Parameters are read at startup; restart
the node after changing them.

The optional visualization launch accepts `urdf_file` and `rviz_config` launch
arguments to select its URDF and RViz configuration.

This launch does not start the HMI backend. Do not enable a stream while a real
publisher owns the same output topic.

## Mock arm

Copy `config/arm.yaml`, enable `servo.enabled` and/or `joint_states.enabled`,
and pass `arm_config:=/absolute/path/to/arm.yaml`. The flags are independent;
disabled interfaces are not created. Servo interfaces use the robotnik arm
topic and service types and default names; every name is configurable. With
servo enabled, `teleoperation_node_name` defaults to
`/robot/robot/arm_teleoperation_node` and must match the backend parameter.
With servo disabled the node uses a separate name and does not provide that
parameter-service endpoint.

Joint feedback uses the real arm joint names. The arm is a simplified
simulation: joint jog integrates scaled directional velocities with deadman
and command watchdogs; Cartesian jog retains the former mock's approximate
linear-to-joint mapping, not physical robot kinematics. Never enable the mock
servo or joint-state publisher alongside a real provider on the same names.
Interface names, initial positions and limits are startup-only; the two frame
parameters can be updated while motion and freedrive are inactive.

## Mock base

Copy `config/base.yaml`, enable `base.enabled` and/or `base.tf_enabled`, and
pass `base_config:=/absolute/path/to/base.yaml`. The first flag subscribes to
the configured `geometry_msgs/Twist` command topic; the second publishes the
configured TF topic and frames. Together they integrate the commanded planar
velocity into `base_link -> sim_base`, stopping on timeout. The backend applies
joystick scaling before publishing the command. Do not enable mock TF alongside
another publisher for the same frame pair.

## Robot description and visualization

Set `description.enabled: true` in a copy of `config/description.yaml` and
pass `description_config:=/absolute/path/to/description.yaml` to publish the
expanded `robotnik_description` Xacro on the configured description topic
(default `/robot/robot_description`) using transient-local QoS. The package,
Xacro path, namespace and prefix are configurable.

For the optional simplified RViz visualization, run separately:

```bash
ros2 launch teleoperation_mock mock_visualization.launch.py
```

It reads `/robot/joint_states` by default (`joint_states_topic` overrides it)
and starts `robot_state_publisher` and RViz (`rviz:=false` disables RViz).
The simplified visualization is not the full robot description. Avoid TF or
robot-description publisher conflicts with other systems.

## Placeholders

`config/placeholders.yaml` independently enables save/list/get/remove services
with the real `manipulation_msgs` service types and configurable names. These
are placeholders: they always report failure, not stored poses. The planning,
trajectory execution, cancellation, pose execution and home callbacks are
unwired stubs and do not provide ROS interfaces. The backend rejects those
commands as unsupported. Do not enable a placeholder service if a real
provider already owns its name.

When using the standalone mock providers, set `mock_mode: true` in the backend
configuration to emit the demo `constraints` and synthetic `robot_status`
messages. Set it before starting the backend; this setting only selects backend
telemetry and does not launch the mock. The planned-path marker is not provided.
