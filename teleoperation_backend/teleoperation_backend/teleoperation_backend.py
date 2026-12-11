import asyncio
from collections.abc import Iterable
from concurrent.futures import CancelledError
from copy import deepcopy
from dataclasses import dataclass, field
import json
import math
import os
import threading
from typing import Any
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory

import rclpy
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from .json_protocol import encode, message
from .robots.real_robot import RobotnikTeleoperationRobot
from .stats import InboundStats, compact_payload
from .robot_model import ROBOT_DESCRIPTION_TOPIC, RobotModelProvider
from .real_status import RealStatusBridge
from .pad_config import load_pad_speed_limits
from .ik_bridge import CartesianIkBridge
from .tf_frames import TfFramesBridge
from .tf_observation import TfObservationBridge
from .pose_saving import PoseSavingBridge
from .arm_goals import ArmGoalsBridge, COMMANDS as ARM_COMMANDS, PARAMETER_DEFAULTS as ARM_DEFAULTS
from .point_cloud import DEFAULT_SCANS_TOPIC, DEFAULT_POINTCLOUD_TOPIC, LivePointCloudBridge
from .sensor_availability import SensorAvailability

@dataclass
class CommandOutcome:
    result: dict[str, Any]
    events: list[tuple[str, dict[str, Any]]] = field(default_factory=list)
    model_chunks: Iterable[dict[str, Any]] | None = None


class TeleoperationBackend(Node):
    def __init__(self):
        super().__init__('teleoperation_backend')
        self.declare_parameter('telemetry_hz', 20.0)
        self.declare_parameter('base_cmd_vel_hz', 100.0)
        self.declare_parameter('command_timeout_sec', 0.5)
        self.declare_parameter('sensor_freshness_timeout_sec', 5.0)
        self.declare_parameter('robot.joint_states_topic', '/robot/joint_states')
        self.declare_parameter('robot.description_topic', ROBOT_DESCRIPTION_TOPIC)
        self.declare_parameter('robot.base_cmd_vel_topic', '/robot/pad_teleop/cmd_vel')
        self.declare_parameter('robot.pad_model', os.environ.get('JOY_CONFIG') or 'ps5')
        self.declare_parameter('robot.pad_config_package', '')
        self.declare_parameter('robot.pad_config_directory', '')
        self.declare_parameter('robot_model.package', '')
        self.declare_parameter('robot_model.urdf', '')
        self.declare_parameter('robot_model.meshes', '')
        self.declare_parameter('ik.config_package', '')
        self.declare_parameter('ik.config_file', '')
        self.declare_parameter('robot.teleoperation_node_name', '/robot/arm_teleoperation_node')
        self.declare_parameter(
            'robot.image_streams',
            ['front_camera=/robot/front_rgbd_camera/color/image_raw'],
        )
        self.declare_parameter('robot.battery_topic', '/robot/battery_estimator/data')
        self.declare_parameter('robot.scans_topic', DEFAULT_SCANS_TOPIC)
        self.declare_parameter('robot.pointcloud_topic', DEFAULT_POINTCLOUD_TOPIC)
        self.declare_parameter('robot.base_status_topic', '/robot/robotnik_base_hw_monitor/status')
        self.declare_parameter('robot.robot_mode_topic', '/robot/arm/io_and_status_controller/robot_mode')
        self.declare_parameter(
            'robot.robot_program_running_topic',
            '/robot/arm/io_and_status_controller/robot_program_running',
        )
        self.declare_parameter('robot.safety_mode_topic', '/robot/arm/io_and_status_controller/safety_mode')
        self.declare_parameter('robot.tool_data_topic', '/robot/arm/io_and_status_controller/tool_data')
        self.declare_parameter('robot.safety_module_status_topic', '/robot/safety_module/status')
        self.declare_parameter('log_stats_period_sec', 5.0)
        self.declare_parameter('log_payloads', True)
        self.declare_parameter('log_payload_max_chars', 180)
        self.declare_parameter('robot_model_max_size_bytes', 50 * 1024 * 1024)
        self.declare_parameter('robot_model_chunk_size', 64 * 1024)
        self.declare_parameter('ik.target_frame', 'hmi_tcp_target')
        self.declare_parameter('ik.tcp_frame', 'robot_arm_tool0')
        self.declare_parameter('ik.base_frame', 'robot_arm_base_link')
        self.declare_parameter('ik.namespace', 'robot')
        self.declare_parameter('tf.action_name', '/observe_transform')
        self.declare_parameter(
            'pose_saving.service_name', '/robot/arm/database_pose_manager/save_arm_pose',
        )
        self.declare_parameter('pose_saving.timeout_sec', 30.0)
        self.declare_parameter('pose_saving.list_service_name', '/robot/pose_saver/list_poses_names')
        self.declare_parameter(
            'pose_saving.get_service_name', '/robot/pose_saver/get_pose',
        )
        self.declare_parameter(
            'pose_saving.remove_service_name', '/robot/pose_saver/remove_pose',
        )
        for parameter_name, default in ARM_DEFAULTS.items():
            self.declare_parameter(f'arm_goals.{parameter_name}', default)
        command_timeout_sec = self.get_parameter('command_timeout_sec').value
        if (isinstance(command_timeout_sec, bool) or not math.isfinite(command_timeout_sec)
                or command_timeout_sec <= 0.0):
            raise ValueError('command_timeout_sec must be finite and greater than zero')
        self.sensor_availability = SensorAvailability(
            self.get_parameter('sensor_freshness_timeout_sec').value,
        )
        base_max_linear_speed, base_max_angular_speed = load_pad_speed_limits(
            self.get_parameter('robot.pad_model').value,
            self.get_parameter('robot.pad_config_package').value,
            self.get_parameter('robot.pad_config_directory').value,
        )
        self.robot = RobotnikTeleoperationRobot(
            self,
            float(command_timeout_sec),
            joint_states_topic=str(self.get_parameter('robot.joint_states_topic').value),
            teleoperation_node_name=str(self.get_parameter('robot.teleoperation_node_name').value),
            base_cmd_vel_topic=str(self.get_parameter('robot.base_cmd_vel_topic').value),
            base_max_linear_speed=base_max_linear_speed,
            base_max_angular_speed=base_max_angular_speed,
            sensor_availability=self.sensor_availability,
        )
        self.live_point_cloud = LivePointCloudBridge(
            self,
            str(self.get_parameter('robot.scans_topic').value),
            str(self.get_parameter('robot.pointcloud_topic').value),
            sensor_availability=self.sensor_availability,
        )
        status_parameter_names = [parameter_name for _, _, parameter_name in RealStatusBridge.STATUS_TOPICS]
        self.real_status = RealStatusBridge(
            self,
            list(self.get_parameter('robot.image_streams').value),
            str(self.get_parameter('robot.battery_topic').value),
            {
                parameter_name: str(self.get_parameter(parameter_name).value)
                for parameter_name in status_parameter_names
            },
            sensor_availability=self.sensor_availability,
        )
        self.lock = threading.Lock()
        self.robot_model = None
        self.robot_description = None
        self.robot_description_topic = str(self.get_parameter('robot.description_topic').value)
        self._robot_model_package = str(self.get_parameter('robot_model.package').value)
        if not self._robot_model_package:
            raise ValueError('robot_model.package must be set')
        self._robot_model_root = get_package_share_directory(self._robot_model_package)
        self._robot_model_urdf = str(self.get_parameter('robot_model.urdf').value)
        self._robot_model_meshes = str(self.get_parameter('robot_model.meshes').value)
        self.robot_description_sub = self.create_subscription(
            String, self.robot_description_topic, self._on_robot_description,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.command_pub = self.create_subscription(String, '/centauro/hmi/command', self.ros_command, 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.state_pub = self.create_publisher(String, '/centauro/hmi/state', 10)
        self.event_pub = self.create_publisher(String, '/centauro/hmi/events', 10)
        self.inbound_stats = InboundStats()
        self._event_listeners = []
        self._event_listeners_lock = threading.Lock()
        self._last_teleoperation_status = None
        self._last_arm_availability = None
        self._last_dependency_availability = None
        self._last_real_robot_status = None
        self._last_real_constraints = None
        self.tf_frames = TfFramesBridge(self)
        self._last_tf_frames = None
        self.loop = asyncio.new_event_loop()
        self.pose_saving = PoseSavingBridge(
            self, self.publish_event,
            str(self.get_parameter('pose_saving.service_name').value),
            float(self.get_parameter('pose_saving.timeout_sec').value),
            list_service_name=str(self.get_parameter('pose_saving.list_service_name').value),
            get_service_name=str(
                self.get_parameter('pose_saving.get_service_name').value,
            ),
            remove_service_name=str(
                self.get_parameter('pose_saving.remove_service_name').value,
            ),
        )
        self.arm_goals = ArmGoalsBridge(
            self, self.publish_event,
            {name: self.get_parameter(f'arm_goals.{name}').value for name in ARM_DEFAULTS},
            command_timeout_sec=float(command_timeout_sec),
        )
        self.tf_observation = TfObservationBridge(
            self, self.publish_event, str(self.get_parameter('tf.action_name').value),
        )
        ik_namespace = str(self.get_parameter('ik.namespace').value).strip('/')
        self.ik_bridge = CartesianIkBridge(
            self,
            self._publish_ik_event,
            str(self.get_parameter('ik.target_frame').value),
            str(self.get_parameter('ik.base_frame').value),
            f'/{ik_namespace}/follow_tcp_target' if ik_namespace else '/follow_tcp_target',
            float(self.get_parameter('command_timeout_sec').value),
            tcp_frame=str(self.get_parameter('ik.tcp_frame').value),
        )
        self._shutting_down = False
        self._availability_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.5, self._publish_dependency_availability, clock=self._availability_clock)
        hz = float(self.get_parameter('telemetry_hz').value)
        if not math.isfinite(hz) or hz <= 0.0:
            raise ValueError('telemetry_hz must be finite and greater than zero')
        self.create_timer(1.0 / hz, self.tick)
        base_cmd_vel_hz = float(self.get_parameter('base_cmd_vel_hz').value)
        if not math.isfinite(base_cmd_vel_hz) or base_cmd_vel_hz <= 0.0:
            raise ValueError('base_cmd_vel_hz must be finite and greater than zero')
        self.create_timer(1.0 / base_cmd_vel_hz, self.robot.publish_base_velocity)
        stats_period = float(self.get_parameter('log_stats_period_sec').value)
        if stats_period > 0.0:
            self.create_timer(stats_period, self.log_inbound_stats)
        self._loop_thread = threading.Thread(target=self._run_loop, daemon=True)
        self._loop_thread.start()
        self.get_logger().info('Iniciando backend ROS de teleoperación')

    def _on_robot_description(self, msg):
        with self.lock:
            if msg.data == self.robot_description:
                return
            self.robot_description = msg.data or None
            self.robot_model = (
                RobotModelProvider(
                    self._robot_model_root,
                    self.get_parameter('robot_model_max_size_bytes').value,
                    self.get_parameter('robot_model_chunk_size').value,
                    robot_description=msg.data,
                    model_name='robot',
                    package_name=self._robot_model_package,
                    urdf_file=self._robot_model_urdf,
                    meshes_directory=self._robot_model_meshes,
                ) if msg.data else None
            )
        if not msg.data:
            self.get_logger().warning('Received an empty robot description')

    def _run_loop(self):
        asyncio.set_event_loop(self.loop)
        try:
            self.loop.run_forever()
        finally:
            tasks = asyncio.all_tasks(self.loop)
            for task in tasks:
                task.cancel()
            if tasks:
                self.loop.run_until_complete(asyncio.gather(*tasks, return_exceptions=True))
            self.loop.close()

    @staticmethod
    def is_running() -> bool:
        return rclpy.ok()

    def initial_messages(self) -> list[tuple[str, dict[str, Any]]]:
        """Return the initial state for a newly connected transport client."""
        messages = []
        with self.lock:
            robot_description = self.robot_description
        if robot_description is not None:
            messages.append(('robot_description', {
                'topic': self.robot_description_topic,
                'data': robot_description,
            }))
        if self.real_status is not None:
            robot_status, _ = self.real_status.snapshot()
            if robot_status:
                messages.append(('robot_status', robot_status))
        constraints = self.real_status.snapshot_constraints()
        if isinstance(constraints, dict) and constraints != self._last_real_constraints:
            self._last_real_constraints = constraints
            messages.append(('constraints', constraints))
        messages.append(('tf_frames', self.tf_frames.snapshot()))
        messages.append(('teleoperation_status', self.robot.snapshot()['teleoperation']))
        messages.append(('arm_availability', self.arm_goals.availability()))
        messages.append(('dependency_availability', self.dependency_availability()))
        messages.extend(self.arm_goals.initial_messages())
        return messages

    def dependency_availability(self):
        """Report current interface discovery and per-sensor receipt freshness."""
        return {
            'ik': self.ik_bridge.availability(),
            'tf': self.tf_observation.availability(),
            'pose_services': self.pose_saving.availability(),
            'sensors': self.sensor_availability.snapshot(),
        }

    def _publish_dependency_availability(self):
        availability = self.dependency_availability()
        if availability != self._last_dependency_availability:
            self._last_dependency_availability = availability
            self.publish_event('dependency_availability', availability)

    def disconnect_owner(self, owner: object) -> None:
        """Cancel TF observations and revoke any trajectory supervision."""
        self.tf_observation.cancel_owner(owner)
        self.arm_goals.disconnect_owner(owner)

    def telemetry_messages(self) -> list[tuple[str, dict[str, Any]]]:
        """Collect one transport-independent telemetry batch."""
        with self.lock:
            snapshot = self.robot.snapshot()
        messages = [('telemetry', snapshot)]
        tf_frames = self.tf_frames.snapshot()
        if tf_frames != self._last_tf_frames:
            self._last_tf_frames = tf_frames
            messages.append(('tf_frames', tf_frames))
        robot_status, camera_streams = self.real_status.snapshot()
        if robot_status and robot_status != self._last_real_robot_status:
            self._last_real_robot_status = robot_status
            messages.append(('robot_status', robot_status))
        constraints = self.real_status.snapshot_constraints()
        if isinstance(constraints, dict) and constraints != getattr(self, '_last_real_constraints', None):
            self._last_real_constraints = constraints
            messages.append(('constraints', constraints))
        messages.extend(('tool_camera', payload) for payload in camera_streams)
        messages.extend(('point_cloud', payload) for payload in self.live_point_cloud.snapshot())
        return messages

    async def execute_command(
        self, name: str, payload: dict[str, Any], request_id: Any = None,
        owner: object | None = None,
    ) -> CommandOutcome:
        """Dispatch a decoded command independently of the client transport."""
        if name in ('robot.model.get', 'robot.model.download'):
            with self.lock:
                robot_model = self.robot_model
            if robot_model is None:
                return CommandOutcome({
                    'accepted': False,
                    'error': {
                        'code': 'robot_model_unavailable',
                        'message': f'Waiting for robot description on {self.robot_description_topic}',
                    },
                })
            try:
                manifest = robot_model.manifest()
                chunks = robot_model.chunks() if name == 'robot.model.download' else None
                return CommandOutcome({'accepted': True, 'result': manifest}, model_chunks=chunks)
            except (OSError, ValueError, LookupError, ET.ParseError) as exc:
                return CommandOutcome({
                    'accepted': False,
                    'error': {'code': 'robot_model_error', 'message': str(exc)},
                })
        if name in ARM_COMMANDS:
            result = self.arm_goals.command(name, payload, request_id, owner)
        elif name in ('arm.cartesian_target', 'arm.cartesian_target.reset'):
            availability = self.robot.availability()
            if not availability['available']:
                return CommandOutcome({'accepted': False, 'error': availability['error']})
            ik_bridge = getattr(self, 'ik_bridge', None)
            if ik_bridge is None:
                return CommandOutcome({
                    'accepted': False,
                    'error': {'code': 'ik_unavailable', 'message': 'IK bridge is not configured'},
                })
            if name == 'arm.cartesian_target':
                result = ik_bridge.command(payload)
            else:
                result = ik_bridge.reset_to_current_tcp(self.tf_observation, request_id)
        elif name in ('arm.save_pose', 'poses.save'):
            result = self.pose_saving.command(payload, request_id)
        elif name == 'poses.list':
            result = self.pose_saving.list_poses(request_id)
        elif name == 'poses.get':
            result = self.pose_saving.get_pose(payload, request_id)
        elif name == 'poses.remove':
            result = self.pose_saving.remove_pose(payload, request_id)
        elif name == 'tf.lookup':
            result = self.tf_observation.command(payload, request_id, owner)
        elif name == 'tf.cancel':
            result = self.tf_observation.cancel(payload, owner)
        elif name == 'teleoperation.set_reference_frame':
            set_reference_frame = getattr(self.robot, 'set_reference_frame', None)
            if set_reference_frame is None:
                result = {
                    'accepted': False,
                    'error': {
                        'code': 'unsupported_command',
                        'message': 'Reference-frame updates require real robot mode',
                    },
                }
            else:
                result = await set_reference_frame(payload)
        else:
            with self.lock:
                result = self.robot.command(name, payload)
                events = self.robot.take_events()
            return CommandOutcome(result, events=events)
        return CommandOutcome(result)

    def ros_command(self, msg):
        future = asyncio.run_coroutine_threadsafe(self._handle_ros_command(msg.data), self.loop)
        future.add_done_callback(self._ros_command_complete)

    def _ros_command_complete(self, future):
        try:
            error = future.exception()
        except CancelledError:
            return
        if error is not None:
            self.get_logger().error(f'ROS command failed: {error}')

    async def _handle_ros_command(self, raw):
        name = None
        payload = None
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
            outcome = await self.execute_command(name, payload, data.get('request_id'))
            invalid = not outcome.result['accepted']
            if invalid:
                self.get_logger().warning(f"ROS command rejected: {outcome.result.get('error')}")
            for kind, event_payload in outcome.events:
                self.publish_event(kind, event_payload)
        except (OSError, ValueError, TypeError, json.JSONDecodeError) as exc:
            invalid = True
            self.get_logger().warning(f'Invalid ROS command: {exc}')
        self.inbound_stats.record('ros2', name, raw, payload, invalid)

    def log_inbound_stats(self):
        stats = self.inbound_stats.take_interval()
        msg_rate = stats['messages'] / stats['elapsed']
        byte_rate = stats['bytes'] / stats['elapsed']
        sources = ', '.join(f'{key}={value}' for key, value in sorted(stats['by_source'].items())) or 'ninguno'
        commands = ', '.join(
            f'{key}={value}' for key, value in sorted(stats['by_command'].items(), key=lambda item: (-item[1], item[0]))
        ) or 'ninguno'
        self.get_logger().info(
            f'RX {msg_rate:.1f} msg/s, {byte_rate:.0f} B/s | '
            f'intervalo={stats["messages"]}, total={stats["total_messages"]}, '
            f'errores={stats["errors"]}/{stats["total_errors"]}, '
            f'fuentes: {sources} | comandos: {commands}'
        )
        if bool(self.get_parameter('log_payloads').value) and stats['last_by_command']:
            max_chars = int(self.get_parameter('log_payload_max_chars').value)
            samples = '; '.join(
                f'{name}={compact_payload(payload, max_chars)}'
                for name, payload in sorted(stats['last_by_command'].items())
            )
            self.get_logger().info(f'Últimos mensajes RX del intervalo: {samples}')

    def tick(self):
        with self.lock:
            self.robot.tick(1.0 / float(self.get_parameter('telemetry_hz').value))
            snapshot = self.robot.snapshot()
            events = self.robot.take_events()
        self.ik_bridge.tick()
        if snapshot.get('feedback_available', True):
            joint = JointState()
            joint.header.stamp = self.get_clock().now().to_msg()
            joint.name, joint.position, joint.velocity = snapshot['joint_names'], snapshot['positions'], snapshot['velocities']
            self.joint_pub.publish(joint)
        state = String(); state.data = encode(message('telemetry', snapshot)); self.state_pub.publish(state)
        teleoperation = snapshot['teleoperation']
        if teleoperation != self._last_teleoperation_status:
            self._last_teleoperation_status = dict(teleoperation)
            self.publish_event('teleoperation_status', teleoperation)
        arm_availability = self.arm_goals.availability()
        if arm_availability != self._last_arm_availability:
            self._last_arm_availability = arm_availability
            self.publish_event('arm_availability', arm_availability)
            if not arm_availability['available']:
                self.get_logger().warning(arm_availability['error']['message'])
        if self.robot.operation:
            self.publish_event('operation_status', {'operation_id': self.robot.operation.operation_id, 'status': self.robot.operation.status, 'progress': self.robot.operation.progress})
        for kind, event_payload in events:
            self.publish_event(kind, event_payload)

    def add_event_listener(self, listener):
        with self._event_listeners_lock:
            self._event_listeners.append(listener)

    def remove_event_listener(self, listener):
        with self._event_listeners_lock:
            self._event_listeners.remove(listener)

    def publish_event(self, kind, payload):
        # Listeners may serialize asynchronously, after the caller mutates payload.
        event = message(kind, deepcopy(payload))
        msg = String(); msg.data = encode(event); self.event_pub.publish(msg)
        with self._event_listeners_lock:
            listeners = tuple(self._event_listeners)
        for listener in listeners:
            listener(event)

    def _publish_ik_event(self, kind, payload):
        """Report dependency loss instead of forwarding in-flight Servo-dependent data."""
        availability = self.robot.availability()
        if not availability['available']:
            unavailable_payload = {
                'final': payload.get('final', False), 'success': False,
                'error': availability['error'], 'message': availability['error']['message'],
            }
            if 'request_id' in payload:
                unavailable_payload['request_id'] = payload['request_id']
            payload = unavailable_payload
        self.publish_event(kind, payload)

    def destroy_node(self):
        if self._shutting_down:
            return
        self._shutting_down = True
        self.arm_goals.shutdown()
        if not self.loop.is_closed():
            self.loop.call_soon_threadsafe(self.loop.stop)
        self._loop_thread.join(timeout=2.0)
        if self._loop_thread.is_alive():
            self.get_logger().error('Backend event loop did not stop within 2 seconds')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = TeleoperationBackend()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
