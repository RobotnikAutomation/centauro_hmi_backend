import asyncio
import math
import threading
import time

from control_msgs.msg import JointJog
from geometry_msgs.msg import Twist, TwistStamped
from rcl_interfaces.msg import ParameterType
from rclpy.parameter_client import AsyncParameterClient
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float32, Int32
from std_srvs.srv import Trigger

from ..base_motion import parse_base_joystick


ROBOT_JOINT_NAMES = [
    "robot_arm_elbow_joint",
    "robot_arm_shoulder_lift_joint",
    "robot_arm_shoulder_pan_joint",
    "robot_arm_wrist_1_joint",
    "robot_arm_wrist_2_joint",
    "robot_arm_wrist_3_joint",
]
JOINT_ORDER = (2, 1, 0, 3, 4, 5)
JOINT_NAMES = [ROBOT_JOINT_NAMES[index] for index in JOINT_ORDER]
TELEOPERATION_MODE_NAMES = {
    -1: "unknown",
    0: "cartesian_tcp",
    1: "cartesian_base",
    2: "joint",
}


class RobotnikTeleoperationRobot:
    """HMI adapter for the robotnik_servo teleoperation node's ROS interface."""

    is_real = True

    def __init__(self, node, command_timeout_sec, joint_states_topic,
                 teleoperation_node_name="/robot/arm_teleoperation_node", parameter_client=None,
                 base_cmd_vel_topic="/robot/pad_teleop/cmd_vel", base_max_linear_speed=1.0,
                 base_max_angular_speed=1.5, sensor_availability=None):
        self.node = node
        self._sensor_availability = sensor_availability
        if sensor_availability is not None:
            sensor_availability.register('joint_states', joint_states_topic)
        self.command_timeout_sec = command_timeout_sec
        self.base_max_linear_speed = float(base_max_linear_speed)
        self.base_max_angular_speed = float(base_max_angular_speed)
        self._base_velocity = [0.0, 0.0, 0.0]
        self._last_base_command = time.monotonic()
        self._teleoperation_speed_percentage = None
        self.speed_percentage = 0.0
        self._teleoperation_speed_loaded = False
        self._teleoperation_speed_request_pending = False
        self._teleoperation_parameter_future = None
        self._teleoperation_parameter_deadline = 0.0
        self._next_teleoperation_parameter_query = 0.0
        self._teleoperation_node_name = teleoperation_node_name
        self._teleoperation_session = None
        self._availability_error = {
            "code": "teleoperation_unavailable",
            "message": f"Arm teleoperation is unavailable: waiting for {teleoperation_node_name}",
        }
        self._tcp_frame_id = "robot_arm_tool0"
        self._base_frame_id = "robot_arm_base_link"
        self._reference_frame_update_pending = False
        self._speed_was_set_by_hmi = False
        self._teleoperation_parameter_client = parameter_client or AsyncParameterClient(
            node, teleoperation_node_name
        )
        self.enabled = False
        self.deadman = False
        self.freedrive = False
        self.mode = "unknown"
        self.last_status_reason = "waiting_for_teleoperation_node"
        self.last_deadman = time.monotonic()
        self.last_freedrive_command = time.monotonic()
        self.last_motion_command = time.monotonic()
        self.operation = None
        self._lock = threading.RLock()
        self._positions = [0.0] * len(JOINT_NAMES)
        self._velocities = [0.0] * len(JOINT_NAMES)
        self._feedback_available = False
        self._motion_kind = None
        self._motion_active = False
        self._pending_speed_update = False

        self._deadman_pub = node.create_publisher(Bool, "/robot/arm/servo/deadman", 10)
        self._freedrive_pub = node.create_publisher(Bool, "/robot/arm/servo/freedrive", 10)
        self._mode_pub = node.create_publisher(Int32, "/robot/arm/servo/teleoperation_mode", 10)
        self._speed_pub = node.create_publisher(
            Float32, "/robot/arm/servo/change_max_velocity_percentage", 10
        )
        self._twist_pub = node.create_publisher(
            TwistStamped, "/robot/arm/servo/cartesian_teleoperation", 10
        )
        self._joint_pub = node.create_publisher(
            JointJog, "/robot/arm/servo/joint_teleoperation", 10
        )
        self._base_cmd_vel_pub = node.create_publisher(Twist, base_cmd_vel_topic, 10)
        self._joint_states_sub = node.create_subscription(
            JointState, joint_states_topic, self._joint_state_callback, 10
        )
        self._teleoperation_mode_state_sub = node.create_subscription(
            Int32,
            "/robot/arm/servo/teleoperation_mode/state",
            self._teleoperation_mode_state_callback,
            10,
        )
        self._enable_client = node.create_client(
            Trigger, "/robot/arm/servo/enable_arm_teleoperation"
        )
        self._disable_client = node.create_client(
            Trigger, "/robot/arm/servo/disable_arm_teleoperation"
        )
        self._request_teleoperation_parameters()

    def _request_teleoperation_parameters(self):
        """Retry readiness asynchronously, bounding each parameter request."""
        with self._lock:
            if not self._teleoperation_services_ready():
                self._mark_teleoperation_unavailable("required ROS services are unavailable")
                return
            now = time.monotonic()
            if self._teleoperation_speed_request_pending:
                if now < self._teleoperation_parameter_deadline:
                    return
                self._mark_teleoperation_unavailable("parameter query timed out")
                self._next_teleoperation_parameter_query = now + 1.0
            if self._teleoperation_speed_loaded or now < self._next_teleoperation_parameter_query:
                return
            try:
                future = self._teleoperation_parameter_client.get_parameters([
                    "default_velocity_percentage", "ee_frame_id", "planning_frame_id",
                ])
            except (RuntimeError, ValueError, TypeError) as exc:
                self._mark_teleoperation_unavailable(f"parameter query failed: {exc}")
                self._next_teleoperation_parameter_query = now + 1.0
                return
            self._teleoperation_parameter_future = future
            self._teleoperation_parameter_deadline = now + 2.0
            self._teleoperation_speed_request_pending = True
            future.add_done_callback(self._teleoperation_parameters_complete)

    def _teleoperation_services_ready(self):
        return (
            self._teleoperation_parameter_client.services_are_ready()
            and self._enable_client.service_is_ready()
            and self._disable_client.service_is_ready()
        )

    def _mark_teleoperation_unavailable(self, reason):
        """Revoke arm authorization and cached settings without affecting base control."""
        error = {
            "code": "teleoperation_unavailable",
            "message": f"Arm teleoperation is unavailable ({self._teleoperation_node_name}): {reason}",
        }
        if error != self._availability_error:
            self.node.get_logger().warning(error["message"])
        self._availability_error = error
        self.last_status_reason = "teleoperation_unavailable"
        self._teleoperation_speed_loaded = False
        self._teleoperation_session = None
        self._reference_frame_update_pending = False
        self._teleoperation_speed_request_pending = False
        # Clear the token before cancelling so late callbacks cannot restore old settings.
        future = self._teleoperation_parameter_future
        self._teleoperation_parameter_future = None
        if future is not None:
            future.cancel()
        if self.enabled or self.deadman or self.freedrive or self._motion_active:
            self._publish_bool(self._deadman_pub, False)
            self._publish_bool(self._freedrive_pub, False)
            self._publish_zero_motion()
        self.enabled = self.deadman = self.freedrive = False
        self.mode = "unknown"
        self._speed_was_set_by_hmi = False
        self._pending_speed_update = False

    def availability(self):
        """Return live Servo readiness, never treating cached parameters as liveness."""
        with self._lock:
            if not self._teleoperation_services_ready():
                self._mark_teleoperation_unavailable("required ROS services are unavailable")
            return {
                "available": self._teleoperation_speed_loaded,
                "error": None if self._teleoperation_speed_loaded else dict(self._availability_error),
            }

    def _teleoperation_parameters_complete(self, future):
        with self._lock:
            if future is not self._teleoperation_parameter_future:
                return
            self._teleoperation_parameter_future = None
            self._teleoperation_speed_request_pending = False
            try:
                response = future.result()
                if len(response.values) != 3:
                    raise ValueError("expected speed and reference-frame parameters")
                if [value.type for value in response.values] != [
                    ParameterType.PARAMETER_DOUBLE,
                    ParameterType.PARAMETER_STRING,
                    ParameterType.PARAMETER_STRING,
                ]:
                    raise ValueError("expected a double speed and string reference-frame parameters")
                fraction = float(response.values[0].double_value)
                if not math.isfinite(fraction) or not 0.0 <= fraction <= 1.0:
                    raise ValueError("default_velocity_percentage must be between 0.0 and 1.0")
                tcp_frame_id = self._validate_frame_id(response.values[1].string_value)
                base_frame_id = self._validate_frame_id(response.values[2].string_value)
            except (RuntimeError, ValueError, TypeError) as exc:
                self._mark_teleoperation_unavailable(f"invalid parameter response: {exc}")
                self._next_teleoperation_parameter_query = time.monotonic() + 1.0
                return
            if not self._teleoperation_services_ready():
                self._mark_teleoperation_unavailable("required ROS services are unavailable")
                return

            self._teleoperation_speed_percentage = fraction * 100.0
            self._tcp_frame_id = tcp_frame_id
            self._base_frame_id = base_frame_id
            self._teleoperation_speed_loaded = True
            self._teleoperation_session = object()
            if not self._speed_was_set_by_hmi:
                self.speed_percentage = self._teleoperation_speed_percentage
            else:
                self._pending_speed_update = True
                self._publish_speed_update()
            self.last_status_reason = "teleoperation_speed_loaded"

    @staticmethod
    def _rejected(code, message):
        return {"accepted": False, "error": {"code": code, "message": message}}

    @staticmethod
    def _validate_frame_id(frame_id):
        if (not isinstance(frame_id, str) or not frame_id or frame_id.startswith("/")
                or any(character.isspace() for character in frame_id)):
            raise ValueError("frame_id must be non-empty, without whitespace or a leading slash")
        return frame_id

    @staticmethod
    def _direction(value):
        number = float(value)
        if not math.isfinite(number):
            raise ValueError("command values must be finite")
        return 1.0 if number > 0.0 else -1.0 if number < 0.0 else 0.0

    def _publish_bool(self, publisher, value):
        msg = Bool()
        msg.data = bool(value)
        publisher.publish(msg)

    def _set_mode(self, mode):
        aliases = {
            "tcp": ("cartesian_tcp", 0),
            "cartesian_tcp": ("cartesian_tcp", 0),
            "cartesian": ("cartesian_base", 1),
            "base": ("cartesian_base", 1),
            "cartesian_base": ("cartesian_base", 1),
            "joint": ("joint", 2),
        }
        mapped = aliases.get(str(mode).lower())
        if mapped is None:
            return self._rejected("invalid_mode", f"unsupported teleoperation mode: {mode}")
        self.mode, value = mapped
        msg = Int32()
        msg.data = value
        self._mode_pub.publish(msg)
        return {"accepted": True}

    async def set_reference_frame(self, payload):
        availability = self.availability()
        if not availability["available"]:
            return {"accepted": False, "error": availability["error"]}
        mode = payload.get("mode")
        parameter_names = {
            "tcp": "ee_frame_id",
            "cartesian_tcp": "ee_frame_id",
            "base": "planning_frame_id",
            "cartesian_base": "planning_frame_id",
        }
        parameter_name = parameter_names.get(mode.lower()) if isinstance(mode, str) else None
        if parameter_name is None:
            return self._rejected(
                "invalid_reference_frame",
                "mode must be cartesian_tcp or cartesian_base",
            )
        try:
            frame_id = self._validate_frame_id(payload.get("frame_id"))
        except ValueError as exc:
            return self._rejected("invalid_reference_frame", str(exc))

        with self._lock:
            if self.deadman or self.freedrive or self._motion_active:
                return self._rejected(
                    "teleoperation_active",
                    "Release deadman and disable freedrive before changing a reference frame",
                )
            if self._reference_frame_update_pending:
                return self._rejected(
                    "reference_frame_update_busy",
                    "A reference-frame update is already pending",
                )
            if not self._teleoperation_parameter_client.services_are_ready():
                return self._rejected(
                    "teleoperation_parameter_unavailable",
                    "Teleoperation parameter services are not available",
                )
            try:
                future = self._teleoperation_parameter_client.set_parameters([
                    Parameter(parameter_name, value=frame_id),
                ])
            except (RuntimeError, TypeError) as exc:
                return self._rejected("reference_frame_update_failed", str(exc))
            self._reference_frame_update_pending = True
            session = self._teleoperation_session

        loop = asyncio.get_running_loop()
        completion = loop.create_future()

        def finish_update(done):
            error = done.exception()
            if error is not None:
                loop.call_soon_threadsafe(
                    self._complete_reference_frame_update,
                    completion, parameter_name, frame_id, None, str(error), session,
                )
            else:
                response = done.result()
                loop.call_soon_threadsafe(
                    self._complete_reference_frame_update,
                    completion, parameter_name, frame_id, response, None, session,
                )

        future.add_done_callback(finish_update)
        try:
            accepted, error = await asyncio.wait_for(
                asyncio.shield(completion), timeout=2.0,
            )
        except asyncio.TimeoutError:
            return self._rejected(
                "reference_frame_update_timeout",
                "Timed out waiting for the teleoperation parameter update",
            )
        if not accepted:
            return self._rejected("reference_frame_update_failed", error)
        return {
            "accepted": True,
            "result": {"mode": mode, "frame_id": frame_id},
        }

    def _complete_reference_frame_update(
        self, completion, parameter_name, frame_id, response, error, session,
    ):
        accepted = False
        if error is None:
            results = getattr(response, "results", [])
            if len(results) != 1:
                error = "Expected one parameter update result"
            elif not results[0].successful:
                error = results[0].reason or "Parameter update was rejected"
            else:
                accepted = True

        with self._lock:
            if session is not self._teleoperation_session:
                accepted = False
                error = "Teleoperation provider changed during the reference-frame update"
            else:
                self._reference_frame_update_pending = False
            if accepted:
                if parameter_name == "ee_frame_id":
                    self._tcp_frame_id = frame_id
                else:
                    self._base_frame_id = frame_id
                self.last_status_reason = "reference_frame_changed"

        if not completion.done():
            completion.set_result((accepted, error))

    def _publish_speed_update(self):
        if not self._teleoperation_speed_loaded or not self.enabled or self.freedrive:
            self._pending_speed_update = True
            return
        delta = self.speed_percentage / 100.0 - self._teleoperation_speed_percentage / 100.0
        if delta:
            msg = Float32()
            msg.data = delta
            self._speed_pub.publish(msg)
        self._teleoperation_speed_percentage = self.speed_percentage
        self._pending_speed_update = False

    def _publish_zero_motion(self):
        if self._motion_kind == "joint":
            msg = JointJog()
            msg.joint_names = list(ROBOT_JOINT_NAMES)
            msg.velocities = [0.0] * len(ROBOT_JOINT_NAMES)
            self._joint_pub.publish(msg)
        elif self._motion_kind == "twist":
            self._twist_pub.publish(TwistStamped())
        self._motion_active = False
        self._velocities = [0.0] * len(JOINT_NAMES)

    def _request_teleoperation(self, enable):
        if enable and not self._teleoperation_speed_loaded:
            self._request_teleoperation_parameters()
            return self._rejected(
                "teleoperation_parameter_unavailable",
                "teleoperation node parameters have not been read",
            )
        client = self._enable_client if enable else self._disable_client
        if not client.service_is_ready():
            return self._rejected("teleoperation_unavailable", "teleoperation service is not available")
        try:
            future = client.call_async(Trigger.Request())
        except (RuntimeError, TypeError) as exc:
            return self._rejected("teleoperation_request_failed", str(exc))
        session = self._teleoperation_session
        future.add_done_callback(
            lambda completed: self._service_complete(completed, enable, session)
        )
        self.last_status_reason = "enable_requested" if enable else "disable_requested"
        return {"accepted": True}

    def _service_complete(self, future, enable, session):
        with self._lock:
            # A reply from the previous provider must not re-enable a recovered session.
            if session is not self._teleoperation_session:
                return
            try:
                response = future.result()
            except Exception as exc:
                self.last_status_reason = f"teleoperation_service_error:{exc}"
                return
            if not response.success:
                self.last_status_reason = response.message or "teleoperation_service_rejected"
                return
            if enable and not self.availability()["available"]:
                return
            self.enabled = enable
            if enable:
                self.last_status_reason = "enabled"
                if self._pending_speed_update:
                    self._publish_speed_update()
            else:
                self.deadman = False
                self.freedrive = False
                self._publish_bool(self._deadman_pub, False)
                self._publish_bool(self._freedrive_pub, False)
                self._publish_zero_motion()
                self.last_status_reason = "disabled"

    def _joint_state_callback(self, msg):
        with self._lock:
            positions = dict(zip(msg.name, msg.position))
            velocities = dict(zip(msg.name, msg.velocity))
            if not all(name in positions for name in ROBOT_JOINT_NAMES):
                return
            robot_positions = [float(positions[name]) for name in ROBOT_JOINT_NAMES]
            robot_velocities = [float(velocities.get(name, 0.0)) for name in ROBOT_JOINT_NAMES]
            self._positions = [robot_positions[index] for index in JOINT_ORDER]
            self._velocities = [robot_velocities[index] for index in JOINT_ORDER]
            self._feedback_available = True
        if self._sensor_availability is not None:
            self._sensor_availability.received('joint_states')

    def _teleoperation_mode_state_callback(self, msg):
        mode = TELEOPERATION_MODE_NAMES.get(msg.data)
        if mode is None:
            return
        with self._lock:
            self.mode = mode

    def _joint_jog(self, payload):
        values = payload.get("velocities")
        if not isinstance(values, (list, tuple)) or len(values) != len(JOINT_NAMES):
            return self._rejected("invalid_joint_jog", "velocities must contain six values")
        try:
            hmi_values = [self._direction(value) for value in values]
        except (TypeError, ValueError) as exc:
            return self._rejected("invalid_joint_jog", str(exc))
        if self.enabled and self.deadman and not self.freedrive:
            result = self._set_mode("joint")
            if not result["accepted"]:
                return result
            msg = JointJog()
            msg.joint_names = list(ROBOT_JOINT_NAMES)
            msg.velocities = [hmi_values[index] for index in JOINT_ORDER]
            self._joint_pub.publish(msg)
            self._motion_kind = "joint"
            self._motion_active = True
            self.last_motion_command = time.monotonic()
        return {"accepted": True}

    def _cartesian_jog(self, payload):
        twist = payload.get("twist", {})
        if not isinstance(twist, dict):
            return self._rejected("invalid_cartesian_jog", "twist must be an object")
        linear, angular = twist.get("linear"), twist.get("angular")
        if not isinstance(linear, (list, tuple)) or len(linear) != 3:
            return self._rejected("invalid_cartesian_jog", "twist.linear must contain three values")
        if not isinstance(angular, (list, tuple)) or len(angular) != 3:
            return self._rejected("invalid_cartesian_jog", "twist.angular must contain three values")
        try:
            directions = [self._direction(value) for value in (*linear, *angular)]
        except (TypeError, ValueError) as exc:
            return self._rejected("invalid_cartesian_jog", str(exc))
        if self.enabled and self.deadman and not self.freedrive:
            try:
                frame_id = self._validate_frame_id(
                    payload.get("frame_id", self._base_frame_id)
                )
            except ValueError as exc:
                return self._rejected("invalid_cartesian_jog", str(exc))
            if frame_id in (self._tcp_frame_id, "tool0", "tcp"):
                mode = "tcp"
            elif frame_id in (self._base_frame_id, "base"):
                mode = "base"
            else:
                return self._rejected(
                    "invalid_cartesian_jog",
                    "frame_id must match the selected TCP or base reference frame",
                )
            result = self._set_mode(mode)
            if not result["accepted"]:
                return result
            msg = TwistStamped()
            msg.header.frame_id = frame_id
            (msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z,
             msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z) = directions
            self._twist_pub.publish(msg)
            self._motion_kind = "twist"
            self._motion_active = True
            self.last_motion_command = time.monotonic()
        return {"accepted": True}

    def _base_joystick(self, payload):
        try:
            velocity = parse_base_joystick(
                payload, self.base_max_linear_speed, self.base_max_angular_speed
            )
        except (TypeError, ValueError) as exc:
            return self._rejected("invalid_base_joystick", str(exc))
        with self._lock:
            self._base_velocity = velocity
            self._last_base_command = time.monotonic()
        return {"accepted": True}

    def publish_base_velocity(self):
        with self._lock:
            velocity = self._base_velocity
            if time.monotonic() - self._last_base_command > self.command_timeout_sec:
                velocity = [0.0, 0.0, 0.0]
                self._base_velocity = velocity
            msg = Twist()
            msg.linear.x, msg.linear.y = velocity[0], velocity[1]
            msg.angular.z = velocity[2]
            self._base_cmd_vel_pub.publish(msg)

    def command(self, name, payload):
        with self._lock:
            if name in {
                "teleoperation.enable", "teleoperation.set_mode", "teleoperation.set_speed",
                "teleoperation.deadman", "teleoperation.freedrive",
                "arm.joint_jog", "arm.cartesian_jog",
            }:
                availability = self.availability()
                if not availability["available"]:
                    return {"accepted": False, "error": availability["error"]}
            if name == "teleoperation.enable":
                return self._request_teleoperation(True)
            if name == "teleoperation.disable":
                self.deadman = False
                self.freedrive = False
                self._publish_bool(self._deadman_pub, False)
                self._publish_bool(self._freedrive_pub, False)
                self._publish_zero_motion()
                return self._request_teleoperation(False)
            if name == "teleoperation.deadman":
                active = bool(payload.get("active", False))
                if active and self._reference_frame_update_pending:
                    return self._rejected(
                        "reference_frame_update_busy",
                        "Wait for the reference-frame update before enabling deadman",
                    )
                self.deadman = active
                self._publish_bool(self._deadman_pub, self.deadman)
                self.last_deadman = time.monotonic()
                if not self.deadman:
                    self._publish_zero_motion()
                    self.last_status_reason = "deadman_released"
                else:
                    self.last_status_reason = "deadman_active"
                return {"accepted": True}
            if name == "teleoperation.freedrive":
                active = bool(payload.get("active", False))
                if active and self._reference_frame_update_pending:
                    return self._rejected(
                        "reference_frame_update_busy",
                        "Wait for the reference-frame update before enabling freedrive",
                    )
                self.freedrive = active
                self._publish_bool(self._freedrive_pub, self.freedrive)
                self.last_freedrive_command = time.monotonic()
                if self.freedrive:
                    self._publish_zero_motion()
                self.last_status_reason = "freedrive_active" if self.freedrive else "freedrive_released"
                return {"accepted": True}
            if name == "teleoperation.set_mode":
                return self._set_mode(payload.get("mode", self.mode))
            if name == "teleoperation.set_reference_frame":
                return self._rejected(
                    "async_command_required",
                    "Use the WebSocket interface to change teleoperation reference frames",
                )
            if name == "teleoperation.set_speed":
                try:
                    percentage = float(payload.get("percentage", self.speed_percentage))
                except (TypeError, ValueError):
                    return self._rejected("invalid_speed", "percentage must be numeric")
                if not math.isfinite(percentage) or not 0.0 <= percentage <= 100.0:
                    return self._rejected("invalid_speed", "percentage must be between 0 and 100")
                self.speed_percentage = percentage
                self._speed_was_set_by_hmi = True
                self._pending_speed_update = True
                self._publish_speed_update()
                self.last_status_reason = "speed_changed"
                return {"accepted": True}
            if name == "arm.joint_jog":
                return self._joint_jog(payload)
            if name == "arm.cartesian_jog":
                return self._cartesian_jog(payload)
            if name == "base.joystick":
                return self._base_joystick(payload)
            return self._rejected("unsupported_command", f"{name} is not supported by the teleoperation node")

    def tick(self, dt):
        del dt
        self._request_teleoperation_parameters()
        now = time.monotonic()
        with self._lock:
            if self.deadman and now - self.last_deadman > self.command_timeout_sec:
                self.deadman = False
                self._publish_bool(self._deadman_pub, False)
                self._publish_zero_motion()
                self.last_status_reason = "deadman_timeout"
            if self.freedrive and now - self.last_freedrive_command > self.command_timeout_sec:
                self.freedrive = False
                self._publish_bool(self._freedrive_pub, False)
                self.last_status_reason = "freedrive_timeout"
            if self._motion_active and now - self.last_motion_command > self.command_timeout_sec:
                self._publish_zero_motion()

    def take_events(self):
        return []

    def snapshot(self):
        with self._lock:
            availability = self.availability()
            return {
                "joint_names": list(JOINT_NAMES),
                "positions": list(self._positions),
                "velocities": list(self._velocities),
                "feedback_available": self._feedback_available,
                "frame_id": "robot_arm_base_link",
                "tool_frame": "robot_arm_tool0",
                "teleoperation": {
                    **availability,
                    "enabled": self.enabled,
                    "active": self.enabled and self.deadman and not self.freedrive,
                    "deadman": self.deadman,
                    "freedrive": self.freedrive,
                    "mode": self.mode if availability["available"] else "unknown",
                    "speed_percentage": self.speed_percentage if availability["available"] else None,
                    "safety": "unknown",
                    "reason": self.last_status_reason,
                },
            }