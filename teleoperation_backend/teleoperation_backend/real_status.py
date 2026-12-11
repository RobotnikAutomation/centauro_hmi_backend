import json

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile
from robotnik_battery_msgs.msg import BatteryStatus
from robotnik_hardware_msgs.msg import MotorStatusArray
from robotnik_safety_msgs.msg import SafetyModeStatus
from rosidl_runtime_py.convert import message_to_ordereddict
from std_msgs.msg import Bool
from std_msgs.msg import String
from ur_dashboard_msgs.msg import RobotMode, SafetyMode
from ur_msgs.msg import ToolDataMsg

from .camera import ImageStreamBridge


class RealStatusBridge(ImageStreamBridge):
    """Caches real robot status and camera frames for WebSocket publication."""

    STATUS_TOPICS = (
        ("base_status", MotorStatusArray, "robot.base_status_topic"),
        ("robot_mode", RobotMode, "robot.robot_mode_topic"),
        ("robot_program_running", Bool, "robot.robot_program_running_topic"),
        ("safety_mode", SafetyMode, "robot.safety_mode_topic"),
        ("tool_data", ToolDataMsg, "robot.tool_data_topic"),
        ("safety_module_status", SafetyModeStatus, "robot.safety_module_status_topic"),
    )
    LATCHED_STATUS_KEYS = {"robot_mode", "robot_program_running", "safety_mode"}

    def __init__(self, node, image_streams, battery_topic, status_topics, sensor_availability=None):
        super().__init__(node, image_streams, sensor_availability)
        if sensor_availability is not None:
            sensor_availability.register('battery', battery_topic)
        self._battery = None
        self._status = {}
        self._robot_status = None
        self._constraints = None
        self._status_subscriptions = []
        self._status_subscriptions.append(
            node.create_subscription(
                String, "/centauro/hmi/robot_status",
                self._robot_status_callback,
                QoSProfile(
                    history=HistoryPolicy.KEEP_LAST,
                    depth=10,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                ),
            )
        )
        self._status_subscriptions.append(
            node.create_subscription(
                String, "/centauro/hmi/constraints",
                self._constraints_callback,
                QoSProfile(
                    history=HistoryPolicy.KEEP_LAST,
                    depth=10,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                ),
            )
        )

        self._battery_subscription = node.create_subscription(
            BatteryStatus, battery_topic, self._battery_callback, 10
        )
        for key, message_type, parameter_name in self.STATUS_TOPICS:
            topic = status_topics[parameter_name]
            qos = 10
            if key in self.LATCHED_STATUS_KEYS:
                qos = QoSProfile(
                    history=HistoryPolicy.KEEP_LAST,
                    depth=10,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                )
            self._status_subscriptions.append(
                node.create_subscription(
                    message_type,
                    topic,
                    lambda msg, status_key=key: self._status_callback(status_key, msg),
                    qos,
                )
            )

    def _battery_callback(self, msg):
        battery = message_to_ordereddict(msg)
        with self._lock:
            self._battery = dict(battery)
        if self._sensor_availability is not None:
            self._sensor_availability.received('battery')

    def _status_callback(self, key, msg):
        status = message_to_ordereddict(msg)
        with self._lock:
            self._status[key] = dict(status)

    def _robot_status_callback(self, msg):
        try:
            status = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            return
        if isinstance(status, dict):
            with self._lock:
                self._robot_status = dict(status)

    def _constraints_callback(self, msg):
        try:
            constraints = json.loads(msg.data)
        except (json.JSONDecodeError, TypeError):
            return
        if isinstance(constraints, dict):
            with self._lock:
                self._constraints = dict(constraints)

    def snapshot(self):
        with self._lock:
            battery = dict(self._battery) if self._battery is not None else None
            status = {key: dict(value) for key, value in self._status.items()}
            images = self._take_images_locked()

        robot_status = dict(status)
        if battery is not None:
            robot_status["battery"] = battery
            robot_status["battery_percentage"] = battery.get("level")
        external_status = getattr(self, "_robot_status", None)
        if external_status is not None:
            robot_status.update(external_status)
        return robot_status, images

    def snapshot_constraints(self):
        with self._lock:
            constraints = getattr(self, "_constraints", None)
            return dict(constraints) if constraints is not None else None