"""Approved arm goals and execution control, independent of the transport."""

from collections import OrderedDict
from copy import deepcopy
from dataclasses import dataclass
from functools import partial
import math
import threading
import time
from typing import Any, Callable
import uuid

from action_msgs.msg import GoalStatus
from manipulation_msgs.action import AbortArmTrajectories, MoveToUniversalGoal
from manipulation_msgs.msg import ArmTrajectoryPreview
from manipulation_msgs.srv import ApproveArmTrajectory
from rclpy.action import ActionClient
from rclpy.action.client import ClientGoalHandle
from rclpy.clock import Clock, ClockType
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.validate_full_topic_name import validate_full_topic_name
from rosidl_runtime_py.convert import message_to_ordereddict
from std_srvs.srv import Trigger
from unique_identifier_msgs.msg import UUID


PARAMETER_DEFAULTS = {
    'move_action_name': '/robot/arm/move_arm_universal_interface/move_to_universal_goal',
    'approve_service_name': '/robot/arm/move_arm_universal_interface/approve_plan',
    'preview_topic_name': '/robot/arm/move_arm_universal_interface/planned_trajectory',
    'abort_action_name': '/robot/arm/manipulation_handle/abort_arm_trajectories',
    'resume_service_name': '/robot/arm/manipulation_handle/resume_execution',
    'response_timeout_sec': 5.0,
    'default_velocity': 0.2,
    'default_acceleration': 0.2,
}
GOAL_TYPES = {
    'arm.plan_to_named_pose': 'JOINTS',
    'poses.execute': 'JOINTS',
    'arm.plan_to_joint_configuration': 'JOINTS',
    'arm.plan_to_cartesian_quaternion': 'CARTESIAN_QUATERNION',
    'arm.plan_to_cartesian_rpy': 'CARTESIAN_RPY',
    'arm.plan_to_cartesian_euler_xyz': 'CARTESIAN_EULER_XYZ',
}
CONFIRM_COMMANDS = {
    'arm.confirm_plan', 'arm.execute_trajectory', 'arm.execute_pending_trajectory',
}
CANCEL_COMMANDS = {'arm.cancel_plan', 'operation.cancel'}
COMMANDS = set(GOAL_TYPES) | CONFIRM_COMMANDS | CANCEL_COMMANDS | {
    'arm.get_planned_trajectory', 'arm.abort_execution', 'arm.resume_execution',
    'arm.trajectory_deadman',
}
PHASES = {'PLANNING', 'WAITING_FOR_APPROVAL', 'QUEUED', 'EXECUTING', 'STOPPING'}


def finite_number(value: Any, name: str, *, positive: bool = False) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f'{name} must be a finite number')
    try:
        number = float(value)
    except OverflowError as exc:
        raise ValueError(f'{name} is too large') from exc
    if not math.isfinite(number) or (positive and number <= 0.0):
        raise ValueError(f'{name} must be {"positive and " if positive else ""}finite')
    return number


def resolve_route(payload: dict[str, Any]) -> tuple[str, str]:
    """Keep future route selection independent of target representation."""
    planner = payload.get('planner_type', 'ROS')
    execution = payload.get('execution_type', 'ROS')
    if planner != 'ROS' or execution != 'ROS':
        raise ValueError('Execution approval currently requires ROS planning and ROS execution')
    if payload.get('require_execution_approval', True) is not True:
        raise ValueError('Execution approval cannot be disabled')
    return planner, execution


def build_goal(name: str, payload: dict[str, Any], velocity: float,
               acceleration: float) -> MoveToUniversalGoal.Goal:
    """Validate one explicit target format without doing pose lookup or IK."""
    goal = MoveToUniversalGoal.Goal()
    goal.planner_type, goal.execution_type = resolve_route(payload)
    goal.require_execution_approval = True
    goal.pose_type = GOAL_TYPES[name]
    if payload.get('pose_type', goal.pose_type) != goal.pose_type:
        raise ValueError(f'{name} requires pose_type {goal.pose_type}')
    if any(key in payload for key in ('frame_id', 'goal', 'goal_pose_name', 'trajectory')):
        raise ValueError('Use the endpoint target fields; frame overrides and uploaded goals are unsupported')
    for key, default in (('velocity', velocity), ('acceleration', acceleration)):
        value = finite_number(payload.get(key, default), key, positive=True)
        if value > 3.4028234663852886e38:
            raise ValueError(f'{key} exceeds the ROS float32 range')
        setattr(goal, key, value)
    start_name = payload.get('start_pose_name', '')
    start_type = payload.get('start_pose_type', '')
    if not isinstance(start_name, str) or not isinstance(start_type, str):
        raise ValueError('start_pose_name and start_pose_type must be strings')
    if start_name:
        if not start_name.strip() or start_type not in {
                'JOINTS', 'CARTESIAN_RPY', 'CARTESIAN_QUATERNION'}:
            raise ValueError('A named start pose requires a supported start_pose_type')
    elif start_type:
        raise ValueError('start_pose_type requires start_pose_name')
    goal.start_pose_name, goal.start_pose_type = start_name, start_type

    named = name in {'arm.plan_to_named_pose', 'poses.execute'}
    target_fields = {'pose_name', 'positions', 'position', 'orientation', 'rotation'}
    allowed = {'pose_name'} if named else (
        {'positions'} if goal.pose_type == 'JOINTS' else
        {'position', 'orientation' if goal.pose_type == 'CARTESIAN_QUATERNION' else 'rotation'})
    if (target_fields - allowed) & payload.keys():
        raise ValueError('Do not combine different target formats')
    common_fields = {
        'name', 'operation_id', 'pose_type', 'planner_type', 'execution_type',
        'require_execution_approval', 'velocity', 'acceleration',
        'start_pose_name', 'start_pose_type',
    }
    if set(payload) - common_fields - allowed:
        raise ValueError('Unsupported goal fields: ' + ', '.join(sorted(set(payload) - common_fields - allowed)))
    if named:
        pose_name = payload.get('pose_name')
        if not isinstance(pose_name, str) or not pose_name.strip():
            raise ValueError('pose_name must be a non-empty string')
        goal.goal_pose_name = pose_name
    elif goal.pose_type == 'JOINTS':
        positions = payload.get('positions')
        if not isinstance(positions, list) or len(positions) != 6:
            raise ValueError('positions must contain exactly six joint positions')
        goal.goal.joints_goal.position = [
            finite_number(value, 'positions') for value in positions]
    else:
        _fill_vector(goal.goal.translation_goal, payload.get('position'), ('x', 'y', 'z'), 'position')
        if goal.pose_type == 'CARTESIAN_QUATERNION':
            _fill_vector(goal.goal.quaternion_rotation_goal, payload.get('orientation'),
                         ('x', 'y', 'z', 'w'), 'orientation')
            if not any(getattr(goal.goal.quaternion_rotation_goal, key) for key in ('x', 'y', 'z', 'w')):
                raise ValueError('orientation must be a nonzero quaternion')
        elif goal.pose_type == 'CARTESIAN_RPY':
            _fill_vector(goal.goal.rpy_rotation_goal, payload.get('rotation'),
                         ('roll', 'pitch', 'yaw'), 'rotation')
        else:
            _fill_vector(goal.goal.xyz_euler_rotation_goal, payload.get('rotation'),
                         ('x', 'y', 'z'), 'rotation')
    return goal


def _fill_vector(target: Any, values: Any, keys: tuple[str, ...], name: str) -> None:
    if not isinstance(values, dict) or set(values) != set(keys):
        raise ValueError(f'{name} must contain exactly {", ".join(keys)}')
    for key in keys:
        setattr(target, key, finite_number(values[key], f'{name}.{key}'))


@dataclass
class ArmOperation:
    operation_id: str
    trajectory_id: str
    request_id: Any
    goal: MoveToUniversalGoal.Goal
    deadline: float
    handle: ClientGoalHandle | None = None
    state: str = 'SUBMITTING'
    final: bool = False
    cancel_requested: bool = False
    cancel_sent: bool = False
    cancel_request_id: Any = None
    approval_sent: bool = False
    acceptance_timed_out: bool = False
    preview_finished: bool = False
    preview: dict[str, Any] | None = None
    supervisor: object | None = None
    cancel_retry_at: float = 0.0


@dataclass
class TrajectoryHeartbeat:
    received_at: float
    active: bool


@dataclass
class PendingResponse:
    future: Any
    deadline: float
    complete: Callable
    expired: Callable


class ArmGoalsBridge:
    """Own approved goals and connection-scoped trajectory supervision."""

    def __init__(self, node, publish_event, parameters=None, *,
                 command_timeout_sec=0.5, action_client=None, approve_client=None,
                 abort_client=None, resume_client=None):
        self._deadman_timeout = finite_number(
            command_timeout_sec, 'command_timeout_sec', positive=True)
        config = dict(PARAMETER_DEFAULTS)
        if parameters is not None:
            config.update(parameters)
        for key, value in config.items():
            if key.endswith('_name'):
                if not isinstance(value, str) or not value.startswith('/'):
                    raise ValueError(f'arm_goals.{key} must be fully qualified')
                validate_full_topic_name(value)
            else:
                number = finite_number(value, f'arm_goals.{key}', positive=True)
                if key in {'default_velocity', 'default_acceleration'} and number > 3.4028234663852886e38:
                    raise ValueError(f'arm_goals.{key} exceeds the ROS float32 range')
                config[key] = number
        self._timeout = config['response_timeout_sec']
        self._move_action_name = config['move_action_name']
        self._approve_service_name = config['approve_service_name']
        self._velocity = config['default_velocity']
        self._acceleration = config['default_acceleration']
        self._publish = publish_event
        self._logger = node.get_logger()
        self._lock = threading.RLock()
        self._operations: OrderedDict[str, ArmOperation] = OrderedDict()
        self._pending: dict[str, PendingResponse] = {}
        self._external_preview = None
        self._blocked = False
        self._closing = False
        self._abort_id = None
        self._abort_request_id = None
        self._abort_deadline = None
        self._resume_id = None
        self._resume_deadline = None
        self._resume_request_id = None
        self._stop_generation = 0
        self._stop_required = False
        self._stop_reasons: list[str] = []
        self._abort_inflight = False
        self._abort_retry_at = 0.0
        self._reassert_abort = False
        self._heartbeats: dict[object, TrajectoryHeartbeat] = {}
        self._deadman_status = self._deadman_payload(None, False, 'inactive', False)
        self._action = action_client if action_client is not None else ActionClient(
            node, MoveToUniversalGoal, config['move_action_name'])
        self._approve = approve_client if approve_client is not None else node.create_client(
            ApproveArmTrajectory, config['approve_service_name'])
        self._abort = abort_client if abort_client is not None else ActionClient(
            node, AbortArmTrajectories, config['abort_action_name'])
        self._resume = resume_client if resume_client is not None else node.create_client(
            Trigger, config['resume_service_name'])
        self._subscription = node.create_subscription(
            ArmTrajectoryPreview, config['preview_topic_name'], self._preview,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self._timer = node.create_timer(
            min(0.05, self._deadman_timeout / 5), self._expire, clock=self._steady_clock)

    @staticmethod
    def _rejected(code, message):
        return {'accepted': False, 'error': {'code': code, 'message': message}}

    def command(self, name, payload, request_id=None, owner=None):
        """Only live connection authorization may start or approve a workflow."""
        with self._lock:
            self._check_deadman(time.monotonic())
        if name == 'arm.trajectory_deadman':
            return self._heartbeat(payload, owner)
        if name in GOAL_TYPES:
            return self._plan(name, payload, request_id, owner)
        if name == 'arm.abort_execution':
            with self._lock:
                return self._request_stop('operator_abort', request_id)
        if name == 'arm.resume_execution':
            return self._resume_execution(payload, request_id)
        if name in CONFIRM_COMMANDS | {'arm.get_planned_trajectory'}:
            if not self._action.server_is_ready():
                return self._rejected(
                    'arm_action_unavailable',
                    f'Universal arm action server is unavailable: {self._move_action_name}',
                )
        with self._lock:
            operation = self._find(payload)
            if operation is None:
                return self._rejected('unknown_arm_plan', 'Both exact operation_id and trajectory_id are required')
            if name == 'arm.get_planned_trajectory':
                if operation.preview is None:
                    return self._rejected('arm_plan_not_ready', 'No generated plan is available')
                return {'accepted': True, 'result': deepcopy(operation.preview)}
            if operation.final:
                return self._rejected('arm_plan_finished', 'This operation has already finished')
            if name in CONFIRM_COMMANDS:
                return self._confirm(operation, payload, request_id, owner)
            if name in CANCEL_COMMANDS:
                return self._cancel(operation, request_id)
        return self._rejected('unsupported_command', f'Unsupported arm command: {name}')

    def availability(self):
        """Report planner/approval readiness independently of Servo and stop controls."""
        planning = self._action.server_is_ready()
        execution = planning and self._approve.service_is_ready()
        error = None
        if not planning:
            error = {
                'code': 'arm_action_unavailable',
                'message': f'Universal arm action server is unavailable: {self._move_action_name}',
            }
        elif not execution:
            error = {
                'code': 'arm_approval_unavailable',
                'message': f'Arm approval service is unavailable: {self._approve_service_name}',
            }
        return {
            'available': bool(execution), 'planning_available': bool(planning),
            'execution_available': bool(execution), 'error': error,
        }

    def _fresh(self, owner, now):
        heartbeat = self._heartbeats.get(owner)
        return (owner is not None and heartbeat is not None and heartbeat.active
                and now - heartbeat.received_at <= self._deadman_timeout)

    def _deadman_payload(self, operation, active, reason, stop_requested):
        return {
            'operation_id': operation.operation_id if operation is not None else None,
            'trajectory_id': operation.trajectory_id if operation is not None else None,
            'active': active, 'reason': reason, 'timeout_sec': self._deadman_timeout,
            'stop_requested': stop_requested,
            'abort_id': self._abort_id if stop_requested else None,
        }

    def _deadman_event(self, operation, active, reason, stop_requested=False):
        payload = self._deadman_payload(operation, active, reason, stop_requested)
        # Idle clients must not overwrite the bound workflow's public status.
        if operation is not None or not any(
                not op.final and op.supervisor is not None for op in self._operations.values()):
            self._deadman_status = payload
        self._publish('trajectory_deadman_status', payload)

    def _heartbeat(self, payload, owner):
        if owner is None:
            return self._rejected('trajectory_deadman_connection_required',
                                  'Trajectory deadman requires a WebSocket connection')
        if not isinstance(payload.get('active'), bool) or set(payload) - {'name', 'active'}:
            return self._rejected('invalid_trajectory_deadman', 'Supply only active: true or false')
        with self._lock:
            self._check_deadman(time.monotonic())
            active = payload['active']
            if active and (self._blocked or self._closing or self._resume_id is not None):
                return self._rejected('arm_execution_blocked', 'Resume explicitly before rearming trajectory deadman')
            previous = self._heartbeats.get(owner)
            self._heartbeats[owner] = TrajectoryHeartbeat(time.monotonic(), active)
            operation = next((op for op in self._operations.values()
                              if not op.final and op.supervisor is owner), None)
            if not active and operation is not None:
                self._request_stop('trajectory_deadman_released', None)
            elif previous is None or previous.active != active:
                self._deadman_event(operation, active, 'active' if active else 'released')
        return {'accepted': True}

    def _check_deadman(self, now):
        for operation in tuple(self._operations.values()):
            if (not operation.final and operation.supervisor is not None
                    and not self._fresh(operation.supervisor, now)):
                self._request_stop('trajectory_deadman_timeout', None)
        for heartbeat in self._heartbeats.values():
            if heartbeat.active and now - heartbeat.received_at > self._deadman_timeout:
                heartbeat.active = False
                self._deadman_event(None, False, 'trajectory_deadman_timeout')

    def disconnect_owner(self, owner):
        """Losing supervision stops motion; unrelated clients do not affect it."""
        if owner is None:
            return
        with self._lock:
            heartbeat = self._heartbeats.pop(owner, None)
            supervised = False
            for operation in tuple(self._operations.values()):
                if not operation.final and operation.supervisor is owner:
                    supervised = True
                    self._request_stop('trajectory_deadman_disconnected', None)
            if not supervised and heartbeat is not None and heartbeat.active:
                self._deadman_event(None, False, 'trajectory_deadman_disconnected')

    def _find(self, payload):
        operation_id, trajectory_id = payload.get('operation_id'), payload.get('trajectory_id')
        if not isinstance(operation_id, str) or not isinstance(trajectory_id, str):
            return None
        operation = self._operations.get(operation_id)
        return operation if operation is not None and operation.trajectory_id == trajectory_id else None

    def _plan(self, name, payload, request_id, owner):
        try:
            goal = build_goal(name, payload, self._velocity, self._acceleration)
            operation_id = payload.get('operation_id', str(uuid.uuid4()))
            if not isinstance(operation_id, str) or not operation_id.strip():
                raise ValueError('operation_id must be a non-empty string')
        except ValueError as exc:
            return self._rejected('invalid_arm_goal', str(exc))
        with self._lock:
            self._check_deadman(time.monotonic())
            if self._closing or self._blocked or self._resume_id is not None:
                return self._rejected('arm_execution_blocked', 'Execution is blocked; explicit operator resume is required')
            if operation_id in self._operations:
                return self._rejected('duplicate_arm_operation', 'operation_id has already been used')
            if any(not op.final for op in self._operations.values()):
                return self._rejected('arm_goal_busy', 'Another approval workflow is active')
            if not self._action.server_is_ready():
                return self._rejected('arm_action_unavailable', 'Universal arm action server is unavailable')
            if not self._fresh(owner, time.monotonic()):
                return self._rejected('trajectory_deadman_required', 'A fresh trajectory deadman on this connection is required before planning')
            identifier = uuid.uuid4()
            operation = ArmOperation(
                operation_id, str(identifier), request_id, goal, time.monotonic() + self._timeout,
                supervisor=owner)
            self._operations[operation_id] = operation
            try:
                future = self._action.send_goal_async(
                    goal, goal_uuid=UUID(uuid=list(identifier.bytes)),
                    feedback_callback=partial(self._feedback, operation))
            except (RuntimeError, ValueError, TypeError) as exc:
                self._operations.pop(operation_id)
                return self._rejected('arm_goal_dispatch_failed', str(exc))
            self._deadman_event(operation, True, 'goal_submitted')
        future.add_done_callback(partial(self._goal_response, operation))
        return {'accepted': True, 'result': self._ids(operation)}

    @staticmethod
    def _ids(operation):
        return {'operation_id': operation.operation_id, 'trajectory_id': operation.trajectory_id}

    def _status(self, operation, *, error=None, code=None, success=None):
        payload = {
            **self._ids(operation), 'request_id': operation.request_id,
            'state': operation.state, 'final': operation.final,
            'status': {
                'SUCCEEDED': 'succeeded', 'CANCELLED': 'cancelled', 'FAILED': 'failed',
            }.get(operation.state, operation.state.lower()),
            'planner_type': operation.goal.planner_type,
            'execution_type': operation.goal.execution_type,
            'pose_type': operation.goal.pose_type,
        }
        if error is not None:
            payload['error'] = error
        if code is not None:
            payload['code'] = code
        if success is not None:
            payload['success'] = success
        self._publish('operation_status', payload)

    def _finish(self, operation, state, *, error=None, code=None, success=False):
        with self._lock:
            if operation.final:
                return
            operation.final, operation.state = True, state
            operation.supervisor = None
            self._deadman_event(operation, False, 'operation_finished')
            self._clear_preview(operation)
            self._status(operation, error=error, code=code, success=success)
            # Keep a bounded history for stale-ID rejection and finished preview queries.
            while len(self._operations) > 128:
                self._operations.popitem(last=False)

    def _goal_response(self, operation, future):
        error = future.exception()
        if error is not None:
            self._finish(operation, 'FAILED', error={'code': 'arm_goal_failed', 'message': str(error)})
            return
        handle = future.result()
        if handle is None or not handle.accepted:
            self._finish(operation, 'FAILED', error={'code': 'arm_goal_rejected', 'message': 'Universal action rejected the goal'})
            return
        with self._lock:
            operation.handle = handle
            try:
                result = handle.get_result_async()
            except RuntimeError as exc:
                self._status(operation, error={'code': 'arm_result_unavailable', 'message': str(exc)})
                canceled = self._cancel(operation, None)
                if not canceled['accepted']:
                    self._status(operation, error=canceled['error'])
                return
            result.add_done_callback(partial(self._result, operation))
            if not operation.final and (operation.cancel_requested or self._closing):
                canceled = self._cancel(operation, operation.cancel_request_id)
                if not canceled['accepted']:
                    self._status(operation, error=canceled['error'])

    def _result(self, operation, future):
        error = future.exception()
        if error is not None:
            # A lost result is not proof that the arm stopped; keep the workflow reserved.
            with self._lock:
                operation.state = 'UNKNOWN'
                self._status(operation, error={'code': 'arm_result_unavailable', 'message': str(error)})
                canceled = self._cancel(operation, None)
                if not canceled['accepted']:
                    self._status(operation, error=canceled['error'])
            return
        response = future.result()
        result = response.result
        success = response.status == GoalStatus.STATUS_SUCCEEDED and result.success == 1
        state = 'SUCCEEDED' if success else (
            'CANCELLED' if response.status == GoalStatus.STATUS_CANCELED else 'FAILED')
        self._finish(operation, state, code=int(result.code), success=success,
                     error=None if success or state == 'CANCELLED' else {
                         'code': 'arm_execution_failed', 'message': f'Universal arm result code: {result.code}'})

    def _feedback(self, operation, message):
        with self._lock:
            state = message.feedback.state
            if operation.final or operation.preview_finished:
                return
            if operation.cancel_requested and state != 'STOPPING':
                return
            if (operation.cancel_requested or operation.approval_sent) and state == 'WAITING_FOR_APPROVAL':
                return
            if state in PHASES:
                operation.state = state
                self._status(operation)

    def _preview(self, message):
        if message.state != 'FINISHED' and not self._action.server_is_ready():
            return
        identifier = str(uuid.UUID(bytes=bytes(message.goal_info.goal_id.uuid)))
        display = message_to_ordereddict(message.trajectory)
        with self._lock:
            operation = next((op for op in self._operations.values()
                              if op.trajectory_id == identifier), None)
            if operation is not None and operation.final:
                return
            if operation is not None and operation.preview_finished and message.state != 'FINISHED':
                return
            approvable = message.state == 'WAITING_FOR_APPROVAL' and bool(display['trajectory'])
            payload = {
                'operation_id': operation.operation_id if operation is not None else None,
                'trajectory_id': identifier,
                'request_id': operation.request_id if operation is not None else None,
                'state': message.state, 'approvable': approvable and operation is not None,
                'display_trajectory': display,
                'trajectory': display['trajectory'][0]['joint_trajectory'] if display['trajectory'] else None,
            }
            if operation is None:
                self._external_preview = payload
            else:
                if message.state == 'FINISHED':
                    operation.preview_finished = True
                if operation.cancel_requested or operation.approval_sent:
                    payload['approvable'] = False
                    if message.state == 'WAITING_FOR_APPROVAL':
                        return
                operation.preview = payload
                if message.state in PHASES:
                    operation.state = 'STOPPING' if operation.cancel_requested else message.state
            self._publish('planned_trajectory', payload)

    def _clear_preview(self, operation):
        if operation.preview is not None:
            display = deepcopy(operation.preview['display_trajectory'])
            display['trajectory'] = []
            operation.preview.update(
                state='FINISHED', approvable=False, trajectory=None,
                display_trajectory=display)
            self._publish('planned_trajectory', operation.preview)

    def _confirm(self, operation, payload, request_id, owner):
        self._check_deadman(time.monotonic())
        if any(key in payload for key in ('trajectory', 'planner_type', 'execution_type', 'pose_type')):
            return self._rejected('invalid_arm_confirmation', 'Confirmation cannot upload a trajectory or change its route')
        if (self._blocked or operation.cancel_requested or operation.approval_sent
                or operation.handle is None or operation.state != 'WAITING_FOR_APPROVAL'
                or operation.preview is None or not operation.preview['approvable']):
            return self._rejected('arm_plan_not_approvable', 'The exact plan is not waiting for approval')
        if not self._approve.service_is_ready():
            return self._rejected('arm_approval_unavailable', 'Approval service is unavailable')
        if not self._fresh(owner, time.monotonic()):
            return self._rejected('trajectory_deadman_required', 'Confirming connection must have a fresh trajectory deadman')
        request = ApproveArmTrajectory.Request()
        request.goal_info.goal_id.uuid = list(uuid.UUID(operation.trajectory_id).bytes)
        try:
            future = self._approve.call_async(request)
        except RuntimeError as exc:
            return self._rejected('arm_approval_failed', str(exc))
        operation.supervisor = owner
        self._deadman_event(operation, True, 'confirmation_supervisor')
        operation.approval_sent = True
        operation.preview['approvable'] = False
        self._watch(f'approve:{operation.trajectory_id}', future,
                    partial(self._approval_response, operation, request_id),
                    partial(self._approval_timeout, operation, request_id))
        return {'accepted': True, 'result': self._ids(operation)}

    def _approval_response(self, operation, request_id, future):
        error = future.exception()
        response = future.result() if error is None else None
        success = response is not None and response.success
        self._publish('arm_plan_confirmation', {
            **self._ids(operation), 'request_id': request_id, 'success': bool(success),
            'message': str(error) if error is not None else response.message,
            **({} if success else {'error': {
                'code': 'arm_approval_failed',
                'message': str(error) if error is not None else response.message}}),
        })
        if not success:
            with self._lock:
                operation.approval_sent = False
                if operation.preview is not None:
                    operation.preview['approvable'] = False
            if error is not None:
                self._approval_timeout(operation, request_id)

    def _approval_timeout(self, operation, request_id):
        self._publish('arm_plan_confirmation', {
            **self._ids(operation), 'request_id': request_id, 'success': False,
            'error': {'code': 'arm_approval_unconfirmed',
                      'message': 'Approval outcome is unknown; cancellation requested, motion may have started'},
        })
        with self._lock:
            if not operation.final:
                canceled = self._cancel(operation, request_id)
                if not canceled['accepted']:
                    self._status(operation, error=canceled['error'])

    def _cancel(self, operation, request_id):
        operation.cancel_requested = True
        operation.cancel_request_id = request_id
        if operation.preview is not None:
            operation.preview['approvable'] = False
        if operation.handle is not None and not operation.cancel_sent:
            operation.cancel_retry_at = time.monotonic() + 0.5
            try:
                future = operation.handle.cancel_goal_async()
            except RuntimeError as exc:
                return self._rejected('arm_cancel_failed', str(exc))
            operation.cancel_sent = True
            operation.state = 'STOPPING'
            self._watch(f'cancel:{operation.trajectory_id}', future,
                        partial(self._cancel_response, operation, request_id),
                        partial(self._cancel_timeout, operation, request_id))
        return {'accepted': True, 'result': self._ids(operation)}

    def _cancel_response(self, operation, request_id, future):
        error = future.exception()
        response = future.result() if error is None else None
        success = response is not None and any(
            bytes(info.goal_id.uuid) == uuid.UUID(operation.trajectory_id).bytes
            for info in response.goals_canceling)
        self._publish('arm_plan_cancellation', {
            **self._ids(operation), 'request_id': request_id, 'success': bool(success),
            'final': False,
            **({} if success else {'error': {
                'code': 'arm_cancel_failed',
                'message': str(error) if error is not None else 'Action server rejected cancellation'}}),
        })
        if not success:
            with self._lock:
                operation.cancel_sent = False

    def _cancel_timeout(self, operation, request_id):
        self._publish('arm_plan_cancellation', {
            **self._ids(operation), 'request_id': request_id, 'success': False, 'final': False,
            'error': {'code': 'arm_cancel_unconfirmed', 'message': 'Cancellation response timed out; stop is not confirmed'},
        })
        with self._lock:
            operation.cancel_sent = False

    def _watch(self, key, future, complete, expired):
        self._pending[key] = PendingResponse(future, time.monotonic() + self._timeout, complete, expired)
        future.add_done_callback(partial(self._complete_pending, key))

    def _complete_pending(self, key, future):
        with self._lock:
            pending = self._pending.get(key)
            # A timed-out call may finish after a retry registered the same operation key.
            if pending is not None and pending.future is future:
                self._pending.pop(key)
                pending.complete(future)

    def _expire(self):
        with self._lock:
            now = time.monotonic()
            if not self._action.server_is_ready():
                self._external_preview = None
                if any(not op.final and not op.cancel_requested for op in self._operations.values()):
                    self._request_stop('arm_action_unavailable', None)
            self._check_deadman(now)
            for operation in tuple(self._operations.values()):
                if (not operation.final and operation.handle is None
                        and not operation.acceptance_timed_out and now >= operation.deadline):
                    operation.acceptance_timed_out = True
                    operation.cancel_requested = True
                    operation.state = 'UNKNOWN'
                    self._status(operation, error={
                        'code': 'arm_goal_response_timeout',
                        'message': 'Goal acceptance is unknown; late acceptance will be canceled'})
                if (self._blocked and not operation.final and operation.cancel_requested
                        and not operation.cancel_sent and operation.handle is not None
                        and now >= operation.cancel_retry_at):
                    canceled = self._cancel(operation, operation.cancel_request_id)
                    if not canceled['accepted']:
                        self._status(operation, error=canceled['error'])
            for key, pending in tuple(self._pending.items()):
                if now >= pending.deadline:
                    self._pending.pop(key)
                    pending.expired()
            if self._abort_deadline is not None and now >= self._abort_deadline:
                self._abort_deadline = None
                self._abort_uncertain(self._abort_id, self._abort_request_id)
            if self._resume_deadline is not None and now >= self._resume_deadline:
                self._resume_deadline = None
                self._resume_timeout(self._resume_id, self._resume_request_id)
            if self._stop_required and not self._abort_inflight and now >= self._abort_retry_at:
                self._dispatch_abort()

    def _request_stop(self, reason, request_id):
        """Latch locally before ROS calls; button and watchdog share this path."""
        self._blocked = True
        if not self._stop_required:
            self._stop_generation += 1
            self._stop_required = True
            self._stop_reasons = []
            self._abort_id = str(uuid.uuid4())
            self._abort_request_id = request_id
        if reason not in self._stop_reasons:
            self._stop_reasons.append(reason)
        for operation in tuple(self._operations.values()):
            if not operation.final:
                if operation.supervisor is not None:
                    operation.supervisor = None
                    self._deadman_event(operation, False, reason, True)
                result = self._cancel(operation, request_id)
                if not result['accepted']:
                    self._status(operation, error=result['error'])
        self._heartbeats.clear()
        if not any(not op.final for op in self._operations.values()):
            self._deadman_event(None, False, reason, True)
        abort_id = self._abort_id
        if not self._abort_inflight and time.monotonic() >= self._abort_retry_at:
            self._dispatch_abort()
        return {'accepted': True, 'result': {'abort_id': abort_id}}

    def _dispatch_abort(self):
        self._abort_retry_at = time.monotonic() + 0.5
        abort_id, request_id = self._abort_id, self._abort_request_id
        if not self._abort.server_is_ready():
            self._abort_uncertain(abort_id, request_id, 'Abort server unavailable; local cancellation requested; retrying')
            return
        self._abort_inflight = True
        self._abort_deadline = time.monotonic() + self._timeout
        try:
            future = self._abort.send_goal_async(
                AbortArmTrajectories.Goal(),
                feedback_callback=partial(self._abort_feedback, abort_id, request_id))
        except RuntimeError as exc:
            self._abort_inflight = False
            self._abort_deadline = None
            self._abort_uncertain(abort_id, request_id, f'Abort dispatch failed; retrying: {exc}')
            return
        # A late acceptance must still be tracked; never retry unknown acceptance.
        future.add_done_callback(partial(self._abort_response, abort_id, request_id))

    def _abort_response(self, abort_id, request_id, future):
        with self._lock:
            self._abort_deadline = None
        error = future.exception()
        handle = future.result() if error is None else None
        if handle is None or not handle.accepted:
            self._abort_uncertain(abort_id, request_id, str(error) if error else 'Abort goal rejected')
            if error is None:
                with self._lock:
                    self._abort_inflight = False
                    self._abort_retry_at = time.monotonic() + 0.5
            return
        try:
            result = handle.get_result_async()
        except RuntimeError as exc:
            self._abort_uncertain(abort_id, request_id, str(exc))
            return
        result.add_done_callback(partial(self._abort_result, abort_id, request_id))

    def _abort_feedback(self, abort_id, request_id, message):
        with self._lock:
            if self._abort_id == abort_id:
                self._publish('arm_execution_status', {
                    'abort_id': abort_id, 'request_id': request_id,
                    'state': message.feedback.state, 'final': False,
                    'reasons': list(self._stop_reasons),
                })

    def _abort_uncertain(self, abort_id, request_id, message='Abort acceptance timed out'):
        self._publish('arm_execution_aborted', {
            'abort_id': abort_id, 'request_id': request_id, 'success': False,
            'execution_blocked': True, 'final': False,
            'reasons': list(self._stop_reasons),
            'error': {'code': 'arm_abort_unconfirmed', 'message': message},
        })
        # Retain the reservation: a lost response is not proof that abort finished.

    def _abort_result(self, abort_id, request_id, future):
        error = future.exception()
        if error is not None:
            self._abort_uncertain(abort_id, request_id, str(error))
            return
        response = future.result()
        result = response.result
        with self._lock:
            self._blocked = True
            self._abort_inflight = False
            self._publish('arm_execution_aborted', {
                'abort_id': abort_id, 'request_id': request_id,
                'success': response.status == GoalStatus.STATUS_SUCCEEDED and bool(result.success),
                'final': True, 'code': int(result.error_code), 'message': result.message,
                'execution_blocked': self._blocked,
                'reasons': list(self._stop_reasons),
                'affected_trajectory_ids': [
                    str(uuid.UUID(bytes=bytes(info.goal_id.uuid))) for info in result.affected_goals],
            })
            if self._reassert_abort:
                self._reassert_abort = False
                self._abort_retry_at = time.monotonic()
            else:
                self._stop_required = False
                self._abort_id = None

    def _resume_execution(self, payload, request_id):
        if payload.get('operator_verified_stop') is not True:
            return self._rejected('arm_resume_requires_verification', 'Set operator_verified_stop=true only after verifying the robot stopped')
        with self._lock:
            self._check_deadman(time.monotonic())
            if (self._stop_required or self._resume_id is not None
                    or any(not op.final for op in self._operations.values())):
                return self._rejected('arm_control_busy', 'Stop, resume, or an arm workflow is still pending')
            if not self._resume.service_is_ready():
                return self._rejected('arm_resume_unavailable', 'Execution manager resume service is unavailable')
            resume_id = str(uuid.uuid4())
            try:
                future = self._resume.call_async(Trigger.Request())
            except RuntimeError as exc:
                return self._rejected('arm_resume_failed', str(exc))
            self._resume_id = resume_id
            self._resume_request_id = request_id
            self._resume_deadline = time.monotonic() + self._timeout
            # Keep late responses: they may have released the manager block.
            future.add_done_callback(partial(
                self._resume_response, resume_id, request_id, self._stop_generation))
        return {'accepted': True, 'result': {'resume_id': resume_id}}

    def _resume_response(self, resume_id, request_id, generation, future):
        error = future.exception()
        response = future.result() if error is None else None
        with self._lock:
            # A late response must not clear a newer resume request's reservation.
            if self._resume_id == resume_id:
                self._resume_id = None
                self._resume_deadline = None
                self._resume_request_id = None
            current = generation == self._stop_generation and not self._stop_required
            success = response is not None and response.success and current
            if success:
                self._blocked = False
                self._heartbeats.clear()
                self._deadman_event(None, False, 'resume_requires_fresh_heartbeat')
            elif not current:
                # The manager may process an old resume after a newer abort.
                self._request_stop('stale_resume_response', None)
                if self._abort_inflight:
                    self._reassert_abort = True
            message = str(error) if error is not None else (
                response.message if current else 'Resume superseded by a newer stop')
            self._publish('arm_execution_resumed', {
                'resume_id': resume_id, 'request_id': request_id, 'success': bool(success),
                'message': message,
                **({} if success else {'error': {
                    'code': 'arm_resume_failed', 'message': message}}),
            })

    def _resume_timeout(self, resume_id, request_id):
        with self._lock:
            # Reassert the stop and free this request slot; its late callback is still generation-checked.
            if self._resume_id == resume_id:
                self._resume_id = None
                self._resume_deadline = None
                self._resume_request_id = None
            self._request_stop('resume_response_timeout', None)
            self._publish('arm_execution_resumed', {
                'resume_id': resume_id, 'request_id': request_id, 'success': False,
                'error': {'code': 'arm_resume_unconfirmed', 'message': 'Resume response timed out; manager block state is unknown'},
            })

    def initial_messages(self):
        with self._lock:
            previews = []
            if self._action.server_is_ready():
                previews = [deepcopy(op.preview) for op in self._operations.values()
                            if not op.final and op.preview is not None]
                if self._external_preview is not None and self._external_preview['state'] != 'FINISHED':
                    previews.append(deepcopy(self._external_preview))
            return [('planned_trajectory', payload) for payload in previews] + [
                ('trajectory_deadman_status', deepcopy(self._deadman_status))]

    def shutdown(self):
        """Request cancellation without claiming a controller stop was confirmed."""
        with self._lock:
            self._closing = True
            for operation in self._operations.values():
                if not operation.final:
                    result = self._cancel(operation, None)
                    if not result['accepted']:
                        self._logger.error(f'Arm shutdown cancellation failed: {result["error"]}')
