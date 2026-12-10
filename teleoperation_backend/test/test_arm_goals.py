from concurrent.futures import Future
from copy import deepcopy
from types import SimpleNamespace
from unittest.mock import Mock
import uuid

from action_msgs.msg import GoalInfo, GoalStatus
from manipulation_msgs.action import MoveToUniversalGoal
from manipulation_msgs.msg import ArmTrajectoryPreview
from moveit_msgs.msg import RobotTrajectory
import pytest
from trajectory_msgs.msg import JointTrajectoryPoint

from teleoperation_backend.arm_goals import ArmGoalsBridge, build_goal


OWNER = object()


class FakeActionClient:
    def __init__(self):
        self.ready = True
        self.future = Future()
        self.goals = []

    def server_is_ready(self):
        return self.ready

    def send_goal_async(self, goal, **kwargs):
        self.goals.append((goal, kwargs))
        return self.future


class FakeHandle:
    accepted = True

    def __init__(self):
        self.result = Future()
        self.cancellation = Future()
        self.cancel_count = 0

    def get_result_async(self):
        return self.result

    def cancel_goal_async(self):
        self.cancel_count += 1
        return self.cancellation


def make_bridge(**parameters):
    node = Mock()
    action, abort = FakeActionClient(), FakeActionClient()
    approve, resume = Mock(), Mock()
    approve.call_async.return_value = Future()
    resume.call_async.return_value = Future()
    events = []
    bridge = ArmGoalsBridge(
        node, lambda kind, payload: events.append((kind, deepcopy(payload))),
        parameters, action_client=action, abort_client=abort,
        approve_client=approve, resume_client=resume)
    return bridge, action, approve, abort, resume, events


def test_arm_provider_availability_recovers_without_recreating_endpoints():
    bridge, action, approve, *_ = make_bridge()
    action.ready = False
    status = bridge.availability()
    assert not status['available'] and not status['planning_available']
    assert status['error']['code'] == 'arm_action_unavailable'
    assert not bridge.command('poses.execute', {'pose_name': 'home'})['accepted']
    action.ready = True
    approve.service_is_ready.return_value = False
    status = bridge.availability()
    assert status['planning_available'] and not status['execution_available']
    assert status['error']['code'] == 'arm_approval_unavailable'
    approve.service_is_ready.return_value = True
    assert bridge.availability()['available']
    assert bridge.availability()['error'] is None
    plan(bridge, action)


def test_arm_provider_loss_hides_cached_plan_and_keeps_stop_path_working():
    bridge, action, approve, abort, _, events = make_bridge()
    ids, handle = plan(bridge, action)
    preview(bridge, ids)
    action.ready = False
    for name in ('arm.get_planned_trajectory', 'arm.confirm_plan', 'arm.execute_trajectory'):
        result = bridge.command(name, ids, owner=OWNER)
        assert result['error']['code'] == 'arm_action_unavailable'
    approve.call_async.assert_not_called()
    assert not any(kind == 'planned_trajectory' for kind, _ in bridge.initial_messages())

    bridge._expire()

    assert bridge._blocked
    assert handle.cancel_count == 1
    assert len(abort.goals) == 1
    assert any(payload.get('reason') == 'arm_action_unavailable' for _, payload in events)
    action.ready = True
    assert not bridge.command('arm.confirm_plan', ids, owner=OWNER)['accepted']


def plan(bridge, action, *, accept=True, owner=OWNER):
    assert bridge.command('arm.trajectory_deadman', {'active': True}, owner=owner)['accepted']
    ack = bridge.command('arm.plan_to_named_pose', {'pose_name': 'home'}, 'plan-request', owner)
    assert ack['accepted']
    handle = FakeHandle()
    if accept:
        action.future.set_result(handle)
    return ack['result'], handle


def preview(bridge, ids, state='WAITING_FOR_APPROVAL'):
    message = ArmTrajectoryPreview()
    message.goal_info.goal_id.uuid = list(uuid.UUID(ids['trajectory_id']).bytes)
    message.state = state
    if state != 'FINISHED':
        trajectory = RobotTrajectory()
        trajectory.joint_trajectory.joint_names = ['joint_a']
        point = JointTrajectoryPoint()
        point.positions, point.velocities = [0.3], [0.4]
        point.accelerations, point.effort = [0.5], [0.6]
        point.time_from_start.sec, point.time_from_start.nanosec = 2, 123
        trajectory.joint_trajectory.points = [point]
        message.trajectory.trajectory = [trajectory]
        message.trajectory.trajectory_start.joint_state.name = ['joint_a']
        message.trajectory.trajectory_start.joint_state.position = [0.1]
    bridge._preview(message)
    return message


@pytest.mark.parametrize('name', ['arm.plan_to_named_pose', 'poses.execute'])
def test_named_pose_only_uses_stored_joints_and_ros_approval(name):
    goal = build_goal(name, {'pose_name': 'home'}, 0.2, 0.3)
    assert isinstance(goal, MoveToUniversalGoal.Goal)
    assert goal.goal_pose_name == 'home'
    assert goal.pose_type == 'JOINTS'
    assert goal.planner_type == goal.execution_type == 'ROS'
    assert goal.require_execution_approval is True
    assert list(goal.goal.joints_goal.position) == []
    assert goal.velocity == pytest.approx(0.2)
    assert goal.acceleration == pytest.approx(0.3)


@pytest.mark.parametrize(('name', 'payload', 'field', 'expected'), [
    ('arm.plan_to_joint_configuration', {'positions': [0, 1, 2, 3, 4, 5]},
     'joints_goal', [0, 1, 2, 3, 4, 5]),
    ('arm.plan_to_cartesian_quaternion',
     {'position': {'x': 0.1, 'y': 0.2, 'z': 0.3},
      'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 2}},
     'quaternion_rotation_goal', 2),
    ('arm.plan_to_cartesian_rpy',
     {'position': {'x': 0.1, 'y': 0.2, 'z': 0.3},
      'rotation': {'roll': 0.4, 'pitch': 0.5, 'yaw': 0.6}},
     'rpy_rotation_goal', 0.6),
    ('arm.plan_to_cartesian_euler_xyz',
     {'position': {'x': 0.1, 'y': 0.2, 'z': 0.3},
      'rotation': {'x': 0.4, 'y': 0.5, 'z': 0.6}},
     'xyz_euler_rotation_goal', 0.6),
])
def test_explicit_numeric_formats_preserve_values_and_joint_order(name, payload, field, expected):
    goal = build_goal(name, payload, 0.2, 0.2)
    assert isinstance(goal, MoveToUniversalGoal.Goal)
    target = getattr(goal.goal, field)
    if field == 'joints_goal':
        assert list(target.position) == expected
    else:
        assert goal.goal.translation_goal.x == 0.1
        assert getattr(target, {'quaternion_rotation_goal': 'w',
                                'rpy_rotation_goal': 'yaw',
                                'xyz_euler_rotation_goal': 'z'}[field]) == expected
    assert goal.goal_pose_name == ''
    assert goal.require_execution_approval


@pytest.mark.parametrize('fields', [
    {'pose_type': 'CARTESIAN_RPY'}, {'planner_type': 'UR'}, {'execution_type': 'UR'},
    {'execution_type': 'RTDE'}, {'require_execution_approval': False},
    {'positions': [0] * 6}, {'frame_id': 'map'}, {'trajectory': {}},
    {'velocity': True}, {'velocity': 0}, {'velocity': float('nan')},
    {'acceleration': float('inf')}, {'velocity': 1e50},
    {'start_pose_name': 'start'}, {'start_pose_type': 'JOINTS'},
    {'time': 1}, {'pose_name': ''},
])
def test_invalid_named_goal_is_rejected_before_ros_dispatch(fields):
    bridge, action, *_ = make_bridge()
    result = bridge.command('arm.plan_to_named_pose', {'pose_name': 'home', **fields})
    assert result['error']['code'] == 'invalid_arm_goal'
    assert not action.goals


@pytest.mark.parametrize('positions', [[0] * 5, [0] * 7, [True] * 6, [float('inf')] * 6])
def test_invalid_joints_are_rejected(positions):
    with pytest.raises(ValueError):
        build_goal('arm.plan_to_joint_configuration', {'positions': positions}, 0.2, 0.2)


def test_zero_quaternion_and_ambiguous_cartesian_fields_are_rejected():
    payload = {'position': {'x': 0, 'y': 0, 'z': 0},
               'orientation': {'x': 0, 'y': 0, 'z': 0, 'w': 0}}
    with pytest.raises(ValueError, match='nonzero'):
        build_goal('arm.plan_to_cartesian_quaternion', payload, 0.2, 0.2)
    payload['orientation']['w'] = 1
    payload['rotation'] = {}
    with pytest.raises(ValueError, match='combine'):
        build_goal('arm.plan_to_cartesian_quaternion', payload, 0.2, 0.2)


def test_preview_is_correlated_before_acceptance_and_preserves_complete_trajectory():
    bridge, action, approve, _, _, events = make_bridge()
    ids, _ = plan(bridge, action, accept=False)
    message = preview(bridge, ids)
    payload = events[-1][1]
    assert payload['trajectory_id'] == ids['trajectory_id']
    assert list(action.goals[0][1]['goal_uuid'].uuid) == list(message.goal_info.goal_id.uuid)
    assert payload['display_trajectory']['trajectory_start']['joint_state']['position'] == [0.1]
    point = payload['trajectory']['points'][0]
    assert point == {
        'positions': [0.3], 'velocities': [0.4], 'accelerations': [0.5], 'effort': [0.6],
        'time_from_start': {'sec': 2, 'nanosec': 123},
    }
    assert bridge.command('arm.get_planned_trajectory', ids)['result'] == payload
    assert not bridge.command('arm.confirm_plan', ids)['accepted']
    approve.call_async.assert_not_called()


def test_confirmation_approves_exact_cached_uuid_once_and_never_submits_another_goal():
    bridge, action, approve, _, _, events = make_bridge()
    ids, handle = plan(bridge, action)
    preview(bridge, ids)
    assert bridge.command('arm.confirm_plan', ids, 'confirm-request', OWNER)['accepted']
    request = approve.call_async.call_args.args[0]
    assert bytes(request.goal_info.goal_id.uuid) == uuid.UUID(ids['trajectory_id']).bytes
    assert len(action.goals) == 1
    assert not bridge.command('arm.execute_pending_trajectory', ids)['accepted']
    approve.call_async.return_value.set_result(SimpleNamespace(success=True, message='approved'))
    assert ('arm_plan_confirmation', {
        **ids, 'request_id': 'confirm-request', 'success': True, 'message': 'approved'}) in events
    preview(bridge, ids, 'EXECUTING')
    handle.result.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_SUCCEEDED, result=SimpleNamespace(success=1, code=0)))
    assert events[-1][1]['status'] == 'succeeded'
    assert events[-1][1]['code'] == 0
    bridge._preview(preview_message(ids))
    assert not bridge.command('arm.confirm_plan', ids)['accepted']
    assert [kind for kind, _ in bridge.initial_messages()] == ['trajectory_deadman_status']


def preview_message(ids):
    message = ArmTrajectoryPreview()
    message.goal_info.goal_id.uuid = list(uuid.UUID(ids['trajectory_id']).bytes)
    message.state = 'WAITING_FOR_APPROVAL'
    return message


def test_cancel_before_acceptance_cancels_late_goal_and_waits_for_terminal_stop():
    bridge, action, _, _, _, events = make_bridge()
    ids, handle = plan(bridge, action, accept=False)
    assert bridge.command('operation.cancel', ids, 'cancel-request')['accepted']
    action.future.set_result(handle)
    assert handle.cancel_count == 1
    info = GoalInfo()
    info.goal_id.uuid = list(uuid.UUID(ids['trajectory_id']).bytes)
    handle.cancellation.set_result(SimpleNamespace(goals_canceling=[info]))
    assert events[-1][0] == 'arm_plan_cancellation'
    assert events[-1][1]['final'] is False
    handle.result.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_CANCELED, result=SimpleNamespace(success=0, code=-105)))
    assert events[-1][1]['status'] == 'cancelled'


def test_finished_preview_does_not_claim_execution_success():
    bridge, action, _, _, _, events = make_bridge()
    ids, handle = plan(bridge, action)
    preview(bridge, ids)
    preview(bridge, ids, 'FINISHED')
    assert not bridge.command('arm.confirm_plan', ids)['accepted']
    assert not any(payload.get('final') for _, payload in events)
    preview(bridge, ids)
    assert not bridge.command('arm.confirm_plan', ids)['accepted']
    handle.result.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_ABORTED, result=SimpleNamespace(success=0, code=-81)))
    assert events[-1][1]['status'] == 'failed'
    assert events[-1][1]['code'] == -81


def test_approval_timeout_requests_cancel_but_does_not_claim_stop(monkeypatch):
    bridge, action, approve, _, _, events = make_bridge(response_timeout_sec=1.0)
    ids, handle = plan(bridge, action)
    preview(bridge, ids)
    bridge.command('arm.confirm_plan', ids, 'confirm-request', OWNER)
    monkeypatch.setattr('teleoperation_backend.arm_goals.time.monotonic', lambda: 1e20)
    bridge._expire()
    assert handle.cancel_count == 1
    assert any(payload.get('error', {}).get('code') == 'arm_approval_unconfirmed'
               for _, payload in events)
    assert not any(payload.get('final') for _, payload in events)
    approve.call_async.return_value.set_result(SimpleNamespace(success=True, message='late approval'))
    assert not bridge.command('arm.confirm_plan', ids)['accepted']


def test_goal_acceptance_timeout_reserves_workflow_and_cancels_late_acceptance(monkeypatch):
    bridge, action, _, _, _, events = make_bridge()
    _, handle = plan(bridge, action, accept=False)
    monkeypatch.setattr('teleoperation_backend.arm_goals.time.monotonic', lambda: 1e20)
    bridge._expire()
    assert any(payload.get('error', {}).get('code') == 'arm_goal_response_timeout'
               for _, payload in events)
    assert bridge.command('poses.execute', {'pose_name': 'other'})['error']['code'] == 'arm_execution_blocked'
    action.future.set_result(handle)
    assert handle.cancel_count == 1


def test_wrong_identifiers_cancel_confirmation_race_and_uploaded_trajectory_are_rejected():
    bridge, action, approve, _, _, _ = make_bridge()
    ids, _ = plan(bridge, action)
    preview(bridge, ids)
    assert not bridge.command('arm.confirm_plan', {**ids, 'trajectory_id': str(uuid.uuid4())})['accepted']
    assert not bridge.command('arm.execute_trajectory', {**ids, 'trajectory': {}})['accepted']
    assert not bridge.command('arm.execute_pending_trajectory', {})['accepted']
    bridge.command('arm.cancel_plan', ids)
    assert not bridge.command('arm.confirm_plan', ids)['accepted']
    approve.call_async.assert_not_called()


def test_external_retained_preview_is_read_only():
    bridge, *_ = make_bridge()
    ids = {'trajectory_id': str(uuid.uuid4())}
    preview(bridge, ids)
    payload = bridge.initial_messages()[0][1]
    assert payload['operation_id'] is None
    assert payload['approvable'] is False
    assert not bridge.command('arm.confirm_plan', {'operation_id': 'external', **ids})['accepted']


def test_abort_latches_dispatch_and_explicit_resume_requires_terminal_abort():
    bridge, action, _, abort, resume, events = make_bridge()
    ids, handle = plan(bridge, action)
    preview(bridge, ids)
    ack = bridge.command('arm.abort_execution', {}, 'abort-request')
    assert ack['accepted']
    assert handle.cancel_count == 1
    assert not bridge.command('arm.confirm_plan', ids)['accepted']
    assert bridge.command('poses.execute', {'pose_name': 'new'})['error']['code'] == 'arm_execution_blocked'
    assert not bridge.command('arm.resume_execution', {'operator_verified_stop': True})['accepted']
    abort_handle = FakeHandle()
    abort.future.set_result(abort_handle)
    abort_handle.result.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_SUCCEEDED,
        result=SimpleNamespace(success=True, error_code=0, message='stopped',
                               execution_blocked=True, affected_goals=[])))
    assert events[-1][0] == 'arm_execution_aborted'
    assert events[-1][1]['final'] is True
    handle.result.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_CANCELED, result=SimpleNamespace(success=0, code=-105)))
    assert not bridge.command('arm.resume_execution', {})['accepted']
    assert bridge.command('arm.resume_execution', {'operator_verified_stop': True}, 'resume-request')['accepted']
    resume.call_async.return_value.set_result(SimpleNamespace(success=True, message='resumed'))
    assert events[-1][1]['success'] is True
    assert bridge._blocked is False


def test_abort_late_acceptance_is_still_tracked_after_timeout(monkeypatch):
    bridge, _, _, abort, _, events = make_bridge()
    bridge.command('arm.abort_execution', {}, 'abort-request')
    monkeypatch.setattr('teleoperation_backend.arm_goals.time.monotonic', lambda: 1e20)
    bridge._expire()
    assert events[-1][1]['error']['code'] == 'arm_abort_unconfirmed'
    handle = FakeHandle()
    abort.future.set_result(handle)
    handle.result.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_ABORTED,
        result=SimpleNamespace(success=False, error_code=-82, message='stop unconfirmed',
                               execution_blocked=True, affected_goals=[])))
    assert events[-1][1]['code'] == -82
    assert bridge._blocked is True
    assert bridge._abort_id is None


def test_unavailable_dependencies_and_invalid_configuration_fail_explicitly():
    bridge, action, approve, abort, resume, _ = make_bridge()
    action.ready = False
    assert bridge.command('poses.execute', {'pose_name': 'home'})['error']['code'] == 'arm_action_unavailable'
    abort.ready = False
    assert bridge.command('arm.abort_execution', {})['accepted']
    resume.service_is_ready.return_value = False
    assert not bridge.command('arm.resume_execution', {'operator_verified_stop': True})['accepted']
    with pytest.raises(ValueError):
        make_bridge(move_action_name='relative/action')
    with pytest.raises(ValueError):
        make_bridge(response_timeout_sec=0)


def test_missing_database_joints_preserves_upstream_failure_without_numeric_fallback():
    bridge, action, _, _, _, events = make_bridge()
    _, handle = plan(bridge, action)
    handle.result.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_ABORTED, result=SimpleNamespace(success=0, code=-102)))
    assert events[-1][1]['status'] == 'failed'
    assert events[-1][1]['code'] == -102
    assert len(action.goals) == 1
    assert action.goals[0][0].goal_pose_name == 'home'
    assert list(action.goals[0][0].goal.joints_goal.position) == []


def test_refused_approval_and_cancellation_report_explicit_errors():
    bridge, action, approve, _, _, events = make_bridge()
    ids, handle = plan(bridge, action)
    preview(bridge, ids)
    assert bridge.command('arm.confirm_plan', ids, 'confirm', OWNER)['accepted']
    approve.call_async.return_value.set_result(SimpleNamespace(success=False, message='expired'))
    assert events[-1][1]['error']['code'] == 'arm_approval_failed'
    assert not bridge.command('arm.get_planned_trajectory', ids)['result']['approvable']
    assert bridge.command('operation.cancel', ids, 'cancel')['accepted']
    handle.cancellation.set_result(SimpleNamespace(goals_canceling=[]))
    assert events[-1][1]['error']['code'] == 'arm_cancel_failed'
    assert not events[-1][1]['final']


def test_late_cancel_response_does_not_consume_a_retry(monkeypatch):
    bridge, action, _, _, _, events = make_bridge()
    ids, handle = plan(bridge, action)
    first = handle.cancellation
    bridge.command('operation.cancel', ids, 'cancel-first')
    monkeypatch.setattr('teleoperation_backend.arm_goals.time.monotonic', lambda: 1e20)
    bridge._expire()
    handle.cancellation = Future()
    bridge.command('operation.cancel', ids, 'cancel-retry')
    event_count = len(events)
    first.set_result(SimpleNamespace(goals_canceling=[]))
    assert len(events) == event_count
    info = GoalInfo()
    info.goal_id.uuid = list(uuid.UUID(ids['trajectory_id']).bytes)
    handle.cancellation.set_result(SimpleNamespace(goals_canceling=[info]))
    assert events[-1][1]['request_id'] == 'cancel-retry'
    assert events[-1][1]['success'] is True


def test_preview_preserves_multi_dof_trajectory_independently_of_joint_projection():
    from geometry_msgs.msg import Transform, Twist
    from trajectory_msgs.msg import MultiDOFJointTrajectoryPoint

    bridge, action, *_ = make_bridge()
    ids, _ = plan(bridge, action)
    message = preview(bridge, ids)
    multi = message.trajectory.trajectory[0].multi_dof_joint_trajectory
    multi.joint_names = ['floating_joint']
    point = MultiDOFJointTrajectoryPoint()
    transform = Transform()
    transform.translation.x = 0.7
    transform.rotation.w = 1.0
    velocity, acceleration = Twist(), Twist()
    velocity.linear.y, acceleration.angular.z = 0.8, 0.9
    point.transforms, point.velocities, point.accelerations = [transform], [velocity], [acceleration]
    point.time_from_start.nanosec = 234
    multi.points = [point]
    bridge._preview(message)
    data = bridge.command('arm.get_planned_trajectory', ids)['result']
    multi_data = data['display_trajectory']['trajectory'][0]['multi_dof_joint_trajectory']
    assert multi_data['joint_names'] == ['floating_joint']
    assert multi_data['points'][0]['transforms'][0]['translation']['x'] == 0.7
    assert multi_data['points'][0]['velocities'][0]['linear']['y'] == 0.8
    assert multi_data['points'][0]['accelerations'][0]['angular']['z'] == 0.9
    assert multi_data['points'][0]['time_from_start']['nanosec'] == 234
    assert data['trajectory']['points'][0]['positions'] == [0.3]


@pytest.fixture
def clock(monkeypatch):
    now = [100.0]
    monkeypatch.setattr('teleoperation_backend.arm_goals.time.monotonic', lambda: now[0])
    return now


def test_heartbeat_required_before_planning_and_ros_json_cannot_bypass_it(clock):
    bridge, action, *_ = make_bridge()
    goal = {'pose_name': 'home'}
    assert bridge.command('poses.execute', goal, owner=OWNER)['error']['code'] == 'trajectory_deadman_required'
    assert not bridge.command('arm.trajectory_deadman', {'active': True})['accepted']
    bridge.command('arm.trajectory_deadman', {'active': True}, owner=OWNER)
    assert not bridge.command('poses.execute', goal)['accepted']
    clock[0] += 0.500001
    assert not bridge.command('poses.execute', goal, owner=OWNER)['accepted']
    assert not action.goals


@pytest.mark.parametrize('state', ['SUBMITTING', 'PLANNING', 'WAITING_FOR_APPROVAL',
                                  'QUEUED', 'EXECUTING', 'STOPPING'])
def test_watchdog_exact_deadline_in_every_workflow_phase(clock, state):
    bridge, action, _, abort, _, events = make_bridge()
    ids, handle = plan(bridge, action, accept=state != 'SUBMITTING')
    if state != 'SUBMITTING':
        preview(bridge, ids, state)
    clock[0] = 100.5
    bridge._expire()
    assert not abort.goals
    clock[0] += 0.000001
    bridge._expire()
    assert len(abort.goals) == 1
    assert bridge._blocked
    assert any(payload.get('reason') == 'trajectory_deadman_timeout' and payload['stop_requested']
               for kind, payload in events if kind == 'trajectory_deadman_status')
    assert not bridge.command('arm.confirm_plan', ids, owner=OWNER)['accepted']
    assert not bridge.command('arm.trajectory_deadman', {'active': True}, owner=OWNER)['accepted']
    if state == 'SUBMITTING':
        action.future.set_result(handle)
    assert handle.cancel_count == 1
    bridge._expire()
    assert len(abort.goals) == 1
    assert not any(payload.get('final') for _, payload in events)


def test_invalid_heartbeat_and_other_client_cannot_extend_supervision(clock):
    bridge, action, _, abort, _, _ = make_bridge()
    plan(bridge, action)
    clock[0] += 0.4
    for payload in ({'active': 'true'}, {'active': 1}, {}, {'active': True, 'timestamp': 1e30}):
        assert not bridge.command('arm.trajectory_deadman', payload, owner=OWNER)['accepted']
    stranger = object()
    bridge.command('arm.trajectory_deadman', {'active': True}, owner=stranger)
    assert not bridge.command('teleoperation.deadman', {'active': True}, owner=OWNER)['accepted']
    clock[0] += 0.11
    bridge._expire()
    assert len(abort.goals) == 1


def test_confirmation_transfers_supervision_but_not_merely_heartbeat(clock):
    bridge, action, _, abort, _, _ = make_bridge()
    ids, _ = plan(bridge, action)
    preview(bridge, ids)
    new_owner = object()
    assert not bridge.command('arm.confirm_plan', ids, owner=new_owner)['accepted']
    bridge.command('arm.trajectory_deadman', {'active': True}, owner=new_owner)
    assert bridge._find(ids).supervisor is OWNER
    assert bridge.command('arm.confirm_plan', ids, owner=new_owner)['accepted']
    assert bridge._find(ids).supervisor is new_owner
    bridge.disconnect_owner(OWNER)
    assert not abort.goals
    clock[0] += 0.4
    bridge.command('arm.trajectory_deadman', {'active': True}, owner=new_owner)
    clock[0] += 0.2
    bridge._expire()
    assert not abort.goals
    bridge.disconnect_owner(new_owner)
    assert len(abort.goals) == 1
    assert bridge._stop_reasons == ['trajectory_deadman_disconnected']


def test_failed_confirmation_dispatch_does_not_transfer_supervisor(clock):
    bridge, action, approve, _, _, _ = make_bridge()
    ids, _ = plan(bridge, action)
    preview(bridge, ids)
    second = object()
    bridge.command('arm.trajectory_deadman', {'active': True}, owner=second)
    approve.call_async.side_effect = RuntimeError('service lost')
    assert not bridge.command('arm.confirm_plan', ids, owner=second)['accepted']
    assert bridge._find(ids).supervisor is OWNER


def test_idle_disconnect_release_and_finished_expiry_do_not_abort_other_requests(clock):
    bridge, action, _, abort, _, _ = make_bridge()
    bridge.command('arm.trajectory_deadman', {'active': True}, owner=OWNER)
    clock[0] += 1
    bridge._expire()
    assert not abort.goals
    ids, handle = plan(bridge, action)
    stranger = object()
    bridge.command('arm.trajectory_deadman', {'active': False}, owner=stranger)
    bridge.disconnect_owner(stranger)
    bridge.disconnect_owner(None)
    assert not abort.goals
    handle.result.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_SUCCEEDED, result=SimpleNamespace(success=1, code=0)))
    clock[0] += 1
    bridge._expire()
    bridge.disconnect_owner(OWNER)
    assert not abort.goals
    assert bridge._find(ids).final


def test_deadman_release_and_abort_button_share_one_stop_even_without_manager(clock):
    bridge, action, _, abort, _, events = make_bridge()
    ids, handle = plan(bridge, action)
    abort.ready = False
    bridge.command('arm.trajectory_deadman', {'active': False}, owner=OWNER)
    assert handle.cancel_count == 1
    assert bridge._blocked
    assert any(payload.get('error', {}).get('code') == 'arm_abort_unconfirmed' for _, payload in events)
    first = bridge.command('arm.abort_execution', {}, 'button')['result']['abort_id']
    assert first == bridge._abort_id
    assert bridge._stop_reasons == ['trajectory_deadman_released', 'operator_abort']
    stopped = next(payload for kind, payload in events
                   if kind == 'trajectory_deadman_status' and payload['stop_requested'])
    assert stopped['abort_id'] == first
    assert stopped['operation_id'] == ids['operation_id']
    assert not abort.goals
    abort.ready = True
    clock[0] += 0.5
    bridge._expire()
    assert len(abort.goals) == 1
    assert not bridge.command('arm.confirm_plan', ids, owner=OWNER)['accepted']


def test_late_heartbeat_after_timeout_requests_stop_before_refresh(clock):
    bridge, action, _, abort, _, _ = make_bridge()
    plan(bridge, action)
    clock[0] += 0.6
    assert not bridge.command('arm.trajectory_deadman', {'active': True}, owner=OWNER)['accepted']
    assert len(abort.goals) == 1


def test_manual_abort_works_without_heartbeat_and_retries_rejected_dispatch(clock):
    bridge, _, _, abort, _, _ = make_bridge()
    ack = bridge.command('arm.abort_execution', {})
    assert ack['accepted']
    abort.future.set_result(SimpleNamespace(accepted=False))
    abort.future = Future()
    clock[0] += 0.5
    bridge._expire()
    assert len(abort.goals) == 2
    assert not bridge.command('arm.resume_execution', {'operator_verified_stop': True})['accepted']


def test_local_cancel_retries_after_dispatch_error_while_manager_unavailable(clock):
    bridge, action, _, abort, _, _ = make_bridge()
    _, handle = plan(bridge, action)
    original_cancel = handle.cancel_goal_async
    handle.cancel_goal_async = Mock(side_effect=RuntimeError('transport lost'))
    abort.ready = False
    bridge.command('arm.abort_execution', {})
    assert bridge._blocked
    handle.cancel_goal_async = original_cancel
    clock[0] += 0.5
    bridge._expire()
    assert handle.cancel_count == 1


def test_late_resume_cannot_clear_a_new_abort_and_reasserts_manager_stop(clock):
    bridge, _, _, abort, resume, events = make_bridge()
    assert bridge.command('arm.resume_execution', {'operator_verified_stop': True}, 'resume')['accepted']
    bridge.command('arm.abort_execution', {}, 'button')
    resume.call_async.return_value.set_result(SimpleNamespace(success=True, message='late resume'))
    assert bridge._blocked
    assert any(kind == 'arm_execution_resumed' and not payload['success'] for kind, payload in events)
    handle = FakeHandle()
    abort.future.set_result(handle)
    handle.result.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_SUCCEEDED, result=SimpleNamespace(
            success=True, error_code=0, message='stopped', execution_blocked=True, affected_goals=[])))
    abort.future = Future()
    bridge._expire()
    assert len(abort.goals) == 2
    assert bridge._blocked


def test_resume_timeout_blocks_new_goals_and_late_response_is_not_success(clock):
    bridge, action, _, abort, resume, events = make_bridge()
    bridge.command('arm.resume_execution', {'operator_verified_stop': True}, 'resume')
    clock[0] += 5.01
    bridge._expire()
    assert len(abort.goals) == 1
    assert bridge._blocked
    resume.call_async.return_value.set_result(SimpleNamespace(success=True, message='late'))
    assert events[-1][0] == 'arm_execution_resumed'
    assert events[-1][1]['success'] is False
    assert not bridge.command('poses.execute', {'pose_name': 'home'}, owner=OWNER)['accepted']
    assert not action.goals


def test_resume_timeout_releases_pending_slot_after_stop_reassertion(clock):
    bridge, _, _, abort, resume, _ = make_bridge()
    bridge.command('arm.resume_execution', {'operator_verified_stop': True}, 'resume')
    clock[0] += 5.01
    bridge._expire()
    assert bridge._resume_id is None

    handle = FakeHandle()
    abort.future.set_result(handle)
    handle.result.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_SUCCEEDED, result=SimpleNamespace(
            success=True, error_code=0, message='stopped', execution_blocked=True, affected_goals=[])))
    assert not bridge._stop_required

    resume.call_async.return_value = Future()
    retry = bridge.command('arm.resume_execution', {'operator_verified_stop': True}, 'resume-retry')
    assert retry['accepted']
    assert bridge._resume_id == retry['result']['resume_id']


def test_late_timed_out_resume_does_not_clear_new_resume_request(clock):
    bridge, _, _, abort, resume, _ = make_bridge()
    bridge.command('arm.resume_execution', {'operator_verified_stop': True}, 'resume-old')
    old_response = resume.call_async.return_value
    clock[0] += 5.01
    bridge._expire()

    handle = FakeHandle()
    abort.future.set_result(handle)
    handle.result.set_result(SimpleNamespace(
        status=GoalStatus.STATUS_SUCCEEDED, result=SimpleNamespace(
            success=True, error_code=0, message='stopped', execution_blocked=True, affected_goals=[])))
    assert not bridge._stop_required

    resume.call_async.return_value = Future()
    retry = bridge.command('arm.resume_execution', {'operator_verified_stop': True}, 'resume-new')
    assert retry['accepted']
    new_resume_id = retry['result']['resume_id']
    old_response.set_result(SimpleNamespace(success=True, message='late'))
    assert bridge._resume_id == new_resume_id


def test_deadman_timer_uses_steady_clock_and_scaled_check_interval():
    from rclpy.clock import ClockType

    node = Mock()
    bridge = ArmGoalsBridge(
        node, Mock(), command_timeout_sec=0.1,
        action_client=FakeActionClient(), abort_client=FakeActionClient(),
        approve_client=Mock(), resume_client=Mock())
    assert node.create_timer.call_args.args[0] == pytest.approx(0.02)
    assert node.create_timer.call_args.kwargs['clock'].clock_type == ClockType.STEADY_TIME
    with pytest.raises(ValueError):
        ArmGoalsBridge(node, Mock(), command_timeout_sec=0)


def test_idle_authorization_expiry_and_disconnect_publish_without_stopping(clock):
    bridge, _, _, abort, _, events = make_bridge()
    bridge.command('arm.trajectory_deadman', {'active': True}, owner=OWNER)
    clock[0] += 0.6
    bridge._expire()
    assert events[-1][0] == 'trajectory_deadman_status'
    assert events[-1][1]['reason'] == 'trajectory_deadman_timeout'
    assert events[-1][1]['stop_requested'] is False
    assert bridge.initial_messages()[-1][1]['active'] is False
    bridge.command('arm.trajectory_deadman', {'active': True}, owner=OWNER)
    bridge.disconnect_owner(OWNER)
    assert events[-1][1]['reason'] == 'trajectory_deadman_disconnected'
    assert not abort.goals


def test_prearmed_connection_cannot_start_goal_during_resume(clock):
    bridge, action, _, _, _, _ = make_bridge()
    bridge.command('arm.trajectory_deadman', {'active': True}, owner=OWNER)
    assert bridge.command('arm.resume_execution', {'operator_verified_stop': True})['accepted']
    ack = bridge.command('poses.execute', {'pose_name': 'home'}, owner=OWNER)
    assert ack['error']['code'] == 'arm_execution_blocked'
    assert not action.goals


def test_heartbeat_rechecks_expiry_inside_refresh_lock(clock, monkeypatch):
    bridge, action, _, abort, _, _ = make_bridge()
    plan(bridge, action)
    original_check = bridge._check_deadman

    def cross_deadline(now):
        original_check(now)
        clock[0] += 0.6

    monkeypatch.setattr(bridge, '_check_deadman', cross_deadline)
    ack = bridge.command('arm.trajectory_deadman', {'active': True}, owner=OWNER)
    assert ack['error']['code'] == 'arm_execution_blocked'
    assert len(abort.goals) == 1


def test_abort_revokes_idle_authorization_in_initial_snapshot(clock):
    bridge, _, _, _, _, _ = make_bridge()
    bridge.command('arm.trajectory_deadman', {'active': True}, owner=OWNER)
    abort_id = bridge.command('arm.abort_execution', {})['result']['abort_id']
    status = bridge.initial_messages()[-1][1]
    assert status['active'] is False
    assert status['reason'] == 'operator_abort'
    assert status['stop_requested'] is True
    assert status['abort_id'] == abort_id
