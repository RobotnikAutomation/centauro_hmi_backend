"""Public ROS action/service and real WebSocket tests without a robot."""

import asyncio
from copy import deepcopy
import json
import threading
import time
import uuid

from manipulation_msgs.action import AbortArmTrajectories, MoveToUniversalGoal
from manipulation_msgs.msg import ArmTrajectoryPreview
from manipulation_msgs.srv import ApproveArmTrajectory
from moveit_msgs.msg import RobotTrajectory
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from trajectory_msgs.msg import JointTrajectoryPoint
import websockets

from teleoperation_backend.arm_goals import ArmGoalsBridge
from teleoperation_backend.teleoperation_backend import CommandOutcome
from teleoperation_backend.stats import InboundStats
from teleoperation_websocket.adapter import WebSocketAdapter


class UniversalProvider:
    def __init__(self, node, prefix):
        self.plan_count = 0
        self.execution_count = 0
        self.goal = None
        self.handle = None
        self.abort_count = 0
        self.approved = threading.Event()
        self.release = threading.Event()
        self.group = ReentrantCallbackGroup()
        self.preview = node.create_publisher(
            ArmTrajectoryPreview, prefix + '/preview',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.server = ActionServer(
            node, MoveToUniversalGoal, prefix + '/move', execute_callback=self.execute,
            cancel_callback=self.cancel, callback_group=self.group)
        self.service = node.create_service(
            ApproveArmTrajectory, prefix + '/approve', self.approve,
            callback_group=self.group)
        self.abort_server = ActionServer(
            node, AbortArmTrajectories, prefix + '/abort',
            execute_callback=self.abort, callback_group=self.group)

    def abort(self, handle):
        self.abort_count += 1
        result = AbortArmTrajectories.Result()
        result.success = True
        result.execution_blocked = True
        handle.succeed()
        return result

    def cancel(self, handle):
        return CancelResponse.ACCEPT

    def approve(self, request, response):
        response.success = (
            self.handle is not None and
            bytes(request.goal_info.goal_id.uuid) == bytes(self.handle.goal_id.uuid) and
            not self.approved.is_set() and not self.handle.is_cancel_requested)
        response.message = 'approved' if response.success else 'wrong or stale plan'
        if response.success:
            self.approved.set()
        return response

    def publish_preview(self, handle, state):
        message = ArmTrajectoryPreview()
        message.goal_info.goal_id = handle.goal_id
        message.state = state
        if state != 'FINISHED':
            trajectory = RobotTrajectory()
            trajectory.joint_trajectory.joint_names = ['joint_a']
            point = JointTrajectoryPoint()
            point.positions = [0.4]
            point.time_from_start.sec = 1
            trajectory.joint_trajectory.points = [point]
            message.trajectory.trajectory = [trajectory]
            message.trajectory.trajectory_start.joint_state.name = ['joint_a']
            message.trajectory.trajectory_start.joint_state.position = [0.1]
        self.preview.publish(message)
        if state != 'FINISHED':
            feedback = MoveToUniversalGoal.Feedback()
            feedback.state = state
            handle.publish_feedback(feedback)

    def execute(self, handle):
        self.handle, self.goal = handle, handle.request
        self.plan_count += 1
        result = MoveToUniversalGoal.Result()
        self.publish_preview(handle, 'WAITING_FOR_APPROVAL')
        deadline = time.monotonic() + 10.0
        while not self.approved.is_set() and not handle.is_cancel_requested:
            if time.monotonic() >= deadline:
                handle.abort()
                result.code = -107
                self.publish_preview(handle, 'FINISHED')
                return result
            time.sleep(0.01)
        if self.approved.is_set() and not handle.is_cancel_requested:
            self.execution_count += 1
            self.publish_preview(handle, 'EXECUTING')
            while not self.release.is_set() and not handle.is_cancel_requested:
                if time.monotonic() >= deadline:
                    handle.abort()
                    result.code = -103
                    self.publish_preview(handle, 'FINISHED')
                    return result
                time.sleep(0.01)
        if handle.is_cancel_requested:
            handle.canceled()
            result.code = -105
        else:
            handle.succeed()
            result.success = 1
        self.publish_preview(handle, 'FINISHED')
        return result


class Backend:
    def __init__(self, node):
        self.node = node
        self.listeners = []
        self.inbound_stats = InboundStats()
        self.bridge = None

    def publish_event(self, kind, payload):
        event = {'type': kind, 'payload': deepcopy(payload), 'request_id': None}
        for listener in tuple(self.listeners):
            listener(event)

    def add_event_listener(self, listener):
        self.listeners.append(listener)

    def remove_event_listener(self, listener):
        self.listeners.remove(listener)

    def get_logger(self):
        return self.node.get_logger()

    def get_parameter(self, name):
        return self.node.get_parameter(name)

    def initial_messages(self):
        return self.bridge.initial_messages()

    def telemetry_messages(self):
        return []

    def disconnect_owner(self, owner):
        self.bridge.disconnect_owner(owner)

    def is_running(self):
        return True

    async def execute_command(self, name, payload, request_id, owner):
        return CommandOutcome(self.bridge.command(name, payload, request_id, owner))


class Inbox:
    def __init__(self, socket):
        self.socket = socket
        self.messages = []

    async def receive(self, predicate):
        async def wait():
            for index, message in enumerate(self.messages):
                if predicate(message):
                    return self.messages.pop(index)
            while True:
                message = json.loads(await self.socket.recv())
                if predicate(message):
                    return message
                self.messages.append(message)
        return await asyncio.wait_for(wait(), 5.0)

    async def command(self, name, request_id, **fields):
        await self.socket.send(json.dumps({
            'type': 'command', 'request_id': request_id,
            'payload': {'name': name, **fields}}))
        return await self.receive(
            lambda msg: msg['type'] == 'ack' and msg.get('request_id') == request_id)


@pytest.mark.parametrize('outcome', ['success', 'cancel', 'timeout', 'release', 'disconnect'])
def test_websocket_supervision_handover_and_terminal_outcome(outcome):
    prefix = '/hmi_arm_test_' + uuid.uuid4().hex
    context = rclpy.context.Context()
    context.init()
    server_node = Node('universal_test', namespace=prefix, context=context)
    backend_node = Node('backend_test', namespace=prefix, context=context)
    backend_node.declare_parameter('telemetry_hz', 20.0)
    backend_node.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    provider = UniversalProvider(server_node, prefix)
    backend = Backend(backend_node)
    backend.bridge = ArmGoalsBridge(backend_node, backend.publish_event, {
        'move_action_name': prefix + '/move',
        'approve_service_name': prefix + '/approve',
        'preview_topic_name': prefix + '/preview',
        'abort_action_name': prefix + '/abort',
        'resume_service_name': prefix + '/resume',
    })
    executor = MultiThreadedExecutor(num_threads=4, context=context)
    executor.add_node(server_node)
    executor.add_node(backend_node)
    thread = threading.Thread(target=executor.spin)
    thread.start()

    async def run():
        assert backend.bridge._action.wait_for_server(timeout_sec=3.0)
        assert backend.bridge._approve.wait_for_service(timeout_sec=3.0)
        assert backend.bridge._abort.wait_for_server(timeout_sec=3.0)
        adapter = WebSocketAdapter(backend, '127.0.0.1', 0)
        await adapter.start()
        port = adapter.transport._server.sockets[0].getsockname()[1]
        url = f'ws://127.0.0.1:{port}'

        async def heartbeat(socket):
            while True:
                await socket.send(json.dumps({
                    'payload': {'name': 'arm.trajectory_deadman', 'active': True}}))
                await asyncio.sleep(0.1)

        tasks = []
        try:
            async with websockets.connect(url, max_size=None) as first, websockets.connect(url, max_size=None) as second:
                inbox, observer = Inbox(first), Inbox(second)
                denied = await inbox.command('arm.plan_to_named_pose', 'missing', pose_name='home')
                assert denied['payload']['error']['code'] == 'trajectory_deadman_required'
                tasks.append(asyncio.create_task(heartbeat(first)))
                await inbox.receive(lambda msg: msg['type'] == 'trajectory_deadman_status' and msg['payload']['active'])
                ack = await inbox.command('arm.plan_to_named_pose', 'plan', pose_name='home')
                assert ack['payload']['accepted']
                ids = ack['payload']['result']
                planned = await inbox.receive(lambda msg: (
                    msg['type'] == 'planned_trajectory'
                    and msg['payload']['approvable']))
                assert planned['payload']['trajectory_id'] == ids['trajectory_id']
                assert provider.goal.goal_pose_name == 'home'
                assert provider.goal.pose_type == 'JOINTS'
                assert provider.goal.planner_type == provider.goal.execution_type == 'ROS'
                assert provider.goal.require_execution_approval
                assert provider.execution_count == 0
                wrong = await observer.command(
                    'arm.confirm_plan', 'wrong', **{**ids, 'trajectory_id': str(uuid.uuid4())})
                assert not wrong['payload']['accepted']
                denied = await observer.command('arm.confirm_plan', 'no-heartbeat', **ids)
                assert denied['payload']['error']['code'] == 'trajectory_deadman_required'
                await second.send(json.dumps({
                    'payload': {'name': 'arm.trajectory_deadman', 'active': True}}))
                tasks.append(asyncio.create_task(heartbeat(second)))
                # This socket's heartbeat is ordered before its confirmation.
                approved = await observer.command('arm.confirm_plan', 'confirm', **ids)
                assert approved['payload']['accepted'], approved
                confirmation = await observer.receive(lambda msg: msg['type'] == 'arm_plan_confirmation')
                assert confirmation['payload']['success']
                await observer.receive(lambda msg: (
                    msg['type'] == 'planned_trajectory' and
                    msg['payload']['state'] == 'EXECUTING'))
                assert provider.plan_count == provider.execution_count == 1
                tasks[0].cancel()
                await asyncio.gather(tasks[0], return_exceptions=True)
                await first.send(json.dumps({'payload': {'name': 'arm.trajectory_deadman', 'active': False}}))
                assert provider.abort_count == 0
                if outcome == 'cancel':
                    canceled = await observer.command('operation.cancel', 'cancel', **ids)
                    assert canceled['payload']['accepted']
                elif outcome == 'success':
                    provider.release.set()
                else:
                    tasks[1].cancel()
                    await asyncio.gather(tasks[1], return_exceptions=True)
                    if outcome == 'release':
                        await second.send(json.dumps({'payload': {'name': 'arm.trajectory_deadman', 'active': False}}))
                    elif outcome == 'disconnect':
                        await second.close()
                receiving = inbox if outcome == 'disconnect' else observer
                final = await receiving.receive(lambda msg: (
                    msg['type'] == 'operation_status' and msg['payload']['final']))
                assert final['payload']['status'] == ('succeeded' if outcome == 'success' else 'cancelled')
                if outcome in {'timeout', 'release', 'disconnect'}:
                    stopped = await receiving.receive(lambda msg: (
                        msg['type'] == 'arm_execution_aborted' and msg['payload']['final']))
                    assert stopped['payload']['success']
                    assert stopped['payload']['reasons'] == ['trajectory_deadman_' + {
                        'timeout': 'timeout', 'release': 'released', 'disconnect': 'disconnected'}[outcome]]
                    assert provider.abort_count == 1
                else:
                    assert provider.abort_count == 0
                assert provider.plan_count == 1
        finally:
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)
            await adapter.stop()

    try:
        asyncio.run(run())
    finally:
        provider.release.set()
        backend.bridge.shutdown()
        executor.shutdown(timeout_sec=5.0)
        thread.join(timeout=5.0)
        server_node.destroy_node()
        backend_node.destroy_node()
        context.shutdown()
        assert not thread.is_alive()
