import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

from rclpy_lite import rclpy
from rclpy_lite.action_msgs.msg import GoalInfo, GoalStatus, GoalStatusArray
from rclpy_lite.action_msgs.srv import CancelGoal
from rclpy_lite.example_interfaces.action import Fibonacci
from rclpy_lite.example_interfaces.srv import AddTwoInts
from rclpy_lite.rcl_interfaces.srv import GetParameters
from rclpy_lite.rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy_lite.rclpy.qos import DurabilityPolicy, QoSProfile


def fibonacci(goal_handle):
    sequence = [0, 1]
    for _ in range(1, goal_handle.request.order):
        sequence.append(sequence[-1] + sequence[-2])
        goal_handle.publish_feedback(Fibonacci.Feedback(sequence=sequence))
    goal_handle.succeed()
    return Fibonacci.Result(sequence=sequence)


def until_canceled(goal_handle):
    while not goal_handle.is_cancel_requested:
        time.sleep(0.01)
    goal_handle.canceled()
    return Fibonacci.Result(sequence=[7])


@pytest.fixture
def client(node):
    return ActionClient(node, Fibonacci, "fibonacci")


@pytest.fixture
def send(node, client):
    """Send a goal and return its handle."""

    def send(order=5, feedback_callback=None):
        assert client.wait_for_server(timeout_sec=10)
        return wait(node, client.send_goal_async(Fibonacci.Goal(order=order), feedback_callback))

    return send


def wait(node, future):
    rclpy.spin_until_future_complete(node, future, timeout_sec=10)
    assert future.done()
    return future.result()


def test_goal_feedback_and_result(node, send):
    ActionServer(node, Fibonacci, "fibonacci", fibonacci)
    feedback = []
    handle = send(5, lambda message: feedback.append(message.feedback.sequence.tolist()))
    assert handle.accepted
    response = wait(node, handle.get_result_async())
    assert response.status == GoalStatus.STATUS_SUCCEEDED
    assert response.result.sequence.tolist() == [0, 1, 1, 2, 3, 5]
    assert feedback[0] == [0, 1, 1]


def test_names_and_types(node):
    server = ActionServer(node, Fibonacci, "fibonacci", fibonacci)
    assert server._feedback_publisher.topic_name == "/fibonacci/_action/feedback"
    types = [
        server._goal_service.srv_type.Request,
        server._result_service.srv_type.Response,
        server._feedback_publisher.msg_type,
    ]
    assert [t.__ros_type__ for t in types] == [
        "example_interfaces/action/Fibonacci_SendGoal_Request",
        "example_interfaces/action/Fibonacci_GetResult_Response",
        "example_interfaces/action/Fibonacci_FeedbackMessage",
    ]


def test_refused_goal(node, send):
    def goal_callback(goal):
        return GoalResponse.ACCEPT if goal.order < 10 else GoalResponse.REJECT

    ActionServer(node, Fibonacci, "fibonacci", fibonacci, goal_callback=goal_callback)
    assert not send(10).accepted
    assert send(9).accepted


def test_cancel(node, send):
    ActionServer(
        node, Fibonacci, "fibonacci", until_canceled,
        cancel_callback=lambda goal_handle: CancelResponse.ACCEPT,
    )  # fmt: skip
    first, second = send(), send()
    result = first.get_result_async()
    response = wait(node, first.cancel_goal_async())
    assert response.return_code == CancelGoal.Response.ERROR_NONE
    assert [i.goal_id for i in response.goals_canceling] == [first.goal_id]
    response = wait(node, result)
    assert response.status == GoalStatus.STATUS_CANCELED
    assert response.result.sequence.tolist() == [7]
    again = wait(node, first.cancel_goal_async())
    assert again.return_code == CancelGoal.Response.ERROR_GOAL_TERMINATED

    # Without a goal id: all goals.
    everything = node.create_client(CancelGoal, "fibonacci/_action/cancel_goal")
    assert everything.wait_for_service(timeout_sec=10)
    response = wait(node, everything.call_async(CancelGoal.Request()))
    assert [i.goal_id for i in response.goals_canceling] == [second.goal_id]
    assert wait(node, second.get_result_async()).status == GoalStatus.STATUS_CANCELED

    unknown = GoalInfo(goal_id=first.goal_id)
    unknown.goal_id.uuid = [1] * 16
    response = wait(node, everything.call_async(CancelGoal.Request(goal_info=unknown)))
    assert response.return_code == CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID


def test_cancel_is_refused_by_default(node, send):
    finish = threading.Event()

    def execute(goal_handle):
        finish.wait(10)
        goal_handle.succeed()
        return Fibonacci.Result()

    ActionServer(node, Fibonacci, "fibonacci", execute)
    handle = send()
    response = wait(node, handle.cancel_goal_async())
    assert response.return_code == CancelGoal.Response.ERROR_REJECTED
    finish.set()
    assert wait(node, handle.get_result_async()).status == GoalStatus.STATUS_SUCCEEDED


def test_failures_abort_the_goal(node, send, log):
    def execute(goal_handle):
        if goal_handle.request.order == 1:
            raise ValueError("no luck")
        return None if goal_handle.request.order == 2 else Fibonacci.Result(sequence=[3])

    ActionServer(node, Fibonacci, "fibonacci", execute)
    for order, sequence in (1, []), (2, []), (3, [3]):
        response = wait(node, send(order).get_result_async())
        assert response.status == GoalStatus.STATUS_ABORTED
        assert response.result.sequence.tolist() == sequence
    assert "ValueError: no luck" in log.getvalue()
    assert "must return a Result, not None" in log.getvalue()


def test_status_topic(node, send, spin_until):
    ActionServer(node, Fibonacci, "fibonacci", fibonacci)
    handle = send()
    wait(node, handle.get_result_async())
    received = []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(
        GoalStatusArray, "fibonacci/_action/status", lambda m: received.extend(m.status_list), qos
    )
    spin_until(lambda: received)
    assert received[0].status == GoalStatus.STATUS_SUCCEEDED
    assert received[0].goal_info.goal_id == handle.goal_id


def test_result_of_unknown_goal(node, send, client):
    server = ActionServer(node, Fibonacci, "fibonacci", fibonacci)
    handle = send()
    wait(node, handle.get_result_async())
    server._goals.clear()
    assert wait(node, handle.get_result_async()).status == GoalStatus.STATUS_UNKNOWN


def test_destroy(node, client, spin_until):
    entities = len(node._entities)
    server = ActionServer(node, Fibonacci, "fibonacci", fibonacci)
    assert client.wait_for_server(timeout_sec=10)
    server.destroy()
    assert len(node._entities) == entities
    spin_until(lambda: not client.server_is_ready())
    client.destroy()
    assert not node._entities


def test_shutdown_while_a_goal_runs(node, send, log):
    ended = threading.Event()

    def execute(goal_handle):
        try:
            while True:
                goal_handle.publish_feedback(Fibonacci.Feedback())
                time.sleep(0.001)
        finally:
            ended.set()

    ActionServer(node, Fibonacci, "fibonacci", execute)
    handle = send()
    handle.get_result_async()
    rclpy.spin_once(node, timeout_sec=0.1)
    rclpy.shutdown()
    assert ended.wait(5)
    time.sleep(0.1)
    assert "ERROR" not in log.getvalue()


def test_everything_in_another_process(node, client):
    peer = subprocess.Popen(
        [sys.executable, str(Path(__file__).with_name("service_peer.py")), "87"]
    )
    try:
        adder = node.create_client(AddTwoInts, "add")
        getter = node.create_client(GetParameters, "service_peer/get_parameters")
        assert adder.wait_for_service(timeout_sec=20)
        assert getter.wait_for_service(timeout_sec=20)
        assert client.wait_for_server(timeout_sec=20)
        assert wait(node, adder.call_async(AddTwoInts.Request(a=1, b=2))).sum == 3
        response = wait(node, getter.call_async(GetParameters.Request(names=["names"])))
        assert response.values[0].string_array_value == ["a", "bc"]
        feedback = []
        handle = wait(node, client.send_goal_async(Fibonacci.Goal(order=5), feedback.append))
        result = wait(node, handle.get_result_async()).result
        assert result.sequence.tolist() == [1, 5]
        assert len(feedback) == 1
    finally:
        peer.kill()
        peer.wait()
