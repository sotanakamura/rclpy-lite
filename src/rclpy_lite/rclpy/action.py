"""Actions: three services to send goals, cancel them and get results, and two topics."""

from __future__ import annotations

import threading
import time
import uuid
from enum import Enum
from functools import lru_cache
from types import SimpleNamespace
from typing import TYPE_CHECKING, Any, Callable

from numpy import frombuffer, int8, uint8

from ..action_msgs.msg import GoalInfo, GoalStatus, GoalStatusArray
from ..action_msgs.srv import CancelGoal
from ..builtin_interfaces.msg import Time
from ..unique_identifier_msgs.msg import UUID
from . import _runtime
from .message import Message
from .qos import DurabilityPolicy, QoSProfile
from .task import Future

if TYPE_CHECKING:
    from .node import Node

_KEEP_RESULTS = 10.0  # seconds


class GoalResponse(Enum):
    REJECT = 1
    ACCEPT = 2


class CancelResponse(Enum):
    REJECT = 1
    ACCEPT = 2


@lru_cache(maxsize=None)
def _types(action: Any) -> Any:
    """What ROS 2 generates for an action besides Goal, Result and Feedback."""
    name = action.Goal.__ros_type__.removesuffix("_Goal")

    def message(suffix: str, **annotations: Any) -> type:
        namespace = {"__ros_type__": f"{name}_{suffix}", "__annotations__": annotations}
        return type(suffix, (Message,), namespace)

    return SimpleNamespace(
        SendGoal=SimpleNamespace(
            Request=message("SendGoal_Request", goal_id=UUID, goal=action.Goal),
            Response=message("SendGoal_Response", accepted=bool, stamp=Time),
        ),
        GetResult=SimpleNamespace(
            Request=message("GetResult_Request", goal_id=UUID),
            Response=message("GetResult_Response", status=int8, result=action.Result),
        ),
        FeedbackMessage=message("FeedbackMessage", goal_id=UUID, feedback=action.Feedback),
    )


class ServerGoalHandle:
    """A goal that an :class:`ActionServer` works on."""

    def __init__(self, server: ActionServer, goal_id: UUID, request: Any) -> None:
        self.goal_id = goal_id
        self.request = request
        self.status = GoalStatus.STATUS_EXECUTING
        self._server = server
        self._accepted_at = server._node.get_clock().now()
        self._info = GoalInfo(goal_id=goal_id, stamp=self._accepted_at.to_msg())
        self._response = Future()  # to those who ask for the result
        self._finished_at = float("inf")

    @property
    def is_active(self) -> bool:
        return self.status in (GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)

    @property
    def is_cancel_requested(self) -> bool:
        return self.status == GoalStatus.STATUS_CANCELING

    def publish_feedback(self, feedback: Any) -> None:
        message = self._server._types.FeedbackMessage(goal_id=self.goal_id, feedback=feedback)
        self._server._feedback_publisher.publish(message)

    def succeed(self) -> None:
        self._server._set_status(self, GoalStatus.STATUS_SUCCEEDED)

    def abort(self) -> None:
        self._server._set_status(self, GoalStatus.STATUS_ABORTED)

    def canceled(self) -> None:
        self._server._set_status(self, GoalStatus.STATUS_CANCELED)


class ActionServer:
    """Runs ``execute_callback(goal_handle)`` for each goal, in a thread of its own.

    Unlike in rclpy, it may therefore take its time without holding up the other callbacks.
    It calls ``goal_handle.succeed()``, ``abort()`` or ``canceled()`` and returns the result.

    ``goal_callback(goal)`` may refuse goals; without it, all are accepted.
    ``cancel_callback(goal_handle)`` may allow to cancel; without it, no goal can be canceled.
    """

    def __init__(
        self,
        node: Node,
        action_type: Any,
        action_name: str,
        execute_callback: Callable[[ServerGoalHandle], Any],
        *,
        goal_callback: Callable[[Any], GoalResponse] = lambda goal: GoalResponse.ACCEPT,
        cancel_callback: Callable[
            [ServerGoalHandle], CancelResponse
        ] = lambda goal_handle: CancelResponse.REJECT,
    ) -> None:
        self._node = node
        self._action_type = action_type
        self._types = _types(action_type)
        self._execute_callback = execute_callback
        self._goal_callback = goal_callback
        self._cancel_callback = cancel_callback
        self._goals: dict[bytes, ServerGoalHandle] = {}
        self._lock = threading.RLock()  # for the goals and their status

        name = f"{action_name}/_action"
        self._cancel_service = node.create_service(
            CancelGoal, f"{name}/cancel_goal", self._on_cancel
        )
        # These two send their responses themselves.
        self._goal_service = node.create_service(self._types.SendGoal, f"{name}/send_goal", None)
        self._goal_service._on_request = self._on_goal
        self._result_service = node.create_service(
            self._types.GetResult, f"{name}/get_result", None
        )
        self._result_service._on_request = self._on_get_result
        self._feedback_publisher = node.create_publisher(
            self._types.FeedbackMessage, f"{name}/feedback", 10
        )
        self._status_publisher = node.create_publisher(
            GoalStatusArray,
            f"{name}/status",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )

    def destroy(self) -> None:
        self._node.destroy_publisher(self._status_publisher)  # first, see _exists
        self._node.destroy_publisher(self._feedback_publisher)
        for service in (self._goal_service, self._result_service, self._cancel_service):
            self._node.destroy_service(service)

    def _on_goal(self, request: Any, request_id: bytes) -> None:
        key = request.goal_id.uuid.tobytes()
        goal = ServerGoalHandle(self, request.goal_id, request.goal)
        accepted = (
            key not in self._goals and self._goal_callback(request.goal) == GoalResponse.ACCEPT
        )
        response = self._types.SendGoal.Response(accepted=accepted, stamp=goal._info.stamp)
        self._goal_service._respond(response, request_id)
        if accepted:
            with self._lock:
                oldest = time.monotonic() - _KEEP_RESULTS
                self._goals = {k: g for k, g in self._goals.items() if g._finished_at > oldest}
                self._goals[key] = goal
                self._publish_status()
            threading.Thread(target=self._execute, args=(goal,), daemon=True).start()

    def _execute(self, goal: ServerGoalHandle) -> None:
        """Runs in the thread of the goal."""
        result = None
        try:
            result = self._execute_callback(goal)
            if not isinstance(result, self._action_type.Result):
                raise TypeError(f"the execute callback must return a Result, not {result!r}")
        except Exception:
            if self._exists():  # else it may just have failed to publish feedback
                self._node.get_logger().exception("A goal failed")
            result = self._action_type.Result()
        if goal.is_active:
            goal.abort()
        goal._response.set_result(self._types.GetResult.Response(status=goal.status, result=result))

    def _on_get_result(self, request: Any, request_id: bytes) -> None:
        def respond(future: Future) -> None:
            if self._exists():
                self._result_service._respond(future.result(), request_id)

        goal = self._goals.get(request.goal_id.uuid.tobytes())
        if goal:
            goal._response.add_done_callback(respond)
        else:
            self._result_service._respond(self._types.GetResult.Response(), request_id)

    def _on_cancel(self, request: Any, response: Any) -> Any:
        """Cancel one goal, those accepted up to some time, both, or, without either, all."""
        key = request.goal_info.goal_id.uuid.tobytes()
        stamp = request.goal_info.stamp
        until = stamp.sec * 10**9 + stamp.nanosec
        one = any(key)
        with self._lock:
            goals = [
                goal
                for k, goal in self._goals.items()
                if (one and k == key)
                or (until and goal._accepted_at.nanoseconds <= until)
                or not (one or until)
            ]
            active = [goal for goal in goals if goal.status == GoalStatus.STATUS_EXECUTING]
            for goal in active:
                if self._cancel_callback(goal) == CancelResponse.ACCEPT:
                    self._set_status(goal, GoalStatus.STATUS_CANCELING)
                    response.goals_canceling.append(goal._info)
        if response.goals_canceling:
            response.return_code = CancelGoal.Response.ERROR_NONE
        elif active:
            response.return_code = CancelGoal.Response.ERROR_REJECTED
        elif one:
            response.return_code = (
                CancelGoal.Response.ERROR_GOAL_TERMINATED
                if goals
                else CancelGoal.Response.ERROR_UNKNOWN_GOAL_ID
            )
        return response

    def _set_status(self, goal: ServerGoalHandle, status: int) -> None:
        with self._lock:
            if not goal.is_active:
                raise RuntimeError("the goal has already ended")
            goal.status = status
            if not goal.is_active:
                goal._finished_at = time.monotonic()
            self._publish_status()

    def _publish_status(self) -> None:
        if self._exists():
            status_list = [
                GoalStatus(goal_info=goal._info, status=goal.status)
                for goal in self._goals.values()
            ]
            self._status_publisher.publish(GoalStatusArray(status_list=status_list))

    def _exists(self) -> bool:
        node = self._node
        return node in _runtime.nodes and self._status_publisher in node._entities


class ClientGoalHandle:
    """A goal that was sent with :meth:`ActionClient.send_goal_async`."""

    def __init__(self, client: ActionClient, goal_id: UUID, accepted: bool, stamp: Time) -> None:
        self.goal_id = goal_id
        self.accepted = accepted
        self.stamp = stamp
        self._client = client

    def get_result_async(self) -> Future:
        """The result of the future has the fields ``status`` and ``result``."""
        client = self._client
        future = client._result_client.call_async(
            client._types.GetResult.Request(goal_id=self.goal_id)
        )
        key = self.goal_id.uuid.tobytes()
        future.add_done_callback(lambda _: client._feedback_callbacks.pop(key, None))
        return future

    def cancel_goal_async(self) -> Future:
        """The result of the future is an ``action_msgs.srv.CancelGoal.Response``."""
        request = CancelGoal.Request(goal_info=GoalInfo(goal_id=self.goal_id))
        return self._client._cancel_client.call_async(request)


class ActionClient:
    def __init__(self, node: Node, action_type: Any, action_name: str) -> None:
        self._node = node
        self._types = _types(action_type)
        self._feedback_callbacks: dict[bytes, Callable[[Any], Any]] = {}  # by goal id
        name = f"{action_name}/_action"
        self._goal_client = node.create_client(self._types.SendGoal, f"{name}/send_goal")
        self._result_client = node.create_client(self._types.GetResult, f"{name}/get_result")
        self._cancel_client = node.create_client(CancelGoal, f"{name}/cancel_goal")
        self._feedback_subscription = node.create_subscription(
            self._types.FeedbackMessage, f"{name}/feedback", self._on_feedback, 10
        )

    def destroy(self) -> None:
        for client in (self._goal_client, self._result_client, self._cancel_client):
            self._node.destroy_client(client)
        self._node.destroy_subscription(self._feedback_subscription)

    def server_is_ready(self) -> bool:
        clients = (self._goal_client, self._result_client, self._cancel_client)
        return all(client.service_is_ready() for client in clients) and bool(
            self._feedback_subscription._reader.get_matched_publications()
        )

    def wait_for_server(self, timeout_sec: float | None = None) -> bool:
        """Return whether the server is there."""
        return _runtime.wait_until(self.server_is_ready, timeout_sec)

    def send_goal_async(
        self, goal: Any, feedback_callback: Callable[[Any], Any] | None = None
    ) -> Future:
        """The result of the future is a :class:`ClientGoalHandle`, also if it was refused.

        ``feedback_callback`` gets messages with the fields ``goal_id`` and ``feedback``.
        """
        key = uuid.uuid4().bytes
        goal_id = UUID(uuid=frombuffer(key, uint8))
        if feedback_callback:
            self._feedback_callbacks[key] = feedback_callback
        handle_future = Future()

        def on_response(future: Future) -> None:
            response = future.result()
            if not response.accepted:
                self._feedback_callbacks.pop(key, None)
            handle_future.set_result(
                ClientGoalHandle(self, goal_id, response.accepted, response.stamp)
            )

        request = self._types.SendGoal.Request(goal_id=goal_id, goal=goal)
        self._goal_client.call_async(request).add_done_callback(on_response)
        return handle_future

    def _on_feedback(self, message: Any) -> None:
        if callback := self._feedback_callbacks.get(message.goal_id.uuid.tobytes()):
            callback(message)
