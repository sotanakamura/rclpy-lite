"""Services, the way rmw_cyclonedds_cpp does them.

A service is a topic for the requests and one for the responses, which go to all clients.
Both start with 16 bytes that say which request it is: a number for the client, and a count.

Fast DDS, the default of ROS 2, sends these in a place that Cyclone DDS gives no access to.
It would also take our 16 bytes for the first fields, so never send it a request.
"""

from __future__ import annotations

import itertools
import re
import secrets
import struct
import uuid
from typing import Any, Callable

from cyclonedds.core import WaitSet
from cyclonedds.qos import Policy

from . import _runtime
from .logging import Logger
from .publisher import Publisher
from .qos import HistoryPolicy, QoSProfile
from .serialization import deserialize_message
from .subscription import Subscription
from .task import Future

_OTHER_DDS = "the node on the other side must run with RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"


class Service:
    """Create with :meth:`rclpy_lite.rclpy.node.Node.create_service`."""

    def __init__(
        self,
        srv_type: Any,
        srv_name: str,
        callback: Callable[[Any, Any], Any],
        logger: Logger,
        waitset: WaitSet,
    ) -> None:
        self.srv_type = srv_type
        self.srv_name = srv_name
        self.callback = callback
        self._logger = logger
        user_data = f"serviceid={uuid.uuid4().hex};".encode()
        self._publisher = Publisher(
            srv_type.Response, f"{srv_name}Reply", QoSProfile(), logger, "rr", user_data
        )
        self._subscription = _RequestSubscription(
            srv_type.Request, f"{srv_name}Request", self._on_sample,
            QoSProfile(history=HistoryPolicy.KEEP_ALL), logger, waitset, "rq", user_data,
        )  # fmt: skip

    def _on_sample(self, sample: Any) -> None:
        try:
            handle = sample.sample_info.publication_handle
            sender = self._subscription._reader.get_matched_publication_data(handle)
            client = sender and _id(sender)
            if not client:
                raise RuntimeError(f"the client has left, or {_OTHER_DDS}")
            request = deserialize_message(sample.data[:4] + sample.data[20:], self.srv_type.Request)
        except Exception as error:
            self._logger.error(f"Dropped a request to '{self.srv_name}': {error!r}")
            return
        # The client may have found us before we found it.
        _runtime.wait_until(lambda: client in _readers(self._publisher), timeout_sec=0.1)
        self._on_request(request, sample.data[4:20])

    def _on_request(self, request: Any, request_id: bytes) -> None:
        self._respond(self.callback(request, self.srv_type.Response()), request_id)

    def _respond(self, response: Any, request_id: bytes) -> None:
        self._publisher._publish(response, request_id)


class Client:
    """Create with :meth:`rclpy_lite.rclpy.node.Node.create_client`."""

    def __init__(self, srv_type: Any, srv_name: str, logger: Logger, waitset: WaitSet) -> None:
        self.srv_type = srv_type
        self.srv_name = srv_name
        self._number = secrets.randbits(64)
        self._count = itertools.count(1)
        self._futures: dict[bytes, Future] = {}  # by request id
        user_data = f"clientid={uuid.uuid4().hex};".encode()
        self._publisher = Publisher(
            srv_type.Request, f"{srv_name}Request", QoSProfile(), logger, "rq", user_data
        )
        self._subscription = _SampleSubscription(
            srv_type.Response, f"{srv_name}Reply", self._on_sample,
            QoSProfile(history=HistoryPolicy.KEEP_ALL), logger, waitset, "rr", user_data,
        )  # fmt: skip

    def service_is_ready(self) -> bool:
        services = _readers(self._publisher)
        if None in services:
            raise RuntimeError(f"Cannot use the service '{self.srv_name}': {_OTHER_DDS}")
        return bool(services & _writers(self._subscription))

    def wait_for_service(self, timeout_sec: float | None = None) -> bool:
        """Return whether the service is there."""
        return _runtime.wait_until(self.service_is_ready, timeout_sec)

    def call_async(self, request: Any) -> Future:
        """Send a request. The result of the future is the response.

        If the service is not there yet, the request is lost; see :meth:`wait_for_service`.
        """
        self.service_is_ready()  # fails if it uses another DDS
        request_id = struct.pack("<Qq", self._number, next(self._count))
        future = self._futures[request_id] = Future()
        self._publisher._publish(request, request_id)
        return future

    def _on_sample(self, sample: Any) -> None:
        future = self._futures.pop(sample.data[4:20], None)
        if not future or future.cancelled():
            return  # for another client, or no longer wanted
        try:
            response = deserialize_message(
                sample.data[:4] + sample.data[20:], self.srv_type.Response
            )
        except Exception as error:
            future.set_exception(error)
        else:
            future.set_result(response)


class _SampleSubscription(Subscription):
    """Calls back with the sample as it came from DDS."""

    def _callback_for(self, sample: Any) -> Callable[[], Any]:
        return lambda: self.callback(sample)


class _RequestSubscription(_SampleSubscription):
    def _take(self) -> Callable[[], Any] | None:
        found = self._reader.get_subscription_matched_status().total_count_change
        if found > 0 and None in _writers(self):
            name = self.topic_name.removesuffix("Request")
            self._logger.warning(f"Cannot serve a client of '{name}': {_OTHER_DDS}")
        return super()._take()


def _readers(publisher: Publisher) -> set[bytes | None]:
    """The ids of the clients or services that receive from ``publisher``."""
    writer = publisher._writer
    found = map(writer.get_matched_subscription_data, writer.get_matched_subscriptions())
    return {_id(endpoint) for endpoint in found if endpoint}


def _writers(subscription: Subscription) -> set[bytes | None]:
    reader = subscription._reader
    found = map(reader.get_matched_publication_data, reader.get_matched_publications())
    return {_id(endpoint) for endpoint in found if endpoint}


def _id(endpoint: Any) -> bytes | None:
    """Only clients and services of rmw_cyclonedds_cpp, and ours, have one."""
    user_data = endpoint.qos[Policy.Userdata]
    match = re.search(rb"(?:client|service)id=([^;]*);", user_data.data if user_data else b"")
    return match and match[1]
