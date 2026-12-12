"""The context owns the DDS participant shared by all of its nodes."""

from __future__ import annotations

import os
import sys
import threading
from typing import TYPE_CHECKING, Sequence

from cyclonedds.domain import DomainParticipant
from cyclonedds.qos import Policy, Qos
from cyclonedds.topic import Topic

from . import _wire
from .exceptions import NotInitializedException
from .logging import get_logger

if TYPE_CHECKING:
    from .executors import Executor
    from .node import Node


def _domain_id_from_env() -> int:
    value = os.environ.get("ROS_DOMAIN_ID", "").strip()
    if not value:
        return 0
    try:
        return int(value)
    except ValueError:
        raise ValueError(f"ROS_DOMAIN_ID must be an integer, got {value!r}") from None


class Context:
    def __init__(self) -> None:
        self._participant: DomainParticipant | None = None
        self._ok = False
        self._domain_id = 0
        self._topics: dict[tuple[str, type], Topic] = {}
        self._nodes: list[Node] = []
        self._executors: list[Executor] = []
        self._executor: Executor | None = None  # used by rclpy_compat.spin()
        self._lock = threading.RLock()
        # Held by an executor while it waits on or takes from DDS entities, so
        # that shutdown() in another thread cannot delete them under its feet.
        # Lock order: _wait_lock before _lock.
        self._wait_lock = threading.RLock()

    def init(self, args: Sequence[str] | None = None, *, domain_id: int | None = None) -> None:
        with self._lock:
            if self._ok:
                raise RuntimeError("Context.init() must only be called once")
            if "--ros-args" in (sys.argv if args is None else args):
                get_logger("rclpy_compat").warning(
                    "--ros-args (remapping, parameters, ...) is not supported and is ignored"
                )
            self._domain_id = _domain_id_from_env() if domain_id is None else domain_id
            self._participant = DomainParticipant(
                self._domain_id, qos=Qos(Policy.Userdata(data=b"enclave=/;"))
            )
            self._ok = True

    def ok(self) -> bool:
        return self._ok

    def get_domain_id(self) -> int:
        self._require_participant()
        return self._domain_id

    def shutdown(self) -> None:
        if not self._shutdown():
            raise RuntimeError("Context is not initialized or was already shut down")

    def try_shutdown(self) -> None:
        self._shutdown()

    def _shutdown(self) -> bool:
        with self._lock:
            if not self._ok:
                return False
            self._ok = False
        # Executors see _ok and return, which releases the wait lock.
        with self._wait_lock, self._lock:
            for node in list(self._nodes):
                node.destroy_node()
            for executor in list(self._executors):
                executor.shutdown()
            self._executor = None
            self._topics.clear()
            self._participant = None
        return True

    def _require_participant(self) -> DomainParticipant:
        participant = self._participant
        if not self._ok or participant is None:
            raise NotInitializedException(
                "Not initialized: call rclpy_compat.init() first (or the context was shut down)"
            )
        return participant

    def _topic(self, dds_name: str, msg_type: type) -> Topic:
        with self._lock:
            participant = self._require_participant()
            key = (dds_name, msg_type)
            if key not in self._topics:
                self._topics[key] = Topic(participant, dds_name, _wire.wire_type(msg_type))
            return self._topics[key]


_default_context = Context()


def get_default_context() -> Context:
    return _default_context
