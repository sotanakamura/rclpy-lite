from __future__ import annotations

import re
import time
from typing import Any, Callable, TypeVar

from cyclonedds.core import WaitSet

from ..rmw_dds_common.msg import Gid, NodeEntitiesInfo, ParticipantEntitiesInfo
from . import _runtime
from .clock import Clock
from .logging import Logger, get_logger
from .publisher import Publisher
from .qos import DurabilityPolicy, QoSProfile
from .subscription import Subscription
from .timer import Timer

_M = TypeVar("_M")


class Node:
    def __init__(self, node_name: str) -> None:
        self._name = node_name
        self._waitset = WaitSet(_runtime.participant())
        self._entities: list[Any] = []  # publishers, subscriptions and timers
        self._clock = Clock()
        self._logger = get_logger(node_name)
        _runtime.nodes.append(self)
        _announce_nodes()

    def get_name(self) -> str:
        return self._name

    def get_logger(self) -> Logger:
        return self._logger

    def get_clock(self) -> Clock:
        return self._clock

    def create_publisher(
        self, msg_type: type, topic: str, qos_profile: QoSProfile | int
    ) -> Publisher:
        publisher = Publisher(msg_type, _absolute(topic), qos_profile, self._logger)
        self._entities.append(publisher)
        _announce_nodes()
        return publisher

    def create_subscription(
        self,
        msg_type: type[_M],
        topic: str,
        callback: Callable[[_M], Any],
        qos_profile: QoSProfile | int,
    ) -> Subscription:
        subscription = Subscription(
            msg_type, _absolute(topic), callback, qos_profile, self._logger, self._waitset
        )
        self._entities.append(subscription)
        _announce_nodes()
        return subscription

    def create_timer(self, timer_period_sec: float, callback: Callable[[], Any]) -> Timer:
        timer = Timer(timer_period_sec, callback)
        self._entities.append(timer)
        return timer

    def _destroy(self, entity: Any) -> None:
        self._entities.remove(entity)
        entity.destroy()
        _announce_nodes()

    destroy_publisher = destroy_subscription = destroy_timer = _destroy

    def destroy_node(self) -> None:
        for entity in list(self._entities):
            self._destroy(entity)
        _runtime.nodes.remove(self)
        _announce_nodes()
        del self._waitset

    def _info(self) -> NodeEntitiesInfo:
        return NodeEntitiesInfo(
            node_namespace="/",
            node_name=self._name,
            reader_gid_seq=[_gid(e._reader) for e in self._entities if isinstance(e, Subscription)],
            writer_gid_seq=[_gid(e._writer) for e in self._entities if isinstance(e, Publisher)],
        )

    def _take(self) -> Callable[[], Any] | None:
        """The next callback that is due."""
        for entity in list(self._entities):
            if callback := entity._take():
                # Go to the end of the queue, so that the others get their turn.
                self._entities.remove(entity)
                self._entities.append(entity)
                return callback
        return None

    def _wait(self, seconds: float) -> None:
        """Wait for a message or a timer."""
        timers = [entity for entity in self._entities if isinstance(entity, Timer)]
        until = min([time.monotonic() + seconds, *(timer._next_call for timer in timers)])
        wait_ns = int((until - time.monotonic()) * 1e9)
        if wait_ns > 0:
            self._waitset.wait(wait_ns)


def _announce_nodes() -> None:
    """Tell ROS 2 which nodes we have, for ``ros2 node list`` and rqt_graph.

    DDS itself only knows about publishers and subscriptions.
    """
    if not _runtime.graph_publisher:
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        _runtime.graph_publisher = Publisher(
            ParticipantEntitiesInfo, "ros_discovery_info", qos, get_logger("graph"), prefix=""
        )
    _runtime.graph_publisher.publish(
        ParticipantEntitiesInfo(
            gid=_gid(_runtime.participant()),
            node_entities_info_seq=[node._info() for node in _runtime.nodes],
        )
    )


def _gid(entity: Any) -> Gid:
    return Gid(data=entity.guid.bytes)


def _absolute(topic: str) -> str:
    name = topic if topic.startswith("/") else f"/{topic}"
    if not re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+", name):
        raise ValueError(f"invalid topic name {topic!r}")
    return name
