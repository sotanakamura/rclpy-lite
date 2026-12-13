from __future__ import annotations

import re
import time
from typing import Annotated, Any, Callable, TypeVar

from cyclonedds.core import WaitSet
from cyclonedds.qos import Policy
from numpy import uint8
from numpy.typing import NDArray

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
        if not _runtime.graph_publisher:
            _announce_nodes()  # maybe ROS 2 is there now
        timers = [entity for entity in self._entities if isinstance(entity, Timer)]
        until = min([time.monotonic() + seconds, *(timer._next_call for timer in timers)])
        wait_ns = int((until - time.monotonic()) * 1e9)
        if wait_ns > 0:
            self._waitset.wait(wait_ns)


class HumbleGid(Gid):
    data: Annotated[NDArray[uint8], 24]


class HumbleNodeInfo(NodeEntitiesInfo):
    reader_gid_seq: list[HumbleGid]
    writer_gid_seq: list[HumbleGid]


class HumbleParticipantInfo(ParticipantEntitiesInfo):
    gid: HumbleGid
    node_entities_info_seq: list[HumbleNodeInfo]


def _announce_nodes() -> None:
    """Tell ROS 2 which nodes we have, for ``ros2 node list`` and rqt_graph.

    DDS itself only knows about publishers and subscriptions. Humble cannot read the messages
    of later releases, so send nothing until a ROS 2 process shows up, and then use its format.
    """
    topic = "ros_discovery_info"
    if not _runtime.graph_publisher:
        found = [s for s in _runtime.discovery.take(1000) if getattr(s, "topic_name", "") == topic]
        if not found:
            return
        user_data = found[0].qos[Policy.Userdata]
        has_hash = user_data and b"typehash=" in user_data.data  # not in Humble
        _runtime.graph_publisher = Publisher(
            ParticipantEntitiesInfo if has_hash else HumbleParticipantInfo,
            topic,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            get_logger("graph"),
            prefix="",
        )

    info_type = _runtime.graph_publisher.msg_type
    humble = info_type is HumbleParticipantInfo
    node_type = HumbleNodeInfo if humble else NodeEntitiesInfo

    def gid(entity: Any) -> Gid:
        guid = entity.guid.bytes
        return HumbleGid(data=guid.ljust(24, b"\0")) if humble else Gid(data=guid)

    nodes = [
        node_type(
            node_namespace="/",
            node_name=node._name,
            reader_gid_seq=[gid(e._reader) for e in node._entities if isinstance(e, Subscription)],
            writer_gid_seq=[gid(e._writer) for e in node._entities if isinstance(e, Publisher)],
        )
        for node in _runtime.nodes
    ]
    _runtime.graph_publisher.publish(
        info_type(gid=gid(_runtime.participant()), node_entities_info_seq=nodes)
    )


def _absolute(topic: str) -> str:
    name = topic if topic.startswith("/") else f"/{topic}"
    if not re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+", name):
        raise ValueError(f"invalid topic name {topic!r}")
    return name
