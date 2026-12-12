from __future__ import annotations

from typing import Any, Callable

from cyclonedds.topic import Topic

from . import _names, _wire
from .clock import Clock
from .context import Context, get_default_context
from .exceptions import InvalidHandle
from .logging import RcutilsLogger, get_logger
from .publisher import Publisher
from .qos import QoSProfile, as_qos_profile
from .subscription import Subscription
from .timer import Timer


class Node:
    def __init__(
        self, node_name: str, *, context: Context | None = None, namespace: str | None = None
    ) -> None:
        self._name = _names.validate_node_name(node_name)
        self._namespace = _names.normalize_namespace(namespace)
        self._context = context or get_default_context()
        self._context._require_participant()
        self._publishers: list[Publisher] = []
        self._subscriptions: list[Subscription] = []
        self._timers: list[Timer] = []
        self._clock = Clock()
        self._logger = get_logger(self.get_fully_qualified_name()[1:].replace("/", "."))
        self._destroyed = False
        self._context._nodes.append(self)

    @property
    def context(self) -> Context:
        return self._context

    # Tuples, so that iterating stays safe while callbacks add or destroy entities.
    @property
    def publishers(self) -> tuple[Publisher, ...]:
        return tuple(self._publishers)

    @property
    def subscriptions(self) -> tuple[Subscription, ...]:
        return tuple(self._subscriptions)

    @property
    def timers(self) -> tuple[Timer, ...]:
        return tuple(self._timers)

    def get_name(self) -> str:
        return self._name

    def get_namespace(self) -> str:
        return self._namespace

    def get_fully_qualified_name(self) -> str:
        return _names.join(self._namespace, self._name)

    def get_logger(self) -> RcutilsLogger:
        return self._logger

    def get_clock(self) -> Clock:
        return self._clock

    def resolve_topic_name(self, topic: str) -> str:
        return _names.expand_topic_name(topic, self._name, self._namespace)

    def create_publisher(
        self, msg_type: type, topic: str, qos_profile: QoSProfile | int
    ) -> Publisher:
        qos, name, dds_topic = self._prepare(msg_type, topic, qos_profile)
        publisher = Publisher(dds_topic, msg_type, name, qos, self._logger)
        self._publishers.append(publisher)
        return publisher

    def create_subscription(
        self,
        msg_type: type,
        topic: str,
        callback: Callable[[Any], None],
        qos_profile: QoSProfile | int,
        *,
        raw: bool = False,
    ) -> Subscription:
        """With ``raw=True`` the callback receives the serialized ``bytes``."""
        if not callable(callback):
            raise TypeError("callback must be callable")
        qos, name, dds_topic = self._prepare(msg_type, topic, qos_profile)
        subscription = Subscription(dds_topic, msg_type, name, callback, qos, raw, self._logger)
        self._subscriptions.append(subscription)
        return subscription

    def create_timer(self, timer_period_sec: float, callback: Callable[[], None]) -> Timer:
        self._check_alive()
        timer = Timer(int(timer_period_sec * 1e9), callback)
        self._timers.append(timer)
        return timer

    def destroy_publisher(self, publisher: Publisher) -> bool:
        return self._destroy(self._publishers, publisher)

    def destroy_subscription(self, subscription: Subscription) -> bool:
        return self._destroy(self._subscriptions, subscription)

    def destroy_timer(self, timer: Timer) -> bool:
        return self._destroy(self._timers, timer)

    def destroy_node(self) -> None:
        self._destroyed = True
        for entities in (self._timers, self._subscriptions, self._publishers):
            for entity in list(entities):
                self._destroy(entities, entity)
        if self in self._context._nodes:
            self._context._nodes.remove(self)

    @staticmethod
    def _destroy(entities: list[Any], entity: Any) -> bool:
        if entity not in entities:
            return False
        entities.remove(entity)
        entity.destroy()
        return True

    def _check_alive(self) -> None:
        self._context._require_participant()
        if self._destroyed:
            raise InvalidHandle(f"Node {self.get_fully_qualified_name()!r} was destroyed")

    def _prepare(
        self, msg_type: type, topic: str, qos_profile: QoSProfile | int
    ) -> tuple[QoSProfile, str, Topic]:
        self._check_alive()
        _wire.check_msg_type(msg_type)
        qos = as_qos_profile(qos_profile)
        name = self.resolve_topic_name(topic)
        return qos, name, self._context._topic(_names.dds_topic_name(name), msg_type)
