from __future__ import annotations

import re
import time
from typing import Any, Callable, TypeVar

from cyclonedds.core import WaitSet

from . import _runtime
from .clock import Clock
from .logging import Logger, get_logger
from .publisher import Publisher
from .qos import QoSProfile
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
        return subscription

    def create_timer(self, timer_period_sec: float, callback: Callable[[], Any]) -> Timer:
        timer = Timer(timer_period_sec, callback)
        self._entities.append(timer)
        return timer

    def _destroy(self, entity: Any) -> None:
        self._entities.remove(entity)
        entity.destroy()

    destroy_publisher = destroy_subscription = destroy_timer = _destroy

    def destroy_node(self) -> None:
        for entity in list(self._entities):
            self._destroy(entity)
        _runtime.nodes.remove(self)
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
        timers = [entity for entity in self._entities if isinstance(entity, Timer)]
        until = min([time.monotonic() + seconds, *(timer._next_call for timer in timers)])
        wait_ns = int((until - time.monotonic()) * 1e9)
        if wait_ns > 0:
            self._waitset.wait(wait_ns)


def _absolute(topic: str) -> str:
    name = topic if topic.startswith("/") else f"/{topic}"
    if not re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+", name):
        raise ValueError(f"invalid topic name {topic!r}")
    return name
