"""A single-threaded executor driven by a DDS wait set."""

from __future__ import annotations

import time
from typing import TYPE_CHECKING, Callable

from cyclonedds.core import WaitSet

from .context import Context, get_default_context

if TYPE_CHECKING:
    from .node import Node

# Longest uninterrupted wait. Python cannot handle Ctrl-C, and we cannot see
# shutdown() or new entities from other threads, while blocked inside DDS.
_MAX_WAIT_NS = 100_000_000
_QOS_CHECK_PERIOD_NS = 500_000_000


class ExternalShutdownException(Exception):
    """The context was shut down while the executor was waiting."""


class Executor:
    """Runs the callbacks of its nodes one at a time, in round-robin order."""

    def __init__(self, *, context: Context | None = None) -> None:
        self._context = context or get_default_context()
        self._nodes: list[Node] = []
        self._waitset: WaitSet | None = None
        self._cursor = 0
        self._next_qos_check = 0
        self._is_shutdown = False
        self._context._executors.append(self)

    @property
    def context(self) -> Context:
        return self._context

    def add_node(self, node: Node) -> bool:
        if node.context is not self._context:
            raise RuntimeError("Node belongs to a different context than the executor")
        if node in self._nodes:
            return False
        self._nodes.append(node)
        return True

    def remove_node(self, node: Node) -> None:
        if node in self._nodes:
            self._nodes.remove(node)

    def get_nodes(self) -> list[Node]:
        return list(self._nodes)

    def shutdown(self, timeout_sec: float | None = None) -> bool:
        self._is_shutdown = True
        with self._context._wait_lock:
            self._nodes.clear()
            self._waitset = None
        if self in self._context._executors:
            self._context._executors.remove(self)
        return True

    def spin(self) -> None:
        while self._context.ok() and not self._is_shutdown:
            self.spin_once()

    def spin_once(self, timeout_sec: float | None = None) -> None:
        callback = self._wait_for_callback(timeout_sec)
        if callback is not None:
            callback()
        elif not self._context.ok():
            raise ExternalShutdownException()

    def _wait_for_callback(self, timeout_sec: float | None) -> Callable[[], None] | None:
        deadline = None
        if timeout_sec is not None and timeout_sec >= 0:
            deadline = time.monotonic_ns() + int(timeout_sec * 1e9)
        while True:
            with self._context._wait_lock:
                if not self._context.ok() or self._is_shutdown:
                    return None
                waitset = self._sync_waitset()
                self._check_qos()
                callback = self._take_next()
                if callback is not None:
                    return callback
                now = time.monotonic_ns()
                if deadline is not None and now >= deadline:
                    return None
                wait_ns = self._time_to_wait(now, deadline)
                if wait_ns > 0:
                    waitset.wait(wait_ns)

    def _time_to_wait(self, now: int, deadline: int | None) -> int:
        limits = [_MAX_WAIT_NS]
        if deadline is not None:
            limits.append(deadline - now)
        for node in list(self._nodes):
            for timer in node.timers:
                until_due = timer.time_until_next_call()
                if until_due is not None:
                    limits.append(until_due)
        return min(limits)

    def _take_next(self) -> Callable[[], None] | None:
        entities = [e for node in list(self._nodes) for e in (*node.timers, *node.subscriptions)]
        for offset in range(len(entities)):
            index = (self._cursor + offset) % len(entities)
            callback = entities[index]._take()
            if callback is not None:
                self._cursor = index + 1
                return callback
        return None

    def _check_qos(self) -> None:
        now = time.monotonic_ns()
        if now < self._next_qos_check:
            return
        self._next_qos_check = now + _QOS_CHECK_PERIOD_NS
        for node in list(self._nodes):
            for endpoint in (*node.publishers, *node.subscriptions):
                endpoint._check_qos()

    def _sync_waitset(self) -> WaitSet:
        """Attach the current subscriptions and detach the destroyed ones."""
        if self._waitset is None:
            self._waitset = WaitSet(self._context._require_participant())
        wanted = [
            condition
            for node in list(self._nodes)
            for subscription in node.subscriptions
            if (condition := subscription._condition) is not None
        ]
        attached = self._waitset.get_entities()
        if wanted != attached:
            for condition in attached:
                if condition not in wanted:
                    self._waitset.detach(condition)
            for condition in wanted:
                self._waitset.attach(condition)  # no-op if already attached
        return self._waitset


class SingleThreadedExecutor(Executor):
    pass
