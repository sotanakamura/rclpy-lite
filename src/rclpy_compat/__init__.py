"""rclpy-style API for talking to ROS 2 nodes without a ROS installation.

Not affiliated with or endorsed by the ROS project. Only a subset of rclpy is
implemented; see the README for the list.
"""

from __future__ import annotations

from typing import Sequence

from .context import Context, get_default_context
from .executors import Executor, SingleThreadedExecutor
from .node import Node

__version__ = "0.0.1"

__all__ = [
    "create_node",
    "get_default_context",
    "init",
    "ok",
    "shutdown",
    "spin",
    "spin_once",
    "try_shutdown",
]


def init(
    *,
    args: Sequence[str] | None = None,
    context: Context | None = None,
    domain_id: int | None = None,
) -> None:
    """Join the DDS domain (``domain_id``, else ``ROS_DOMAIN_ID``, else 0)."""
    (context or get_default_context()).init(args, domain_id=domain_id)


def ok(*, context: Context | None = None) -> bool:
    return (context or get_default_context()).ok()


def shutdown(*, context: Context | None = None) -> None:
    (context or get_default_context()).shutdown()


def try_shutdown(*, context: Context | None = None) -> None:
    """Like :func:`shutdown`, but does nothing if already shut down."""
    (context or get_default_context()).try_shutdown()


def create_node(
    node_name: str, *, context: Context | None = None, namespace: str | None = None
) -> Node:
    return Node(node_name, context=context, namespace=namespace)


def _executor_for(node: Node, executor: Executor | None) -> Executor:
    if executor is not None:
        return executor
    context = node.context
    if context._executor is None:
        context._executor = SingleThreadedExecutor(context=context)
    return context._executor


def spin(node: Node, executor: Executor | None = None) -> None:
    """Run callbacks until the context is shut down."""
    executor = _executor_for(node, executor)
    added = executor.add_node(node)
    try:
        executor.spin()
    finally:
        if added:
            executor.remove_node(node)


def spin_once(
    node: Node, *, executor: Executor | None = None, timeout_sec: float | None = None
) -> None:
    """Run at most one callback, waiting up to ``timeout_sec`` for it."""
    executor = _executor_for(node, executor)
    added = executor.add_node(node)
    try:
        executor.spin_once(timeout_sec=timeout_sec)
    finally:
        if added:
            executor.remove_node(node)
