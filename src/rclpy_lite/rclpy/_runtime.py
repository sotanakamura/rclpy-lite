"""The connection to DDS, shared by all nodes of this process, and the spin loop."""

from __future__ import annotations

import os
import time
from typing import TYPE_CHECKING, Any

from cyclonedds.domain import DomainParticipant
from cyclonedds.qos import Policy, Qos

if TYPE_CHECKING:
    from .node import Node
    from .publisher import Publisher

# Python cannot handle Ctrl-C while it waits inside DDS, so never wait longer.
_MAX_WAIT = 0.1

_participant: DomainParticipant | None = None
nodes: list[Node] = []
graph_publisher: Publisher | None = None  # tells ROS 2 about the nodes


def init(*, args: Any = None, domain_id: int | None = None) -> None:
    """Join the DDS domain ``domain_id``, else ``ROS_DOMAIN_ID``, else 0. ``args`` is ignored."""
    global _participant
    if _participant:
        raise RuntimeError("init() was already called")
    if domain_id is None:
        domain_id = int(os.environ.get("ROS_DOMAIN_ID") or 0)
    _participant = DomainParticipant(domain_id, qos=Qos(Policy.Userdata(data=b"enclave=/;")))


def participant() -> DomainParticipant:
    if not _participant:
        raise RuntimeError("call rclpy.init() first")
    return _participant


def ok() -> bool:
    return _participant is not None


def shutdown() -> None:
    """Destroy all nodes, if any. Call it from the thread that spins."""
    global _participant, graph_publisher
    for node in list(nodes):
        node.destroy_node()
    _participant = graph_publisher = None


def spin(node: Node) -> None:
    """Run callbacks until the node is destroyed, e.g. by :func:`shutdown`."""
    while node in nodes:
        spin_once(node)


def spin_once(node: Node, *, timeout_sec: float | None = None) -> None:
    """Run at most one callback, waiting up to ``timeout_sec`` for it."""
    deadline = float("inf") if timeout_sec is None else time.monotonic() + timeout_sec
    while node in nodes:
        if callback := node._take():
            callback()
            return
        wait = min(_MAX_WAIT, deadline - time.monotonic())
        if wait <= 0:
            return
        node._wait(wait)
