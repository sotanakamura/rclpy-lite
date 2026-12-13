"""The connection to DDS, shared by all nodes of this process, and the spin loop."""

from __future__ import annotations

import os
import sys
import time
from typing import TYPE_CHECKING, Any, Callable
from xml.sax.saxutils import quoteattr

from cyclonedds.builtin import BuiltinDataReader, BuiltinTopicDcpsSubscription
from cyclonedds.domain import Domain, DomainParticipant
from cyclonedds.qos import Policy, Qos

import rclpy_lite

if TYPE_CHECKING:
    from .node import Node
    from .publisher import Publisher
    from .task import Future

# Python cannot handle Ctrl-C while it waits inside DDS, so never wait longer.
_MAX_WAIT = 0.1

_domain: Domain | None = None  # only with ROS_STATIC_PEERS
_participant: DomainParticipant | None = None
nodes: list[Node] = []
discovery: BuiltinDataReader | None = None  # tells about the subscriptions of others
graph_publisher: Publisher | None = None  # tells ROS 2 about the nodes


def init(*, args: Any = None, domain_id: int | None = None) -> None:
    """Join the DDS domain ``domain_id``, else ``ROS_DOMAIN_ID``, else 0. ``args`` is ignored."""
    global _domain, _participant, discovery
    if _participant:
        raise RuntimeError("init() was already called")
    _check_distro()
    if domain_id is None:
        domain_id = int(os.environ.get("ROS_DOMAIN_ID") or 0)
    if peers := os.environ.get("ROS_STATIC_PEERS"):
        _domain = Domain(domain_id, _peers_config(peers) + os.environ.get("CYCLONEDDS_URI", ""))
    _participant = DomainParticipant(domain_id, qos=Qos(Policy.Userdata(data=b"enclave=/;")))
    discovery = BuiltinDataReader(_participant, BuiltinTopicDcpsSubscription)


def _check_distro() -> None:
    """With the wrong definitions, fields could silently get the values of others."""
    distro = rclpy_lite.ROS_DISTRO
    if distro not in ("humble", "jazzy", "lyrical"):
        raise ValueError(f"rclpy_lite.ROS_DISTRO must be humble, jazzy or lyrical, not {distro!r}")
    for name, module in list(sys.modules.items()):
        if name.startswith("rclpy_lite.") and getattr(module, "ROS_DISTRO", distro) != distro:
            raise RuntimeError(f"Set rclpy_lite.ROS_DISTRO before importing {name}")


def _peers_config(peers: str) -> str:
    """Cyclone DDS configuration for addresses separated by semicolons, as in ROS 2.

    By default Cyclone DDS gives up on a peer that does not answer at first. Keep asking
    every second, so that the other side can be started later.
    """
    tags = "".join(
        f'<Peer address={quoteattr(peer.strip())} PruneDelay="inf"/>'
        for peer in peers.split(";")
        if peer.strip()
    )
    return (
        "<CycloneDDS><Domain><Discovery><ParticipantIndex>auto</ParticipantIndex>"
        "<MaxAutoParticipantIndex>32</MaxAutoParticipantIndex><SPDPInterval>1s</SPDPInterval>"
        f"<Peers>{tags}</Peers></Discovery></Domain></CycloneDDS>"
    )


def participant() -> DomainParticipant:
    if not _participant:
        raise RuntimeError("call rclpy.init() first")
    return _participant


def ok() -> bool:
    return _participant is not None


def shutdown() -> None:
    """Destroy all nodes, if any. Call it from the thread that spins."""
    global _domain, _participant, discovery, graph_publisher
    for node in list(nodes):
        node.destroy_node()
    _participant = discovery = graph_publisher = None
    _domain = None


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


def spin_until_future_complete(
    node: Node, future: Future, *, timeout_sec: float | None = None
) -> None:
    """Run callbacks until ``future`` is done, for up to ``timeout_sec``. Works in callbacks too."""
    deadline = float("inf") if timeout_sec is None else time.monotonic() + timeout_sec
    while node in nodes and not future.done() and time.monotonic() < deadline:
        spin_once(node, timeout_sec=min(_MAX_WAIT, max(deadline - time.monotonic(), 0)))


def wait_until(condition: Callable[[], bool], timeout_sec: float | None) -> bool:
    """Wait for something that happens without spinning, such as discovery."""
    deadline = float("inf") if timeout_sec is None else time.monotonic() + timeout_sec
    while not condition():
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.01)
    return True
