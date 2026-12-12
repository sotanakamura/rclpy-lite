"""QoS profiles (depth, history, reliability and durability)."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Any

from cyclonedds.qos import Policy, Qos
from cyclonedds.util import duration

from .logging import Logger


class HistoryPolicy(Enum):
    KEEP_LAST = 1
    KEEP_ALL = 2


class ReliabilityPolicy(Enum):
    RELIABLE = 1
    BEST_EFFORT = 2


class DurabilityPolicy(Enum):
    TRANSIENT_LOCAL = 1
    VOLATILE = 2


@dataclass
class QoSProfile:
    depth: int = 10
    history: HistoryPolicy = HistoryPolicy.KEEP_LAST
    reliability: ReliabilityPolicy = ReliabilityPolicy.RELIABLE
    durability: DurabilityPolicy = DurabilityPolicy.VOLATILE


qos_profile_sensor_data = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)


def to_dds_qos(profile: QoSProfile | int, user_data: bytes) -> Qos:
    if isinstance(profile, int):
        profile = QoSProfile(depth=profile)
    history: Any = Policy.History.KeepLast(max(profile.depth, 1))
    if profile.history == HistoryPolicy.KEEP_ALL:
        history = Policy.History.KeepAll
    reliability: Any = Policy.Reliability.Reliable(duration(seconds=1))  # longest publish()
    if profile.reliability == ReliabilityPolicy.BEST_EFFORT:
        reliability = Policy.Reliability.BestEffort
    policies = [
        history,
        reliability,
        Policy.DataRepresentation(use_cdrv0_representation=True),
        Policy.WriterDataLifecycle(autodispose=False),
        Policy.Userdata(data=user_data),
    ]
    if profile.durability == DurabilityPolicy.TRANSIENT_LOCAL:
        # The number of messages kept for late subscribers is set separately.
        policies.append(Policy.Durability.TransientLocal)
        policies.append(Policy.DurabilityService(0, history, -1, -1, -1))
    return Qos(*policies)


def warn_if_incompatible(status: Any, topic: str, logger: Logger) -> None:
    if status.total_count_change > 0:
        names = {2: "durability", 11: "reliability"}
        policy = names.get(status.last_policy_id, f"policy {status.last_policy_id}")
        logger.warning(
            f"Another node uses '{topic}' with incompatible QoS ({policy}). "
            "No messages are exchanged with it."
        )
