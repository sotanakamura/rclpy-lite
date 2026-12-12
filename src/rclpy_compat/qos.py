"""QoS profiles (depth, history, reliability and durability)."""

from __future__ import annotations

from enum import Enum, IntEnum
from typing import Any

from cyclonedds.qos import Policy, Qos
from cyclonedds.util import duration

__all__ = [
    "DurabilityPolicy",
    "HistoryPolicy",
    "InvalidQoSProfileException",
    "QoSDurabilityPolicy",
    "QoSHistoryPolicy",
    "QoSPresetProfiles",
    "QoSProfile",
    "QoSReliabilityPolicy",
    "ReliabilityPolicy",
    "qos_profile_parameters",
    "qos_profile_sensor_data",
    "qos_profile_services_default",
    "qos_profile_system_default",
]


class InvalidQoSProfileException(Exception):
    pass


class HistoryPolicy(IntEnum):
    SYSTEM_DEFAULT = 0
    KEEP_LAST = 1
    KEEP_ALL = 2


class ReliabilityPolicy(IntEnum):
    SYSTEM_DEFAULT = 0
    RELIABLE = 1
    BEST_EFFORT = 2


class DurabilityPolicy(IntEnum):
    SYSTEM_DEFAULT = 0
    TRANSIENT_LOCAL = 1
    VOLATILE = 2


QoSHistoryPolicy = HistoryPolicy
QoSReliabilityPolicy = ReliabilityPolicy
QoSDurabilityPolicy = DurabilityPolicy


class QoSProfile:
    """Same rules as rclpy: at least one of ``depth`` and ``history`` is required."""

    def __init__(
        self,
        *,
        depth: int | None = None,
        history: HistoryPolicy | None = None,
        reliability: ReliabilityPolicy = ReliabilityPolicy.RELIABLE,
        durability: DurabilityPolicy = DurabilityPolicy.VOLATILE,
    ) -> None:
        if history is None:
            if depth is None:
                raise InvalidQoSProfileException("History and/or depth settings are required.")
            history = HistoryPolicy.KEEP_LAST
        elif history == HistoryPolicy.KEEP_LAST and depth is None:
            raise InvalidQoSProfileException("History set to KEEP_LAST without a depth setting.")
        depth = 0 if depth is None else depth
        if not isinstance(depth, int) or depth < 0:
            raise ValueError(f"depth must be a non-negative integer, got {depth!r}")
        self.depth = depth
        self.history = HistoryPolicy(history)
        self.reliability = ReliabilityPolicy(reliability)
        self.durability = DurabilityPolicy(durability)

    def __eq__(self, other: object) -> bool:
        if not isinstance(other, QoSProfile):
            return NotImplemented
        return vars(self) == vars(other)

    __hash__ = None  # type: ignore[assignment]

    def __repr__(self) -> str:
        return (
            f"QoSProfile(depth={self.depth}, history={self.history.name}, "
            f"reliability={self.reliability.name}, durability={self.durability.name})"
        )


def as_qos_profile(value: QoSProfile | int) -> QoSProfile:
    """rclpy accepts a bare integer as a KEEP_LAST depth."""
    if isinstance(value, QoSProfile):
        return value
    if isinstance(value, int) and not isinstance(value, bool):
        return QoSProfile(depth=value)
    raise TypeError(f"Expected QoSProfile or int, got {value!r}")


# How long publish() may block when a reliable reader cannot keep up.
_MAX_BLOCKING_TIME = duration(seconds=1)


def to_dds_qos(profile: QoSProfile, user_data: bytes) -> Qos:
    """Translate to DDS. SYSTEM_DEFAULT means keep last, reliable, volatile."""
    if profile.history == HistoryPolicy.KEEP_ALL:
        history: Any = Policy.History.KeepAll
    else:
        history = Policy.History.KeepLast(max(profile.depth, 1))

    policies: list[Any] = [
        history,
        Policy.Reliability.BestEffort
        if profile.reliability == ReliabilityPolicy.BEST_EFFORT
        else Policy.Reliability.Reliable(_MAX_BLOCKING_TIME),
        Policy.DataRepresentation(use_cdrv0_representation=True),
        Policy.WriterDataLifecycle(autodispose=False),
        Policy.Userdata(data=user_data),
    ]
    if profile.durability == DurabilityPolicy.TRANSIENT_LOCAL:
        # Cyclone DDS takes the number of samples kept for late joiners from
        # the durability service, not from the history policy.
        policies += [
            Policy.Durability.TransientLocal,
            Policy.DurabilityService(
                cleanup_delay=0,
                history=history,
                max_samples=-1,
                max_instances=-1,
                max_samples_per_instance=-1,
            ),
        ]
    else:
        policies.append(Policy.Durability.Volatile)
    return Qos(*policies)


qos_profile_sensor_data = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
qos_profile_services_default = QoSProfile(depth=10)
qos_profile_parameters = QoSProfile(depth=1000)
qos_profile_system_default = QoSProfile(
    history=HistoryPolicy.SYSTEM_DEFAULT,
    reliability=ReliabilityPolicy.SYSTEM_DEFAULT,
    durability=DurabilityPolicy.SYSTEM_DEFAULT,
)


class QoSPresetProfiles(Enum):
    SENSOR_DATA = qos_profile_sensor_data
    SERVICES_DEFAULT = qos_profile_services_default
    PARAMETERS = qos_profile_parameters
    SYSTEM_DEFAULT = qos_profile_system_default


# DDS policy ids, as reported by the "incompatible QoS" statuses.
_POLICY_NAMES = {
    2: "DURABILITY",
    4: "DEADLINE",
    6: "OWNERSHIP",
    8: "LIVELINESS",
    11: "RELIABILITY",
    23: "DATA_REPRESENTATION",
    24: "TYPE_CONSISTENCY",
}


def policy_name(policy_id: int) -> str:
    return _POLICY_NAMES.get(policy_id, f"policy id {policy_id}")
