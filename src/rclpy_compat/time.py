"""Time and Duration."""

from __future__ import annotations

from dataclasses import dataclass

from .msgs.builtin_interfaces.msg import Duration as DurationMsg
from .msgs.builtin_interfaces.msg import Time as TimeMsg

_NS = 1_000_000_000


@dataclass(frozen=True, order=True, init=False)
class Duration:
    nanoseconds: int

    def __init__(self, *, seconds: float = 0, nanoseconds: int = 0) -> None:
        object.__setattr__(self, "nanoseconds", int(seconds * _NS) + int(nanoseconds))

    def to_msg(self) -> DurationMsg:
        sec, nanosec = divmod(self.nanoseconds, _NS)
        return DurationMsg(sec=sec, nanosec=nanosec)

    @classmethod
    def from_msg(cls, msg: DurationMsg) -> Duration:
        return cls(nanoseconds=msg.sec * _NS + msg.nanosec)


@dataclass(frozen=True, order=True, init=False)
class Time:
    """System time, in nanoseconds since the Unix epoch."""

    nanoseconds: int

    def __init__(self, *, seconds: float = 0, nanoseconds: int = 0) -> None:
        object.__setattr__(self, "nanoseconds", int(seconds * _NS) + int(nanoseconds))

    def seconds_nanoseconds(self) -> tuple[int, int]:
        return divmod(self.nanoseconds, _NS)

    def to_msg(self) -> TimeMsg:
        sec, nanosec = self.seconds_nanoseconds()
        return TimeMsg(sec=sec, nanosec=nanosec)

    @classmethod
    def from_msg(cls, msg: TimeMsg) -> Time:
        return cls(nanoseconds=msg.sec * _NS + msg.nanosec)

    def __add__(self, other: Duration) -> Time:
        if not isinstance(other, Duration):
            return NotImplemented
        return Time(nanoseconds=self.nanoseconds + other.nanoseconds)

    def __sub__(self, other: Time | Duration) -> Time | Duration:
        if isinstance(other, Time):
            return Duration(nanoseconds=self.nanoseconds - other.nanoseconds)
        if isinstance(other, Duration):
            return Time(nanoseconds=self.nanoseconds - other.nanoseconds)
        return NotImplemented
