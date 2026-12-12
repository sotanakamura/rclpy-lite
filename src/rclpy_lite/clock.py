"""The system time, e.g. for ``header.stamp = node.get_clock().now().to_msg()``."""

import time
from dataclasses import dataclass

from .msgs.builtin_interfaces.msg import Time as TimeMsg


@dataclass
class Time:
    nanoseconds: int  # since the Unix epoch

    def to_msg(self) -> TimeMsg:
        sec, nanosec = divmod(self.nanoseconds, 1_000_000_000)
        return TimeMsg(sec=sec, nanosec=nanosec)


class Clock:
    def now(self) -> Time:
        return Time(time.time_ns())
