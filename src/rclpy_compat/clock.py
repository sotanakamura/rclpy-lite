"""The node clock. Always system time; ``use_sim_time`` is not supported."""

import time

from .time import Time


class Clock:
    def now(self) -> Time:
        return Time(nanoseconds=time.time_ns())
