from __future__ import annotations

import time
from typing import Callable


class Timer:
    """Create with :meth:`rclpy_compat.node.Node.create_timer`."""

    def __init__(self, timer_period_ns: int, callback: Callable[[], None]) -> None:
        if timer_period_ns < 0:
            raise ValueError("timer period must not be negative")
        self.timer_period_ns = timer_period_ns
        self.callback = callback
        self._canceled = False
        self._next_call = time.monotonic_ns() + timer_period_ns

    def cancel(self) -> None:
        self._canceled = True

    def reset(self) -> None:
        self._next_call = time.monotonic_ns() + self.timer_period_ns
        self._canceled = False

    def is_canceled(self) -> bool:
        return self._canceled

    def is_ready(self) -> bool:
        return not self._canceled and time.monotonic_ns() >= self._next_call

    def time_until_next_call(self) -> int | None:
        """Nanoseconds until the timer is due, or None if it is canceled."""
        return None if self._canceled else self._next_call - time.monotonic_ns()

    def destroy(self) -> None:
        self.cancel()

    def _take(self) -> Callable[[], None] | None:
        """If due, schedule the next call and return the callback."""
        if not self.is_ready():
            return None
        now = time.monotonic_ns()
        self._next_call += self.timer_period_ns
        if self._next_call < now:
            # Fell behind: skip the missed calls but keep the original phase.
            if self.timer_period_ns:
                missed = (now - self._next_call) // self.timer_period_ns + 1
                self._next_call += missed * self.timer_period_ns
            else:
                self._next_call = now
        return self.callback
