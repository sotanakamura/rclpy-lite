import time
from typing import Any, Callable


class Timer:
    """Create with :meth:`rclpy_lite.rclpy.node.Node.create_timer`."""

    def __init__(self, period: float, callback: Callable[[], Any]) -> None:
        self.callback = callback
        self._period = period
        self._next_call = time.monotonic() + period

    def cancel(self) -> None:
        self._next_call = float("inf")

    destroy = cancel

    def _take(self) -> Callable[[], Any] | None:
        """If due, schedule the next call and return the callback."""
        now = time.monotonic()
        if now < self._next_call:
            return None
        self._next_call = max(self._next_call + self._period, now)  # do not catch up
        return self.callback
