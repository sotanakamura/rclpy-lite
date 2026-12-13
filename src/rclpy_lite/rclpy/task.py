import concurrent.futures
from typing import Any


class Future(concurrent.futures.Future):
    """A result that arrives later. As in rclpy, reading it never waits."""

    def result(self) -> Any:
        """The result, or None if there is none yet."""
        return super().result() if self.done() else None

    def exception(self) -> BaseException | None:
        return super().exception() if self.done() else None
