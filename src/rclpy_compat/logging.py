"""Console logging in the ROS 2 format, on top of the standard library."""

from __future__ import annotations

import logging as _logging
import sys
import time
from enum import IntEnum


class LoggingSeverity(IntEnum):
    UNSET = 0
    DEBUG = 10
    INFO = 20
    WARN = 30
    ERROR = 40
    FATAL = 50


class _Handler(_logging.Handler):
    def emit(self, record: _logging.LogRecord) -> None:
        try:
            # Not record.created: it is a float and loses the nanoseconds.
            sec, nsec = divmod(time.time_ns(), 1_000_000_000)
            name = record.name.removeprefix("rclpy_compat.")
            severity = LoggingSeverity(record.levelno).name
            line = f"[{severity}] [{sec}.{nsec:09d}] [{name}]: {record.getMessage()}"
            print(line, file=sys.stderr, flush=True)
        except Exception:
            self.handleError(record)


_root = _logging.getLogger("rclpy_compat")
_root.setLevel(_logging.INFO)
_root.propagate = False
_root.addHandler(_Handler())


class RcutilsLogger:
    def __init__(self, name: str) -> None:
        self.name = name
        self._logger = _root.getChild(name)

    def set_level(self, level: LoggingSeverity) -> None:
        self._logger.setLevel(int(level))

    def get_effective_level(self) -> LoggingSeverity:
        return LoggingSeverity(self._logger.getEffectiveLevel())

    def debug(self, message: object) -> None:
        self._log(LoggingSeverity.DEBUG, message)

    def info(self, message: object) -> None:
        self._log(LoggingSeverity.INFO, message)

    def warning(self, message: object) -> None:
        self._log(LoggingSeverity.WARN, message)

    warn = warning

    def error(self, message: object) -> None:
        self._log(LoggingSeverity.ERROR, message)

    def fatal(self, message: object) -> None:
        self._log(LoggingSeverity.FATAL, message)

    def _log(self, severity: LoggingSeverity, message: object) -> None:
        # "%s" so that a literal % in the message is left alone.
        self._logger.log(int(severity), "%s", message)


def get_logger(name: str) -> RcutilsLogger:
    return RcutilsLogger(name)
