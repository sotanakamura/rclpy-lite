"""Console logging in the ROS 2 format, with the loggers of the standard library."""

import logging
from logging import Logger

handler = logging.StreamHandler()
handler.setFormatter(
    logging.Formatter("[{levelname}] [{created:.9f}] [{name}]: {message}", style="{")
)


def get_logger(name: str) -> Logger:
    logger = Logger(name, logging.INFO)
    logger.addHandler(handler)
    return logger
