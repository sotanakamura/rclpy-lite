import io
import os
import time

import pytest

# Keep test traffic away from any ROS 2 system on the network's default domain.
os.environ["ROS_DOMAIN_ID"] = "87"

import rclpy_lite  # noqa: E402

rclpy_lite.ROS_DISTRO = os.environ.get("ROS_DISTRO") or "lyrical"

from rclpy_lite import rclpy  # noqa: E402
from rclpy_lite.rclpy import logging  # noqa: E402
from rclpy_lite.rclpy.node import Node  # noqa: E402


@pytest.fixture
def node():
    rclpy.init(args=[])
    yield Node("test_node")
    rclpy.shutdown()


@pytest.fixture
def spin_until(node):
    def spin_until(condition, timeout=10.0):
        deadline = time.monotonic() + timeout
        while not condition():
            assert time.monotonic() < deadline, "timed out"
            rclpy.spin_once(node, timeout_sec=0.05)

    return spin_until


@pytest.fixture
def log(monkeypatch):
    stream = io.StringIO()
    monkeypatch.setattr(logging.handler, "stream", stream)
    return stream
