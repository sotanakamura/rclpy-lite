"""Interoperability with a real ROS 2, running in Docker on the host network."""

import os
import shutil
import subprocess
import sys
import time

import pytest
from numpy import float32, uint8

from rclpy_lite import Message, rclpy
from rclpy_lite.geometry_msgs.msg import Twist
from rclpy_lite.sensor_msgs.msg import JointState, Range
from rclpy_lite.std_msgs.msg import Header, String
from rclpy_lite.rclpy.qos import qos_profile_sensor_data

DISTRO = os.environ.get("ROS_DISTRO") or "lyrical"

pytestmark = [
    pytest.mark.ros,
    pytest.mark.skipif(
        sys.platform != "linux" or not shutil.which("docker"), reason="needs Docker on Linux"
    ),
]


class HumbleRange(Message):  # as in the README
    __ros_type__ = "sensor_msgs/msg/Range"

    header: Header
    radiation_type: uint8
    field_of_view: float32
    min_range: float32
    max_range: float32
    range: float32


def ros2(*args):
    command = ["docker", "run", "--rm", "--init", "--network", "host"]
    command += ["-e", "ROS_DOMAIN_ID=87", f"ros:{DISTRO}", "timeout", "40", "ros2", *args]
    return subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)


def finish(process, node):
    """Keep our node running until the ros2 command ends; return its output."""
    deadline = time.monotonic() + 60
    while process.poll() is None and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    if process.poll() is None:
        process.kill()
    stdout, stderr = process.communicate()
    assert process.returncode == 0, stdout + stderr
    return stdout, stderr


@pytest.mark.parametrize(
    ("msg", "type_name", "expected"),
    [
        (String(data="from lite"), "std_msgs/msg/String", "data: from lite"),
        (JointState(name=["elbow"], position=[1.5]), "sensor_msgs/msg/JointState", "- elbow"),
        (Range(range=2.5), "sensor_msgs/msg/Range", "\nrange: 2.5"),
    ],
)
def test_ros2_topic_echo(node, msg, type_name, expected):
    publisher = node.create_publisher(type(msg), "to_ros", 10)
    node.create_timer(0.1, lambda: publisher.publish(msg))
    stdout, stderr = finish(ros2("topic", "echo", "--once", "/to_ros", type_name), node)
    assert expected in stdout
    assert "hash" not in stderr.lower()


def test_ros2_topic_pub(node):
    strings, twists, ranges = [], [], []
    node.create_subscription(String, "s", strings.append, 10)
    node.create_subscription(Twist, "t", twists.append, qos_profile_sensor_data)
    range_type = HumbleRange if DISTRO == "humble" else Range
    node.create_subscription(range_type, "r", ranges.append, 10)
    first = ros2("topic", "pub", "-r", "10", "-t", "20", "/s", "std_msgs/msg/String", "{data: hi}")
    finish(first, node)
    second = ros2(
        "topic", "pub", "-r", "10", "-t", "20", "/t", "geometry_msgs/msg/Twist", "{linear: {x: 2.5}}"
    )
    finish(second, node)
    third = ros2(
        "topic", "pub", "-r", "10", "-t", "20", "/r", "sensor_msgs/msg/Range", "{range: 2.5}"
    )
    finish(third, node)
    assert strings and strings[0].data == "hi"
    assert twists and twists[0].linear.x == 2.5
    assert ranges and ranges[0].range == 2.5


def test_node_is_listed(node):
    node.create_publisher(String, "from_us", 10)
    node.create_subscription(Twist, "to_us", print, 10)
    stdout, _ = finish(ros2("node", "list", "--no-daemon", "--spin-time", "5"), node)
    assert "/test_node" in stdout.splitlines()
    stdout, _ = finish(ros2("node", "info", "--no-daemon", "--spin-time", "5", "/test_node"), node)
    subscribers, publishers = stdout.split("Service Servers:")[0].split("Publishers:")
    assert "/to_us: geometry_msgs/msg/Twist" in subscribers
    assert "/from_us: std_msgs/msg/String" in publishers


def test_topic_is_listed(node):
    node.create_publisher(String, "listed", 10)
    stdout, _ = finish(ros2("topic", "list", "-t", "--no-daemon", "--spin-time", "5"), node)
    assert "/listed [std_msgs/msg/String]" in stdout
