import os
import subprocess
import sys

import pytest

from rclpy_compat import _names
from rclpy_compat.exceptions import (
    InvalidNamespaceException,
    InvalidNodeNameException,
    InvalidTopicNameException,
)
from rclpy_compat.qos import (
    HistoryPolicy,
    InvalidQoSProfileException,
    QoSProfile,
    as_qos_profile,
)
from rclpy_compat.time import Duration, Time


@pytest.mark.parametrize(
    ("topic", "namespace", "expected"),
    [
        ("chatter", "/", "/chatter"),
        ("chatter", "/robot", "/robot/chatter"),
        ("a/b", "/robot", "/robot/a/b"),
        ("/chatter", "/robot", "/chatter"),
        ("~/state", "/robot", "/robot/node/state"),
        ("~", "/", "/node"),
    ],
)
def test_expand_topic_name(topic, namespace, expected):
    assert _names.expand_topic_name(topic, "node", namespace) == expected


@pytest.mark.parametrize("topic", ["", "/", "a//b", "a/", "1a", "a b", "~a", "a-b", "x\n"])
def test_invalid_topic_names(topic):
    with pytest.raises(InvalidTopicNameException):
        _names.expand_topic_name(topic, "node", "/")


def test_node_names_and_namespaces():
    assert _names.normalize_namespace(None) == "/"
    assert _names.normalize_namespace("robot/arm") == "/robot/arm"
    with pytest.raises(InvalidNamespaceException):
        _names.normalize_namespace("/robot/")
    with pytest.raises(InvalidNodeNameException):
        _names.validate_node_name("a/b")


def test_qos_profile_rules():
    assert as_qos_profile(5) == QoSProfile(depth=5, history=HistoryPolicy.KEEP_LAST)
    with pytest.raises(InvalidQoSProfileException):
        QoSProfile()
    with pytest.raises(InvalidQoSProfileException):
        QoSProfile(history=HistoryPolicy.KEEP_LAST)
    QoSProfile(history=HistoryPolicy.KEEP_ALL)


def test_time_arithmetic_and_messages():
    time = Time(seconds=1, nanoseconds=5)
    assert time.seconds_nanoseconds() == (1, 5)
    assert Time.from_msg(time.to_msg()) == time
    assert (time + Duration(seconds=2)) - time == Duration(seconds=2)
    assert Duration.from_msg(Duration(nanoseconds=-1).to_msg()) == Duration(nanoseconds=-1)


@pytest.mark.parametrize(
    ("distro", "has_variance", "transition_time"),
    [
        (None, True, "stamp"),
        ("lyrical", True, "stamp"),
        ("jazzy", True, "timestamp"),
        ("humble", False, "timestamp"),
    ],
)
def test_ros_distro_selects_message_version(distro, has_variance, transition_time):
    env = {k: v for k, v in os.environ.items() if k != "ROS_DISTRO"}
    if distro:
        env["ROS_DISTRO"] = distro
    code = """
from rclpy_compat.msgs.actionlib_msgs.msg import GoalID  # removed in Lyrical
from rclpy_compat.msgs.geometry_msgs.msg import Pose2D  # removed in Lyrical
from rclpy_compat.msgs.lifecycle_msgs.msg import TransitionEvent
from rclpy_compat.msgs.sensor_msgs.msg import Range
print(hasattr(Range(), "variance"), next(iter(TransitionEvent.__annotations__)))
"""
    result = subprocess.run([sys.executable, "-c", code], env=env, capture_output=True, text=True)
    assert result.stdout.split() == [str(has_variance), transition_time], result.stderr
