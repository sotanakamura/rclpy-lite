import time

import pytest

from rclpy_compat.msgs.std_msgs.msg import String


@pytest.mark.parametrize("topic", ["robot/chatter", "/robot/chatter"])
def test_topic_names(node, topic):
    assert node.create_publisher(String, topic, 1).topic_name == "/robot/chatter"


@pytest.mark.parametrize("topic", ["", "/", "a//b", "a/", "1a", "a b", "~/a", "a-b", "x\n"])
def test_invalid_topic_names(node, topic):
    with pytest.raises(ValueError, match="invalid topic name"):
        node.create_publisher(String, topic, 1)


def test_clock(node):
    now = node.get_clock().now()
    stamp = now.to_msg()
    assert stamp.sec * 10**9 + stamp.nanosec == now.nanoseconds
    assert abs(stamp.sec - time.time()) < 2
