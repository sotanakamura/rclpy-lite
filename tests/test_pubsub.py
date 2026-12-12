import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Annotated

import pytest
from cyclonedds.builtin import BuiltinDataReader, BuiltinTopicDcpsPublication
from cyclonedds.domain import DomainParticipant
from cyclonedds.qos import Policy

import rclpy_compat as rclpy
from rclpy_compat.exceptions import InvalidHandle, NotInitializedException
from rclpy_compat.executors import ExternalShutdownException
from rclpy_compat.msgs import Array, FixedArray, Message, int64, uint8
from rclpy_compat.msgs.sensor_msgs.msg import Image, JointState
from rclpy_compat.msgs.std_msgs.msg import Empty, Header, String
from rclpy_compat.msgs.std_srvs.srv import SetBool
from rclpy_compat.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from rclpy_compat.serialization import deserialize_message, serialize_message


class Part(Message):
    __ros_type__ = "my_msgs/msg/Part"

    id: uint8
    label: Annotated[str, "string<=8"]


class Custom(Message):
    __ros_type__ = "my_msgs/msg/Custom"

    flag: bool
    big: int64
    fixed: Annotated[FixedArray, "float64[3]"]
    bounded: Annotated[Array, "int16[<=4]"]
    parts: list[Part]


@pytest.mark.parametrize(
    "msg",
    [
        String(data="こんにちは"),
        Empty(),
        JointState(header=Header(frame_id="base"), name=["a", "b"], position=[1.0, 2.0]),
        Image(height=1, width=3, encoding="mono8", step=3, data=[1, 2, 3]),
        Custom(
            flag=True,
            big=-(2**40),
            fixed=[1.0, 2.0, 3.0],
            bounded=[-1, 2],
            parts=[Part(id=1, label="x"), Part(id=2, label="yz")],
        ),
    ],
    ids=lambda msg: type(msg).__name__,
)
def test_round_trip(node, spin_until, msg):
    received = []
    node.create_subscription(type(msg), "topic", received.append, 10)
    publisher = node.create_publisher(type(msg), "topic", 10)
    publisher.publish(msg)
    spin_until(lambda: received)
    assert type(received[0]) is type(msg)
    assert received[0] == msg


def test_exchange_with_native_cyclonedds_process(node, spin_until):
    received = []
    node.create_subscription(String, "pong", lambda msg: received.append(msg.data), 10)
    publisher = node.create_publisher(String, "ping", 10)
    peer = subprocess.Popen(
        [sys.executable, str(Path(__file__).with_name("native_peer.py")), "87"]
    )
    try:
        node.create_timer(0.1, lambda: publisher.publish(String(data="hi")))
        spin_until(lambda: received, timeout=20)
    finally:
        peer.kill()
        peer.wait()
    assert received[0] == "echo hi"


def test_endpoint_is_announced_the_ros_way(node):
    observer = DomainParticipant(87)
    reader = BuiltinDataReader(observer, BuiltinTopicDcpsPublication)
    publisher = node.create_publisher(String, "/ns/chatter", 10)
    assert publisher.topic_name == "/ns/chatter"
    found = []
    deadline = time.monotonic() + 10
    while not found and time.monotonic() < deadline:
        found = [s for s in reader.take(50) if getattr(s, "topic_name", "") == "rt/ns/chatter"]
        time.sleep(0.02)
    assert found[0].type_name == "std_msgs::msg::dds_::String_"
    # The hash `ros2 topic info -v` prints for std_msgs/msg/String.
    assert found[0].qos[Policy.Userdata].data == (
        b"typehash=RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18;"
    )


def test_every_queued_message_is_delivered_in_order(node, spin_until):
    received = []
    node.create_subscription(String, "t", lambda msg: received.append(msg.data), 50)
    publisher = node.create_publisher(String, "t", 50)
    for i in range(50):
        publisher.publish(String(data=str(i)))
    spin_until(lambda: len(received) == 50)
    assert received == [str(i) for i in range(50)]


def test_transient_local_reaches_late_subscriber(node, spin_until):
    qos = QoSProfile(depth=3, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(String, "t", qos)
    for i in range(5):
        publisher.publish(String(data=str(i)))
    received = []
    node.create_subscription(String, "t", lambda msg: received.append(msg.data), qos)
    spin_until(lambda: len(received) >= 3)
    assert received == ["2", "3", "4"]


def test_incompatible_qos_is_reported_on_both_sides(node, spin_until, capsys):
    node.create_publisher(String, "t", qos_profile_sensor_data)
    node.create_subscription(String, "t", print, QoSProfile(depth=1))
    output = []

    def both_reported():
        output.append(capsys.readouterr().err)
        text = "".join(output)
        return "New publisher discovered" in text and "New subscription discovered" in text

    spin_until(both_reported)
    assert "Last incompatible policy: RELIABILITY" in "".join(output)


def test_best_effort_subscriber_hears_reliable_publisher(node, spin_until):
    received = []
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(String, "t", received.append, qos)
    node.create_publisher(String, "t", 1).publish(String(data="x"))
    spin_until(lambda: received)


def test_raw_bytes_in_and_out(node, spin_until):
    received = []
    node.create_subscription(String, "t", received.append, 10, raw=True)
    data = serialize_message(String(data="raw"))
    node.create_publisher(String, "t", 10).publish(data)
    spin_until(lambda: received)
    assert deserialize_message(received[0], String) == String(data="raw")


def test_undecodable_message_is_logged_and_skipped(node, spin_until, capsys):
    received = []
    node.create_subscription(String, "t", lambda msg: received.append(msg.data), 10)
    publisher = node.create_publisher(String, "t", 10)
    publisher.publish(b"\x00\x01\x00\x00\x02\x00\x00\x00\xff\x00")  # not valid UTF-8
    publisher.publish(String(data="good"))
    spin_until(lambda: received)
    assert received == ["good"]
    assert "Dropped a message on '/t'" in capsys.readouterr().err


def test_matched_counts_and_destroy(node, spin_until):
    publisher = node.create_publisher(String, "t", 10)
    subscription = node.create_subscription(String, "t", print, 10)
    spin_until(lambda: publisher.get_subscription_count() == 1)
    assert subscription.get_publisher_count() == 1
    assert node.destroy_subscription(subscription)
    spin_until(lambda: publisher.get_subscription_count() == 0)
    assert node.destroy_publisher(publisher)
    with pytest.raises(InvalidHandle):
        publisher.publish(String())


def test_callback_may_destroy_its_own_subscription(node, spin_until):
    received = []

    def on_message(msg):
        received.append(msg)
        node.destroy_subscription(subscription)

    subscription = node.create_subscription(String, "t", on_message, 10)
    publisher = node.create_publisher(String, "t", 10)
    for _ in range(3):
        publisher.publish(String())
    spin_until(lambda: received)
    rclpy.spin_once(node, timeout_sec=0.2)
    assert len(received) == 1


def test_timer_period_cancel_and_reset(node):
    calls = []
    timer = node.create_timer(0.05, lambda: calls.append(time.monotonic()))
    end = time.monotonic() + 1.0
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.01)
    assert 15 <= len(calls) <= 20
    timer.cancel()
    calls.clear()
    rclpy.spin_once(node, timeout_sec=0.15)
    assert not calls
    timer.reset()
    rclpy.spin_once(node, timeout_sec=1.0)
    assert len(calls) == 1


def test_fast_timer_does_not_starve_subscription(node, spin_until):
    received = []
    node.create_timer(0.0, lambda: None)
    node.create_subscription(String, "t", received.append, 10)
    node.create_publisher(String, "t", 10).publish(String())
    spin_until(lambda: received)


def test_spin_once_timeout(node):
    start = time.monotonic()
    rclpy.spin_once(node, timeout_sec=0.3)
    assert 0.25 < time.monotonic() - start < 1.0


def test_shutdown_from_callback_ends_spin(node):
    node.create_timer(0.01, rclpy.shutdown)
    rclpy.spin(node)
    assert not rclpy.ok()


def test_shutdown_from_other_thread_interrupts_spin(node):
    node.create_subscription(String, "t", print, 10)
    threading.Timer(0.3, rclpy.shutdown).start()
    start = time.monotonic()
    with pytest.raises(ExternalShutdownException):
        rclpy.spin(node)
    assert time.monotonic() - start < 2


def test_init_shutdown_rules():
    with pytest.raises(NotInitializedException):
        rclpy.create_node("early")
    for _ in range(2):  # the context can be reused
        rclpy.init(args=[])
        with pytest.raises(RuntimeError):
            rclpy.init(args=[])
        node = rclpy.create_node("n")
        publisher = node.create_publisher(String, "t", 1)
        rclpy.shutdown()
        with pytest.raises(InvalidHandle):
            publisher.publish(String())
        with pytest.raises(RuntimeError):
            rclpy.shutdown()
        rclpy.try_shutdown()


def test_rejects_wrong_types(node):
    with pytest.raises(TypeError, match="rclpy_compat.msgs"):
        node.create_publisher(str, "t", 10)
    with pytest.raises(TypeError, match="part of a service"):
        node.create_publisher(SetBool.Request, "t", 10)
    with pytest.raises(TypeError):
        node.create_publisher(String, "t", "10")
    with pytest.raises(TypeError, match="Expected String"):
        node.create_publisher(String, "t", 10).publish("text")
