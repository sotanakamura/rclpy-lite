import io
import subprocess
import sys
import time
from pathlib import Path
from typing import Annotated

import pytest
from numpy import float64, int16, int64, uint8
from numpy.typing import NDArray
from cyclonedds.builtin import BuiltinDataReader, BuiltinTopicDcpsPublication
from cyclonedds.core import InstanceState
from cyclonedds.domain import DomainParticipant
from cyclonedds.qos import Policy
from cyclonedds.sub import DataReader
from cyclonedds.topic import Topic

from rclpy_lite import rclpy
from rclpy_lite.rclpy import _wire, logging
from rclpy_lite import Message
from rclpy_lite.rmw_dds_common.msg import ParticipantEntitiesInfo
from rclpy_lite.sensor_msgs.msg import Image, JointState
from rclpy_lite.std_msgs.msg import Empty, Header, String
from rclpy_lite.rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
    to_dds_qos,
)
from rclpy_lite.rclpy.serialization import deserialize_message
from rclpy_lite.rclpy.node import HumbleParticipantInfo, Node


class Part(Message):
    __ros_type__ = "my_msgs/msg/Part"

    id: uint8
    label: Annotated[str, "<=8"]


class Custom(Message):
    __ros_type__ = "my_msgs/msg/Custom"

    flag: bool
    big: int64
    fixed: Annotated[NDArray[float64], 3]
    bounded: Annotated[NDArray[int16], "<=4"]
    parts: list[Part]


@pytest.fixture
def log(monkeypatch):
    stream = io.StringIO()
    monkeypatch.setattr(logging.handler, "stream", stream)
    return stream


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


@pytest.mark.parametrize("peers, found", [("127.0.0.1; 127.0.0.2", True), ("", False)])
def test_static_peers(monkeypatch, peers, found):
    # Neither process can find the other by itself.
    monkeypatch.setenv(
        "CYCLONEDDS_URI",
        '<CycloneDDS><Domain><General><AllowMulticast>false</AllowMulticast><Interfaces>'
        '<NetworkInterface address="127.0.0.1"/></Interfaces></General><Discovery>'
        '<Peers AddLocalhost="false"/></Discovery></Domain></CycloneDDS>',
    )
    monkeypatch.delenv("ROS_STATIC_PEERS", raising=False)
    peer = subprocess.Popen(
        [sys.executable, str(Path(__file__).with_name("native_peer.py")), "88"]
    )
    monkeypatch.setenv("ROS_STATIC_PEERS", peers)
    received = []
    rclpy.init(domain_id=88)
    try:
        node = Node("test_node")
        node.create_subscription(String, "pong", received.append, 10)
        publisher = node.create_publisher(String, "ping", 10)
        node.create_timer(0.1, lambda: publisher.publish(String(data="hi")))
        deadline = time.monotonic() + (20 if found else 4)
        while not received and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        rclpy.shutdown()
        peer.kill()
        peer.wait()
    assert bool(received) == found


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


@pytest.mark.parametrize(
    "info_type", [ParticipantEntitiesInfo, HumbleParticipantInfo]
)
def test_nodes_are_announced(node, info_type):
    observer = DomainParticipant(87)
    topic = Topic(observer, "ros_discovery_info", _wire.wire_type(info_type))
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    humble = info_type is not ParticipantEntitiesInfo
    user_data = b"" if humble else _wire.type_hash_user_data(info_type)
    reader = DataReader(observer, topic, qos=to_dds_qos(qos, user_data))
    writers = BuiltinDataReader(observer, BuiltinTopicDcpsPublication)

    def names_and_counts():
        for sample in reader.take(1):
            info = deserialize_message(sample.data, info_type)
            return [
                (n.node_name, len(n.reader_gid_seq), n.writer_gid_seq)
                for n in info.node_entities_info_seq
            ]

    def wait_for(condition):
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            if (value := names_and_counts()) is not None and condition(value):
                return value
            rclpy.spin_once(node, timeout_sec=0.02)
        raise AssertionError("timed out")

    other = Node("other")
    other.create_subscription(String, "t", print, 10)
    publisher = other.create_publisher(String, "t", 10)
    value = wait_for(lambda v: len(v) == 2 and v[1][2])
    assert [(name, readers) for name, readers, _ in value] == [("test_node", 0), ("other", 1)]
    keys = {s.key.bytes for s in writers.take(50) if getattr(s, "topic_name", "") == "rt/t"}
    assert keys and {g.data.tobytes()[:16] for g in value[1][2]} == keys
    assert {len(g.data) for g in value[1][2]} == {24 if humble else 16}
    other.destroy_publisher(publisher)
    wait_for(lambda v: len(v) == 2 and not v[1][2])
    other.destroy_node()
    wait_for(lambda v: len(v) == 1)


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


def test_incompatible_qos_is_reported_on_both_sides(node, spin_until, log):
    node.create_publisher(String, "t", qos_profile_sensor_data)
    node.create_subscription(String, "t", print, QoSProfile(depth=1))
    warning = "Another node uses '/t' with incompatible QoS (reliability)"
    spin_until(lambda: log.getvalue().count(warning) == 2)


def test_best_effort_subscriber_hears_reliable_publisher(node, spin_until):
    received = []
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(String, "t", received.append, qos)
    node.create_publisher(String, "t", 1).publish(String(data="x"))
    spin_until(lambda: received)


def test_undecodable_message_is_logged_and_skipped(node, spin_until, log):
    received = []
    node.create_subscription(String, "t", lambda msg: received.append(msg.data), 10)
    publisher = node.create_publisher(String, "t", 10)
    not_utf8 = b"\x00\x01\x00\x00\x02\x00\x00\x00\xff\x00"
    publisher._writer.write(publisher._writer.data_type(not_utf8))
    publisher.publish(String(data="good"))
    spin_until(lambda: received)
    assert received == ["good"]
    assert "[ERROR]" in log.getvalue() and "Dropped a message on '/t'" in log.getvalue()


def test_destroy(node, spin_until):
    received = []
    publisher = node.create_publisher(String, "t", 10)
    subscription = node.create_subscription(String, "t", received.append, 10)
    node.destroy_subscription(subscription)
    publisher.publish(String())
    rclpy.spin_once(node, timeout_sec=0.2)
    assert not received
    node.destroy_publisher(publisher)
    with pytest.raises(AttributeError):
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


def test_timer_period_and_cancel(node):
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


def test_two_publishers_of_one_topic(node, spin_until):
    received = []
    node.create_subscription(String, "t", lambda msg: received.append(msg.data), 10)
    first, second = (node.create_publisher(String, "t", 10) for _ in range(2))
    node.destroy_publisher(first)
    second.publish(String(data="x"))
    spin_until(lambda: received)


def test_destroying_the_node_ends_spin(node):
    node.create_timer(0.01, node.destroy_node)
    rclpy.spin(node)
    assert rclpy.ok()


def test_init_shutdown_rules():
    with pytest.raises(RuntimeError, match="init"):
        Node("early")
    for _ in range(2):
        rclpy.init(args=[])
        with pytest.raises(RuntimeError):
            rclpy.init(args=[])
        node = Node("n")
        publisher = node.create_publisher(String, "t", 1)
        rclpy.shutdown()
        assert not rclpy.ok()
        with pytest.raises(AttributeError):
            publisher.publish(String())
        rclpy.shutdown()  # does nothing


def test_shutdown_leaves_the_domain():
    observer = DomainParticipant(87)
    reader = BuiltinDataReader(observer, BuiltinTopicDcpsPublication)

    def wait_for_topic(present):
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            alive = [
                s
                for s in reader.read(50)
                if getattr(s, "topic_name", "") == "rt/leaving"
                and s.sample_info.instance_state == InstanceState.Alive
            ]
            if bool(alive) == present:
                return True
            time.sleep(0.02)
        return False

    rclpy.init(args=[])
    node = Node("n")
    publisher = node.create_publisher(String, "leaving", 1)
    assert wait_for_topic(True)
    rclpy.shutdown()  # although we still hold the node and the publisher
    assert wait_for_topic(False), publisher


def test_rejects_wrong_types(node):
    with pytest.raises(TypeError, match="Expected String"):
        node.create_publisher(String, "t", 10).publish("text")
