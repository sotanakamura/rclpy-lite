import time

import pytest
from cyclonedds.domain import DomainParticipant
from cyclonedds.pub import DataWriter
from cyclonedds.sub import DataReader
from cyclonedds.topic import Topic
from helpers import message_from_text

from rclpy_lite import Message, rclpy
from rclpy_lite.example_interfaces.srv import AddTwoInts
from rclpy_lite.rclpy import _wire
from rclpy_lite.rclpy.qos import QoSProfile, to_dds_qos
from rclpy_lite.rcl_interfaces.msg import (
    FloatingPointRange,
    ParameterDescriptor,
    ParameterType,
    SetParametersResult,
)
from rclpy_lite.rcl_interfaces.srv import (
    DescribeParameters,
    GetParameters,
    GetParameterTypes,
    ListParameters,
    SetParameters,
    SetParametersAtomically,
)
from rclpy_lite.rclpy.parameter import Parameter
from rclpy_lite.std_srvs.srv import Empty, Trigger


@pytest.fixture
def call(node):
    """Call a service once and return the response."""

    def call(srv_type, name, **fields):
        client = node.create_client(srv_type, name)
        assert client.wait_for_service(timeout_sec=10)
        future = client.call_async(srv_type.Request(**fields))
        rclpy.spin_until_future_complete(node, future, timeout_sec=10)
        node.destroy_client(client)
        return future.result()

    return call


def add(request, response):
    response.sum = request.a + request.b
    return response


def test_call(node, call):
    node.create_service(AddTwoInts, "add", add)
    assert call(AddTwoInts, "/add", a=2, b=3).sum == 5


def test_empty_and_variable_size(node, call):
    node.create_service(Empty, "empty", lambda request, response: response)
    assert call(Empty, "empty") == Empty.Response()
    node.create_service(Trigger, "trigger", lambda *_: Trigger.Response(message="こんにちは"))
    assert call(Trigger, "trigger").message == "こんにちは"


def test_own_service(node, call):
    class Greet:
        class Request(Message):
            __ros_type__ = "my_msgs/srv/Greet_Request"
            names: list[str]

        class Response(Message):
            __ros_type__ = "my_msgs/srv/Greet_Response"
            text: str

    node.create_service(
        Greet, "greet", lambda request, _: Greet.Response(text=" ".join(request.names))
    )
    assert call(Greet, "greet", names=["a", "bc"]).text == "a bc"


def test_type_name_comes_from_the_module():
    assert AddTwoInts.Request.__ros_type__ == "example_interfaces/srv/AddTwoInts_Request"


def test_each_client_gets_its_own_responses(node, spin_until):
    node.create_service(AddTwoInts, "add", add)
    clients = [node.create_client(AddTwoInts, "add") for _ in range(2)]
    assert all(client.wait_for_service(timeout_sec=10) for client in clients)
    futures = [
        (a, b, clients[b].call_async(AddTwoInts.Request(a=a, b=b)))
        for a in range(0, 100, 10)
        for b in range(2)
    ]
    spin_until(lambda: all(future.done() for *_, future in futures))
    assert all(future.result().sum == a + b for a, b, future in futures)


def test_call_within_a_callback(node, call):
    node.create_service(AddTwoInts, "inner", add)
    inner = node.create_client(AddTwoInts, "inner")

    def outer(request, response):
        future = inner.call_async(request)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10)
        return future.result()

    node.create_service(AddTwoInts, "outer", outer)
    assert inner.wait_for_service(timeout_sec=10)
    assert call(AddTwoInts, "outer", a=1, b=2).sum == 3


def test_no_service(node):
    client = node.create_client(AddTwoInts, "nobody")
    assert not client.wait_for_service(timeout_sec=0.1)
    future = client.call_async(AddTwoInts.Request())
    start = time.monotonic()
    rclpy.spin_until_future_complete(node, future, timeout_sec=0.3)
    assert 0.25 < time.monotonic() - start < 1.0
    assert not future.done() and future.result() is None


def test_destroyed_service_is_gone(node, spin_until):
    service = node.create_service(AddTwoInts, "add", add)
    client = node.create_client(AddTwoInts, "add")
    assert client.wait_for_service(timeout_sec=10)
    node.destroy_service(service)
    spin_until(lambda: not client.service_is_ready())


def other_dds(entity, participant, topic, cls):
    """An endpoint of a ROS 2 node with Fast DDS: the same type, and no id in the user data."""
    topic = Topic(participant, topic, _wire.wire_type(cls))
    return entity(participant, topic, qos=to_dds_qos(QoSProfile(), _wire.type_hash_user_data(cls)))


def test_refuses_to_call_a_service_of_another_dds(node, spin_until):
    """It would misread the request."""
    client = node.create_client(AddTwoInts, "add")
    reader = other_dds(DataReader, DomainParticipant(87), "rq/addRequest", AddTwoInts.Request)
    spin_until(reader.get_matched_publications)
    with pytest.raises(RuntimeError, match="RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"):
        client.wait_for_service(timeout_sec=10)
    with pytest.raises(RuntimeError, match="RMW_IMPLEMENTATION=rmw_cyclonedds_cpp"):
        client.call_async(AddTwoInts.Request())
    assert not reader.take(1)


def test_ignores_requests_from_another_dds(node, spin_until, log):
    called = []
    node.create_service(AddTwoInts, "add", lambda *args: called.append(args))
    writer = other_dds(DataWriter, DomainParticipant(87), "rq/addRequest", AddTwoInts.Request)
    spin_until(lambda: "Cannot serve a client of '/add'" in log.getvalue())
    assert "RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" in log.getvalue()
    writer.write(writer.data_type(b"\x00\x01\x00\x00" + bytes(32)))
    writer.write(writer.data_type(b"\x00\x01\x00\x00" + bytes(16)))
    spin_until(lambda: "Dropped a" in log.getvalue())
    assert not called


def test_announces_the_official_type():
    """Lyrical compares it with its own, which does not include the request id."""
    for cls in (AddTwoInts.Request, Trigger.Response, ListParameters.Response):
        official, ours = (_wire.wire_type(cls, s).__idl__.get_type_info() for s in (False, True))
        assert ours.minimal == official.minimal
        assert ours.complete != official.complete


def test_bytes_are_announced_as_uint8():
    """Lyrical does so, and refuses types that differ."""
    byte, uint8 = (
        message_from_text("my_msgs/msg/Same", f"{name}[] data") for name in ("byte", "uint8")
    )
    infos = [_wire.wire_type(cls).__idl__.get_type_info() for cls in (byte, uint8)]
    assert infos[0].minimal == infos[1].minimal


# Parameters


def value(type_name, value):
    kind = getattr(ParameterType, f"PARAMETER_{type_name}")
    return Parameter("x", Parameter.Type(kind), value).get_parameter_value()


@pytest.mark.parametrize(
    ("python", "type_name"),
    [
        (True, "BOOL"), (3, "INTEGER"), (1.5, "DOUBLE"), ("a", "STRING"),
        ([b"\x01"], "BYTE_ARRAY"), ([True, False], "BOOL_ARRAY"), ([1, 2], "INTEGER_ARRAY"),
        ([1.5], "DOUBLE_ARRAY"), (["a", "b"], "STRING_ARRAY"),
    ],
)  # fmt: skip
def test_parameter_types(node, call, python, type_name):
    node.declare_parameter("x", python)
    assert node.get_parameter("x").value == python
    assert call(GetParameters, "test_node/get_parameters", names=["x"]).values == [
        value(type_name, python)
    ]
    message = Parameter("x", value=python).to_parameter_msg()
    assert call(SetParameters, "test_node/set_parameters", parameters=[message]).results == [
        SetParametersResult(successful=True)
    ]
    assert node.get_parameter("x").value == python
    assert type(node.get_parameter("x").value) is type(python)


def test_unsupported_parameter_values(node):
    for bad in ([1, "a"], {}, 1j):
        with pytest.raises(TypeError, match="a parameter is"):
            node.declare_parameter("x", bad)
    assert not node.has_parameter("x")


def test_declare_rules(node):
    node.declare_parameter("x", 1)
    with pytest.raises(ValueError, match="already declared"):
        node.declare_parameter("x", 1)
    with pytest.raises(KeyError):
        node.get_parameter("y")


def test_refused_parameters(node):
    node.declare_parameter("i", 1)
    node.declare_parameter("fixed", 1, ParameterDescriptor(read_only=True))
    node.declare_parameter("any", 1, ParameterDescriptor(dynamic_typing=True))
    limits = FloatingPointRange(from_value=0.0, to_value=1.0)
    node.declare_parameter("ratio", 0.5, ParameterDescriptor(floating_point_range=[limits]))

    def set_(name, value):
        return node.set_parameters([Parameter(name, value=value)])[0]

    assert set_("i", 2).successful and node.get_parameter("i").value == 2
    assert set_("any", "text").successful
    assert set_("ratio", 1.0).successful
    assert set_("i", 2.5).reason == "i must be INTEGER, not DOUBLE"
    assert set_("new", 1).reason == "new is not declared"
    assert set_("fixed", 2).reason == "fixed is read-only"
    assert set_("ratio", 1.5).reason == "ratio must be from 0.0 to 1.0"
    assert node.get_parameter("ratio").value == 1.0


def test_set_callback_and_atomic_set(node, call):
    node.declare_parameter("a", 1)
    node.declare_parameter("b", 1)

    def check(parameters):
        return SetParametersResult(successful=all(p.value > 0 for p in parameters), reason="sign")

    node.add_on_set_parameters_callback(check)
    parameters = [Parameter(n, value=v).to_parameter_msg() for n, v in (("a", 2), ("b", -2))]
    results = call(SetParameters, "test_node/set_parameters", parameters=parameters).results
    assert [result.successful for result in results] == [True, False]
    assert (node.get_parameter("a").value, node.get_parameter("b").value) == (2, 1)
    parameters[0].value.integer_value = 3
    name = "test_node/set_parameters_atomically"
    assert not call(SetParametersAtomically, name, parameters=parameters).result.successful
    assert node.get_parameter("a").value == 2


def test_parameter_queries(node, call):
    node.declare_parameter("speed", 1.5, ParameterDescriptor(description="in m/s"))
    node.declare_parameter("pid.p", 1)
    node.declare_parameter("pid.i", 2)
    result = call(ListParameters, "test_node/list_parameters").result
    assert (result.names, result.prefixes) == (["speed", "pid.p", "pid.i"], ["pid"])
    result = call(ListParameters, "test_node/list_parameters", prefixes=["pid"]).result
    assert result.names == ["pid.p", "pid.i"]
    names = ["speed", "missing"]
    found = call(DescribeParameters, "test_node/describe_parameters", names=names).descriptors
    assert (found[0].name, found[0].type, found[0].description) == ("speed", 3, "in m/s")
    assert (found[1].name, found[1].type) == ("missing", 0)
    types = call(GetParameterTypes, "test_node/get_parameter_types", names=names).types
    assert types.tolist() == [3, 0]
    assert call(GetParameters, "test_node/get_parameters", names=["missing"]).values[0].type == 0
