import pickle
from array import array
from typing import Annotated, ClassVar

import pytest
from helpers import message_from_text

from rclpy_compat import _wire
from rclpy_compat._rosidl.message import ros_fields
from rclpy_compat.msgs import Array, FixedArray, Message, byte, int32, uint8
from rclpy_compat.msgs.geometry_msgs.msg import Pose
from rclpy_compat.msgs.std_msgs.msg import Header
from rclpy_compat.serialization import deserialize_message, serialize_message


class Part(Message):
    __ros_type__ = "decl_msgs/msg/Part"

    pose: Pose


class Motor(Message):
    """A motor."""

    __ros_type__ = "decl_msgs/msg/Motor"
    STOPPED = 0
    MAX: ClassVar[int] = 5

    header: Header = Header(frame_id="base")
    id: uint8 = 7
    on: bool = True
    ratio: float = 0.5
    label: Annotated[str, "string<=5"] = "m"
    raw: byte = b"\x01"
    limits: Annotated[FixedArray, "float32[2]"] = [1, 2]
    steps: Annotated[Array, "int32[<=3]"] = [1]
    names: list[str]
    flags: Annotated[list[bool], "bool[2]"] = [False, True]
    parts: list[Part]
    few: Annotated[list[Part], "Part[<=2]"]
    count: int32

    def describe(self) -> str:
        return f"{self.label}{self.id}"


TEXT = """
std_msgs/Header header
uint8 id
bool on
float64 ratio
string<=5 label
byte raw
float32[2] limits
int32[<=3] steps
string[] names
bool[2] flags
Part[] parts
Part[<=2] few
int32 count
"""


def test_same_as_the_msg_file():
    part = message_from_text("decl_msgs/msg/Part", "geometry_msgs/Pose pose", Pose)
    from_text = message_from_text("decl_msgs/msg/Motor", TEXT, Header, part)
    assert ros_fields(Motor) == ros_fields(from_text)
    assert _wire.type_hash_user_data(Motor) == _wire.type_hash_user_data(from_text)
    motor = Motor(names=["a"], parts=[Part(), Part()], few=[Part()], count=3)
    data = serialize_message(motor)
    assert deserialize_message(data, Motor) == motor
    assert serialize_message(deserialize_message(data, from_text)) == data


def test_behaves_like_a_message_and_a_class():
    motor = Motor()
    assert (motor.id, motor.label, motor.header.frame_id) == (7, "m", "base")
    assert (motor.limits, motor.steps) == ([1, 2], [1])
    assert (Motor.STOPPED, Motor.MAX, Motor.__doc__) == (0, 5, "A motor.")
    assert motor.describe() == "m7"
    assert pickle.loads(pickle.dumps(motor)) == motor


def test_defaults_are_not_shared():
    first, second = Motor(), Motor()
    first.header.frame_id = "changed"
    first.steps.append(2)
    first.limits[0] = 9
    first.flags[0] = True
    assert second == Motor()


def test_fields_without_default_start_empty():
    class Everything(Message):
        __ros_type__ = "decl_msgs/msg/Everything"
        text: str
        flag: bool
        raw: byte
        number: float
        header: Header
        fixed: Annotated[FixedArray, "int32[2]"]
        names: Annotated[list[str], "string[2]"]
        headers: Annotated[list[Header], "std_msgs/Header[2]"]
        steps: Annotated[Array, "int32[]"]

    message = Everything()
    assert (message.text, message.flag, message.raw, message.number) == ("", False, b"\0", 0.0)
    assert message.header == Header() and message.names == ["", ""]
    assert message.fixed.tolist() == [0, 0] and message.steps == array("i")
    assert message.headers == [Header(), Header()]
    assert message.headers[0] is not message.headers[1]


def test_misspelled_fields():
    with pytest.raises(AttributeError, match="Motor has no field 'idd'"):
        Motor(idd=1)
    with pytest.raises(AttributeError, match="Motor has no field 'idd'"):
        Motor().idd = 1


def test_classes_with_the_same_name_may_have_different_fields():
    other = message_from_text("decl_msgs/msg/Part", "int32 x")
    assert other(x=1).x == 1 and Part() != other()


@pytest.mark.parametrize(
    ("annotation", "match"),
    [
        (int, "'x': int is ambiguous"),
        (bytes, "unsupported type"),
        (dict, "unsupported type"),
        (list[list[str]], "arrays of arrays"),
        (list[uint8], r"use Annotated\[Array, 'uint8\[\]'\]"),
        (list[float], r"use Annotated\[Array, 'float64\[\]'\]"),
        (Annotated[Array, "uint8[0]"], "must not be zero"),
        (Annotated[Array, "uint9[]"], "unknown type 'uint9'"),
        (Annotated[Array, "std_msgs/Header[]"], "use the message class"),
        (Annotated[list[Header], "std_msgs/String[3]"], "does not describe a list"),
        (Annotated[list[str], "string"], "does not describe a list"),
    ],
)
def test_bad_declarations(annotation, match):
    bad = type("Bad", (Message,), {"__annotations__": {"x": annotation}, "__ros_type__": "p/msg/X"})
    with pytest.raises(ValueError, match=match):
        ros_fields(bad)


@pytest.mark.parametrize("name", ["", "Motor", "my_msgs/Motor", "my_msgs/msg/motor", "a/srv/Stop"])
def test_bad_type_names(name):
    with pytest.raises(ValueError, match="Bad.__ros_type__ must look like"):
        ros_fields(type("Bad", (Message,), {"__ros_type__": name}))


def test_type_name_declared_as_a_field():
    class Bad(Message):
        __ros_type__: str = "my_msgs/msg/Bad"

    with pytest.raises(ValueError, match="'__ros_type__': not a valid field name"):
        ros_fields(Bad)
