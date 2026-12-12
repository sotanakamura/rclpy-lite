import pickle
from typing import Annotated

import numpy as np
import pytest
from helpers import message_from_text
from numpy import float32, float64, int32, uint8
from numpy.typing import NDArray

from rclpy_compat import _wire
from rclpy_compat.message import fields
from rclpy_compat.msgs import Message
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

    header: Header = Header(frame_id="base")
    id: uint8 = 7
    on: bool = True
    ratio: float64 = 0.5
    label: Annotated[str, "<=5"] = "m"
    raw: bytes = b"\x01"
    limits: Annotated[NDArray[float32], 2] = [1, 2]
    steps: Annotated[NDArray[int32], "<=3"] = [1]
    names: list[str]
    flags: Annotated[list[bool], 2] = [False, True]
    parts: list[Part]
    few: Annotated[list[Part], "<=2"]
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
    assert list(fields(Motor)) == list(fields(from_text))
    assert _wire.type_hash_user_data(Motor) == _wire.type_hash_user_data(from_text)
    motor = Motor(names=["a"], parts=[Part(), Part()], few=[Part()], count=3)
    data = serialize_message(motor)
    assert deserialize_message(data, Motor) == motor
    assert serialize_message(deserialize_message(data, from_text)) == data


def test_behaves_like_a_message_and_a_class():
    motor = Motor()
    assert (motor.id, motor.label, motor.header.frame_id) == (7, "m", "base")
    assert (motor.limits, motor.steps) == ([1, 2], [1])
    assert (Motor.STOPPED, Motor.__doc__) == (0, "A motor.")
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
        raw: bytes
        number: float64
        header: Header
        fixed: Annotated[NDArray[int32], 2]
        names: Annotated[list[str], 2]
        headers: Annotated[list[Header], 2]
        steps: NDArray[int32]

    message = Everything()
    assert (message.text, message.flag, message.raw, message.number) == ("", False, b"\0", 0.0)
    assert message.header == Header() and message.names == ["", ""]
    assert message.fixed.tolist() == [0, 0] and np.array_equal(message.steps, [])
    assert message.headers == [Header(), Header()]
    assert message.headers[0] is not message.headers[1]


def test_type_name_comes_from_the_module(tmp_path, monkeypatch):
    (tmp_path / "my_robot_msgs").mkdir()
    (tmp_path / "my_robot_msgs" / "msg.py").write_text(
        "from rclpy_compat.msgs import Message\nclass Stop(Message):\n    now: bool\n"
    )
    monkeypatch.syspath_prepend(tmp_path)
    from my_robot_msgs.msg import Stop

    assert Stop.__ros_type__ == "my_robot_msgs/msg/Stop"

    class StopWithMethods(Stop):
        pass

    assert StopWithMethods.__ros_type__ == "my_robot_msgs/msg/Stop"
    with pytest.raises(TypeError, match='__ros_type__ = "<package>/msg/Lost"'):

        class Lost(Message):
            x: int32


def test_misspelled_fields():
    with pytest.raises(AttributeError, match="Motor has no field 'idd'"):
        Motor(idd=1)
    with pytest.raises(AttributeError, match="Motor has no field 'idd'"):
        Motor().idd = 1


def test_classes_with_the_same_name_may_have_different_fields():
    other = message_from_text("decl_msgs/msg/Part", "int32 x")
    assert other(x=1).x == 1 and Part() != other()


@pytest.mark.parametrize("annotation", [int, float, dict, list[int]])
def test_unsupported_types(annotation):
    bad = type("Bad", (Message,), {"__annotations__": {"x": annotation}, "__ros_type__": "p/msg/Bad"})
    with pytest.raises(TypeError, match="Bad.x: use int32, float64"):
        bad()
