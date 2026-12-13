import copy
import importlib
import pickle
import pkgutil
import struct
import subprocess
import sys
from array import array

import numpy as np
import pytest
from helpers import message_from_text
from msg_parser import InvalidDefinition, parse_message, parse_parts

import rclpy_lite
from rclpy_lite.control_msgs import action as control_action, msg as control_msg
from rclpy_lite.geometry_msgs.msg import Point, Pose, Twist
from rclpy_lite.sensor_msgs.msg import Image, Imu, LaserScan, PointField
from rclpy_lite.std_msgs.msg import ByteMultiArray, Float32, Header, String
from rclpy_lite.rclpy import _wire
from rclpy_lite.rclpy.serialization import deserialize_message, serialize_message

Lists = message_from_text(
    "my_msgs/msg/Lists", "bool[3] flags\nstring[] names\nint32[<=3] bounded\nstring<=2 short"
)
Defaults = message_from_text(
    "my_msgs/msg/Defaults",
    "bool b true\nint8 i -50\nfloat32 f 1.125\nint32[] a [1, 2]\nstring[2] s ['x', 'y']",
)


def received(message):
    """What a subscriber gets when ``message`` is published."""
    return deserialize_message(serialize_message(message), type(message))


def test_every_bundled_message_works():
    classes = []
    for info in pkgutil.walk_packages(rclpy_lite.__path__, "rclpy_lite."):
        if info.name.startswith("rclpy_lite.rclpy."):
            continue
        if info.name.endswith((".msg", ".srv", ".action")):
            module = importlib.import_module(info.name)
            found = [c for c in vars(module).values() if getattr(c, "__module__", "") == info.name]
            if not info.name.endswith(".msg"):
                found = [part for c in found for part in vars(c).values() if isinstance(part, type)]
            classes += found
    assert len(classes) > 600
    for cls in classes:
        assert received(cls()) == cls()
        _wire.wire_type(cls).__idl__.fill_type_data()


@pytest.mark.parametrize(
    "lines, expected",
    [
        (["IMPORT"], "variance=0.0"),
        (["rclpy_lite.ROS_DISTRO = 'humble'", "IMPORT"], "range=0.0)"),
        (["IMPORT", "rclpy_lite.ROS_DISTRO = 'humble'"], "Set rclpy_lite.ROS_DISTRO before"),
        (["rclpy_lite.ROS_DISTRO = 'humbel'", "IMPORT"], "must be humble, jazzy or lyrical"),
    ],
)
def test_distro(lines, expected):
    code = "\n".join(["import rclpy_lite", *lines, "rclpy.init()", "print(Range())"])
    imports = "from rclpy_lite import rclpy\nfrom rclpy_lite.sensor_msgs.msg import Range"
    command = [sys.executable, "-c", code.replace("IMPORT", imports)]
    result = subprocess.run(command, capture_output=True, text=True)
    assert expected in result.stdout + result.stderr


def test_message_and_action_with_the_same_name():
    goal = control_action.GripperCommand.Goal()
    assert type(goal.command) is control_msg.GripperCommand


def test_defaults_and_constants():
    assert Pose().orientation.w == 1.0
    assert PointField.FLOAT32 == 7
    message = Defaults()
    assert (message.b, message.i, message.f, message.s) == (True, -50, 1.125, ["x", "y"])
    assert message.a == [1, 2]


def test_types_of_field_values():
    image = received(Image(data=b"\x01\x02"))
    assert image.data.dtype == np.uint8 and image.data.tolist() == [1, 2]
    for imu in (Imu(), received(Imu())):
        assert isinstance(imu.orientation_covariance, np.ndarray)
        assert imu.orientation_covariance.dtype == np.float64
    assert received(ByteMultiArray(data=[b"\x01"])).data == [b"\x01"]
    assert repr(Point(x=1.0)) == "Point(x=1.0, y=0.0, z=0.0)"


@pytest.mark.parametrize(
    "value",
    [
        [1, 2, 3],
        (1, 2, 3),
        b"\x01\x02\x03",
        bytearray(b"\x01\x02\x03"),
        memoryview(b"\x01\x02\x03"),
        array("B", [1, 2, 3]),
        np.array([[1], [2], [3]], np.uint8),
        np.array([1, 2, 3], np.uint8),
        np.array([1, 2, 3], np.int64),
        np.arange(1, 7, dtype=np.uint8).reshape(2, 3)[0],
    ],
    ids=lambda value: type(value).__name__,
)
def test_number_sequences_accept(value):
    assert received(Image(data=value)).data.tolist() == [1, 2, 3]


def test_numpy_values():
    scan = received(LaserScan(ranges=np.array([1.5, 2.5]), angle_min=np.float32(0.5)))
    assert scan.ranges.tolist() == [1.5, 2.5]
    assert type(scan.angle_min) is float
    assert received(Image(height=np.uint16(3))).height == 3
    assert received(Image(data=np.array([], np.uint8))).data.size == 0
    covariance = np.eye(3).reshape(9)
    imu = received(Imu(orientation_covariance=covariance))
    assert np.array_equal(imu.orientation_covariance, covariance)


def test_error_names_the_path_to_the_field():
    message = Header()
    message.stamp.sec = 2**31
    with pytest.raises(struct.error) as error:
        serialize_message(Image(header=message))
    assert error.value.__notes__ == ["in Time.sec", "in Header.stamp", "in Image.header"]


@pytest.mark.parametrize(
    ("cls", "field", "value"),
    [
        (String, "data", 1),
        (Image, "height", -1),
        (Image, "height", 2**32),
        (Image, "height", 1.0),
        (Image, "data", "abc"),
        (Image, "data", [256]),
        (Float32, "data", 1e39),
        (Float32, "data", "1"),
        (Twist, "linear", Header()),
        (Imu, "orientation_covariance", [0.0] * 8),
        (Lists, "flags", [True] * 2),
        (Lists, "names", [1]),
    ],
)
def test_rejects_bad_values(cls, field, value):
    with pytest.raises(Exception) as error:
        serialize_message(cls(**{field: value}))
    assert error.value.__notes__[-1] == f"in {cls.__name__}.{field}"


def test_rejects_unknown_fields():
    with pytest.raises(AttributeError, match="'dta'"):
        String(dta="x")
    with pytest.raises(AttributeError):
        String().dta = "x"


def test_instances_do_not_share_defaults():
    first, second = Defaults(), Defaults()
    first.a.append(3)
    first.s[0] = "z"
    assert second.a == [1, 2]
    assert second.s == ["x", "y"]


def test_copy_pickle_and_equality():
    message = Imu(header=Header(frame_id="imu"))
    for clone in (copy.deepcopy(message), pickle.loads(pickle.dumps(message))):
        assert clone == message
        clone.header.frame_id = "other"
        assert clone != message
    assert String() != "x"


def test_not_cdr():
    for data in (b"", b"\x00\x01", b"\x00\x07\x00\x00\x00\x00\x00\x00", b"\x00\x03\x00\x00"):
        with pytest.raises(ValueError):
            deserialize_message(data, String)


def test_parser():
    spec = parse_message(
        "p/msg/M",
        "# comment\n\nuint8 A=1\nstring S='a b'  # why\nfloat32\tx 1.5 # default\n"
        "bool[2] f [true, false]\nstring<=5[<=3] names\nchar c\nstd_msgs/Header header\nM2 other\r\n",
    )
    assert spec.constants == (("A", 1), ("S", "a b"))
    assert [f.name for f in spec.fields] == ["x", "f", "names", "c", "header", "other"]
    x, f, names, c, header, other = spec.fields
    assert (x.default, f.default, f.type.array_size) == (1.5, [True, False], 2)
    assert (names.type.string_bound, names.type.sequence_bound) == (5, 3)
    assert (c.type.base, header.type.base) == ("uint8", "std_msgs/msg/Header")
    assert other.type.base == "p/msg/M2"
    request, response = parse_parts("p/srv/S", "int32 a\n---\nM2 m\r\n")
    assert (request.type_name, len(request.fields)) == ("p/srv/S_Request", 1)
    assert response.fields[0].type.base == "p/msg/M2"
    with pytest.raises(InvalidDefinition, match="p/action/A: expected 3 parts, got 2"):
        parse_parts("p/action/A", "---")


@pytest.mark.parametrize(
    "text",
    ["int32", "int33 x", "int32 x y", "uint8 X=256", "int32 x\nint32 x", "int32[0] x", "wstring s",
     "int32<=3 x", "std_msgs/Header h 1", "int32[] X=1", "bool b maybe"],
)
def test_parser_errors_name_the_line(text):
    with pytest.raises(InvalidDefinition, match="p/msg/M, line"):
        parse_message("p/msg/M", text)
