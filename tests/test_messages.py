import copy
import importlib
import pickle
import pkgutil
from array import array

import numpy as np
import pytest
from helpers import message_from_text
from msg_parser import InvalidDefinition, parse_message, parse_service

from rclpy_compat import _wire, msgs
from rclpy_compat.msgs.geometry_msgs.msg import Point, Pose, Twist
from rclpy_compat.msgs.sensor_msgs.msg import Image, Imu, LaserScan, PointField
from rclpy_compat.msgs.std_msgs.msg import ByteMultiArray, Float32, Header, String
from rclpy_compat.msgs.std_srvs.srv import SetBool
from rclpy_compat.serialization import deserialize_message, serialize_message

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


def test_every_bundled_interface_works():
    classes = set()
    for info in pkgutil.walk_packages(msgs.__path__, msgs.__name__ + "."):
        module = importlib.import_module(info.name)
        for value in (getattr(module, name) for name in getattr(module, "__all__", ())):
            if hasattr(value, "__ros_type__"):
                classes.add(value)
            else:
                assert {value.Request, value.Response} <= {
                    getattr(module, f"{value.__name__}_{part}") for part in ("Request", "Response")
                }
    assert len(classes) > 200
    for cls in classes:
        assert received(cls()) == cls()
        _wire.wire_type(cls).__idl__.fill_type_data()


def test_defaults_and_constants():
    assert Pose().orientation.w == 1.0
    assert PointField.FLOAT32 == 7
    message = Defaults()
    assert (message.b, message.i, message.f, message.s) == (True, -50, 1.125, ["x", "y"])
    assert message.a == [1, 2]


def test_field_values_have_the_types_of_rclpy():
    image = received(Image(data=b"\x01\x02"))
    assert image.data == array("B", [1, 2])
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
        np.array([1, 2, 3], np.uint8),
        np.array([1, 2, 3], np.int64),
        np.arange(1, 7, dtype=np.uint8).reshape(2, 3)[0],
    ],
    ids=lambda value: type(value).__name__,
)
def test_number_sequences_accept(value):
    assert received(Image(data=value)).data == array("B", [1, 2, 3])


def test_numpy_values():
    scan = received(LaserScan(ranges=np.array([1.5, 2.5]), angle_min=np.float32(0.5)))
    assert scan.ranges == array("f", [1.5, 2.5])
    assert type(scan.angle_min) is float
    assert received(Image(height=np.uint16(3))).height == 3
    assert received(Image(data=np.array([], np.uint8))).data == array("B")
    covariance = np.eye(3).reshape(9)
    imu = received(Imu(orientation_covariance=covariance))
    assert np.array_equal(imu.orientation_covariance, covariance)


def test_error_names_the_path_to_the_field():
    message = Header()
    message.stamp.sec = 2**31
    with pytest.raises(ValueError, match="Image.header: Header.stamp: Time.sec: "):
        serialize_message(Image(header=message))


@pytest.mark.parametrize(
    ("cls", "field", "value"),
    [
        (String, "data", 1),
        (Image, "height", -1),
        (Image, "height", 2**32),
        (Image, "height", 1.0),
        (Image, "data", "abc"),
        (Image, "data", [256]),
        (Image, "data", np.array([256])),
        (Image, "data", np.zeros((2, 2), np.uint8)),
        (LaserScan, "ranges", b"abcd"),
        (Float32, "data", 1e39),
        (Float32, "data", "1"),
        (Twist, "linear", Point()),
        (SetBool.Request, "data", 1),
        (Imu, "orientation_covariance", [0.0] * 8),
        (Lists, "flags", [True] * 2),
        (Lists, "names", "abc"),
        (Lists, "names", [1]),
        (Lists, "bounded", [1] * 4),
        (Lists, "short", "abc"),
    ],
)
def test_rejects_bad_values(cls, field, value):
    message = cls(**{field: value})
    with pytest.raises(ValueError, match=f"{cls.__name__}.{field}"):
        serialize_message(message)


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
    request, response = parse_service("p/srv/S", "int32 a\n---\n")
    assert len(request.fields) == 1 and not response.fields


@pytest.mark.parametrize(
    "text",
    ["int32", "int33 x", "int32 x y", "uint8 X=256", "int32 x\nint32 x", "int32[0] x", "wstring s",
     "int32<=3 x", "std_msgs/Header h 1", "int32[] X=1", "bool b maybe"],
)
def test_parser_errors_name_the_line(text):
    with pytest.raises(InvalidDefinition, match="p/msg/M, line"):
        parse_message("p/msg/M", text)


def test_star_import_and_dir():
    import rclpy_compat.msgs.std_srvs.srv as srv

    namespace = {}
    exec("from rclpy_compat.msgs.std_srvs.srv import *", namespace)
    assert namespace["SetBool"] is SetBool
    assert "Trigger" in dir(srv)
    with pytest.raises(ImportError):
        from rclpy_compat.msgs.std_msgs.msg import Strin  # noqa: F401
