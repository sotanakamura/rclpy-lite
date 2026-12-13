"""Compare every message with ros2_pyterfaces, an independent implementation.

ros2_pyterfaces is itself tested against real ROS 2 messages.
"""

import importlib
import pkgutil
import random

import numpy as np
import pytest
import ros2_pyterfaces
from cyclonedds.idl._support import Endianness as NativeEndianness
from cyclonedds_idl import Endianness
from helpers import message_from_text
from msg_parser import INTEGERS
from update_interfaces import PACKAGES as PACKAGES_BY_REPOSITORY

import rclpy_lite

# Has to happen before any of its messages are imported.
ros2_pyterfaces.DISTRO = ros2_pyterfaces.Distro(rclpy_lite.ROS_DISTRO)

import ros2_pyterfaces.cyclone  # noqa: E402

from rclpy_lite.rclpy import _wire  # noqa: E402
from rclpy_lite.rclpy.message import fields, is_message  # noqa: E402
from rclpy_lite.rclpy.serialization import deserialize_message, serialize_message  # noqa: E402


PACKAGES = {name for names in PACKAGES_BY_REPOSITORY.values() for name in names}


def _reference_classes():
    classes = {}
    package = ros2_pyterfaces.cyclone
    for info in pkgutil.walk_packages(package.__path__, package.__name__ + "."):
        if not info.name.endswith((".msg", ".srv")):
            continue
        for attribute, value in vars(importlib.import_module(info.name)).items():
            name = getattr(value, "__idl_typename__", "")
            # Attributes with "_" are the variants for individual distributions.
            if attribute.startswith("_") or name.endswith("_Event") or name.count("/") != 2:
                continue
            is_part = "/msg/" in name or name.endswith(("_Request", "_Response"))
            if is_part and hasattr(value, "serialize") and name.split("/")[0] in PACKAGES:
                classes[name] = value
    return classes


REFERENCE = _reference_classes()


def our_class(type_name):
    package, kind, name = type_name.split("/")
    cls = importlib.import_module(f"rclpy_lite.{package}.{kind}")
    for part in name.split("_"):  # SetBool_Request is SetBool.Request
        cls = getattr(cls, part)
    return cls


EMPTY = "structure_needs_at_least_one_member"  # always 0


def random_scalar(rng, field):
    t = field.type
    if is_message(t):
        return random_message(rng, t)
    if t is bool:
        return rng.random() < 0.5
    if t is bytes:
        return bytes([rng.randrange(256)])
    if t is str:
        length = rng.randrange(min(field.string_bound or 8, 8) + 1)
        return "".join(rng.choice("abcXYZ 019") for _ in range(length))
    if issubclass(t, np.floating):
        return float(t(rng.uniform(-1e6, 1e6)))
    low, high = INTEGERS[t.__name__]
    return rng.choice([low, high, rng.randint(low, high)])


def random_message(rng, cls):
    message = cls()
    for name, field in fields(cls).items():
        if name == EMPTY:
            continue
        if field.is_array:
            count = field.size or rng.randrange(min(field.bound or 4, 4) + 1)
            value = [random_scalar(rng, field) for _ in range(count)]
        else:
            value = random_scalar(rng, field)
        setattr(message, name, value)
    return message


def to_reference(message):
    def convert(value):
        if hasattr(value, "__ros_type__"):
            return to_reference(value)
        if isinstance(value, bytes):
            return value[0]
        if isinstance(value, (str, int, float)):
            return value
        return [convert(item) for item in (value.tolist() if hasattr(value, "tolist") else value)]

    values = {name: convert(value) for name, value in vars(message).items() if name != EMPTY}
    return REFERENCE[message.__ros_type__](**values)


SCALARS = [*INTEGERS, "float32", "float64", "bool", "byte", "char", "string", "string<=5"]
SHAPES = ["", "[]", "[3]", "[<=3]"]


def test_every_kind_of_field_matches_cyclonedds():
    """Same comparison, for field types that no bundled message uses."""
    inner = "\n".join(f"{t} f{i}" for i, t in enumerate(SCALARS))
    inner = message_from_text("kinds_msgs/msg/Inner", inner)
    nothing = message_from_text("kinds_msgs/msg/Nothing", "")
    types = [t + shape for shape in SHAPES for t in (*SCALARS, "Inner", "Nothing")]
    rng = random.Random(0)

    def to_native(value):
        if hasattr(value, "__ros_type__"):
            native = object.__new__(_wire._idl_struct(type(value)))
            for name in fields(type(value)):
                setattr(native, name, to_native(getattr(value, name)))
            return native
        if isinstance(value, bytes):
            return value[0]
        if isinstance(value, (str, int, float)):
            return value
        return [to_native(item) for item in (value.tolist() if hasattr(value, "tolist") else value)]

    for round_number in range(20):
        rng.shuffle(types)  # so that each type follows many different alignments
        definition = "\n".join(f"{t} f{i}" for i, t in enumerate(types))
        cls = message_from_text(f"kinds_msgs/msg/All{round_number}", definition, inner, nothing)
        message = random_message(rng, cls)
        native = to_native(message)
        little, big = (
            bytes(native.serialize(endianness=e, use_version_2=False))
            for e in (NativeEndianness.Little, NativeEndianness.Big)
        )
        assert serialize_message(message) == little
        assert deserialize_message(little, cls) == message
        assert deserialize_message(big, cls) == message


def test_reference_is_complete():
    assert len(REFERENCE) > 130
    assert "std_srvs/srv/SetBool_Request" in REFERENCE


@pytest.mark.parametrize("type_name", sorted(REFERENCE))
def test_matches_reference(type_name):
    cls = our_class(type_name)
    reference = REFERENCE[type_name]
    assert _wire.type_hash_user_data(cls).decode() == f"typehash={reference.hash_rihs01()};"
    rng = random.Random(type_name)
    for _ in range(10):
        message = random_message(rng, cls)
        data = serialize_message(message)
        expected = to_reference(message)
        assert data == expected.serialize(use_version_2=False)
        assert deserialize_message(data, cls) == message
        big_endian = expected.serialize(endianness=Endianness.Big, use_version_2=False)
        assert deserialize_message(bytes(big_endian), cls) == message
    for length in range(len(data)):
        with pytest.raises(ValueError):
            deserialize_message(data[:length], cls)
