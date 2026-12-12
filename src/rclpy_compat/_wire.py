"""Bridge between ROS 2 messages and the Cyclone DDS runtime.

Messages are serialized by :mod:`rclpy_compat._rosidl`. Cyclone DDS is only used
as a transport for those bytes, through a small adapter class per message type.
"""

from __future__ import annotations

import types as _types
from functools import lru_cache
from typing import Any

from cyclonedds.idl import IdlStruct
from cyclonedds.idl import types as idl

from ._names import dds_type_name
from ._rosidl.field_type import FieldType
from ._rosidl.message import Message, ros_fields
from ._rosidl.type_hash import EMPTY_MESSAGE_FIELDS, type_hash

_PRIMITIVES: dict[str, Any] = {
    "bool": bool,
    "byte": idl.byte,
    "int8": idl.int8,
    "uint8": idl.uint8,
    "int16": idl.int16,
    "uint16": idl.uint16,
    "int32": idl.int32,
    "uint32": idl.uint32,
    "int64": idl.int64,
    "uint64": idl.uint64,
    "float32": idl.float32,
    "float64": idl.float64,
    "string": str,
}


@lru_cache(maxsize=None)
def _idl_struct(message_class: Any) -> type:
    """Build the Cyclone DDS type that a ROS 2 node would register."""

    def annotation(t: FieldType) -> Any:
        if t.message is not None:
            item = _idl_struct(t.message)
        elif t.string_bound is not None:
            item = idl.bounded_str[t.string_bound]
        else:
            item = _PRIMITIVES[t.base]
        if t.array_size is not None:
            return idl.array[item, t.array_size]
        if t.sequence_bound is not None:
            return idl.sequence[item, t.sequence_bound]
        return idl.sequence[item] if t.is_sequence else item

    fields = ros_fields(message_class) or EMPTY_MESSAGE_FIELDS
    annotations = {name: annotation(t) for name, t in fields.items()}
    typename = dds_type_name(message_class.__ros_type__)
    return _types.new_class(
        typename.rsplit("::", 1)[-1],
        (IdlStruct,),
        {"typename": typename},
        lambda namespace: namespace.update(__annotations__=annotations),
    )


class RawSample:
    """One sample as serialized CDR, including its 4-byte encapsulation header."""

    __idl__: Any

    def __init__(self, data: bytes) -> None:
        self.data = data

    # The three methods below are what cyclonedds calls on a topic's data type.
    def serialize(self, use_version_2: bool | None = None) -> bytes:
        return self.data

    @classmethod
    def deserialize(cls, data: bytes) -> RawSample:
        return cls(data)

    @classmethod
    def deserialize_key(cls, data: bytes) -> RawSample:
        return cls(data)


@lru_cache(maxsize=None)
def wire_type(message_class: type) -> type[RawSample]:
    """Return the DDS data type carrying serialized ``message_class`` messages."""
    struct = _idl_struct(message_class)
    return type(struct.__name__, (RawSample,), {"__idl__": struct.__idl__})


@lru_cache(maxsize=None)
def type_hash_user_data(message_class: type) -> bytes:
    """USER_DATA announcing the type hash, which Iron and later look for."""
    return f"typehash={type_hash(message_class)};".encode()


def check_msg_type(msg_type: Any) -> None:
    if not (isinstance(msg_type, type) and issubclass(msg_type, Message)):
        raise TypeError(
            f"{msg_type!r} is not a supported message type. Import messages from "
            "rclpy_compat.msgs, e.g. "
            "'from rclpy_compat.msgs.std_msgs.msg import String'"
        )
    ros_fields(msg_type)  # raises an error if the class is not declared correctly
    if "/msg/" not in msg_type.__ros_type__:
        raise TypeError(f"{msg_type.__ros_type__} is part of a service, not a message")
