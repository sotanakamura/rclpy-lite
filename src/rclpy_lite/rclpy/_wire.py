"""What Cyclone DDS has to know about messages: their IDL type and their type hash.

The messages themselves pass through it as bytes; see :mod:`.serialization`.
"""

import hashlib
import json
import types
from functools import lru_cache
from typing import Any

import numpy as np
from cyclonedds.idl import IdlStruct
from cyclonedds.idl import types as idl
from cyclonedds.idl._support import Endianness

from .message import Field, fields, is_message


class RawSample:
    """One serialized message. The methods are what cyclonedds calls on a topic's type."""

    __idl__: Any

    def __init__(self, data: bytes) -> None:
        self.data = data

    def serialize(self, use_version_2: bool | None = None) -> bytes:
        return self.data

    @classmethod
    def deserialize(cls, data: bytes) -> "RawSample":
        return cls(data)

    deserialize_key = deserialize


@lru_cache(maxsize=None)
def wire_type(cls: Any, for_service: bool = False) -> type[RawSample]:
    """The DDS data type for messages of class ``cls``."""
    description = _idl_struct(cls, for_service).__idl__
    if for_service:
        _hide_request_id(description, _idl_struct(cls).__idl__)
    return type(cls.__name__, (RawSample,), {"__idl__": description})


def _hide_request_id(description: Any, official: Any) -> None:
    """Announce the ``official`` type, although the messages are as in ``description``.

    Cyclone DDS announces two variants of every type. It checks our messages with the "complete"
    one, so that needs the request id. It compares types with other nodes by the "minimal" one,
    and there ROS 2 leaves the request id out.
    """
    (info, mapping), (official_info, official_mapping) = (
        (d.get_type_info(), d.get_type_mapping()) for d in (description, official)
    )
    info.minimal = official_info.minimal
    mapping.identifier_object_pair_minimal = official_mapping.identifier_object_pair_minimal
    mapping.identifier_complete_minimal = []
    description._xt_bytedata = tuple(
        part.serialize(endianness=Endianness.Little, use_version_2=True)[4:]
        for part in (info, mapping)
    )


@lru_cache(maxsize=None)
def _idl_struct(cls: Any, for_service: bool = False) -> Any:
    annotations = {name: _idl_type(field) for name, field in fields(cls).items()}
    if for_service:
        annotations = {"client_": idl.uint64, "count_": idl.int64, **annotations}
    package, kind, name = cls.__ros_type__.split("/")
    return types.new_class(
        name + "_",
        (IdlStruct,),
        {"typename": f"{package}::{kind}::dds_::{name}_"},
        lambda namespace: namespace.update(__annotations__=annotations),
    )


def _idl_type(field: Field) -> Any:
    t = field.type
    if is_message(t):
        t = _idl_struct(t)
    elif issubclass(t, np.number):
        t = getattr(idl, t.__name__)
    elif t is bytes:
        t = idl.uint8  # as ROS 2 announces it; otherwise the types do not match
    elif field.string_bound:
        t = idl.bounded_str[field.string_bound]
    if field.size:
        return idl.array[t, field.size]
    if field.bound:
        return idl.sequence[t, field.bound]
    return idl.sequence[t] if field.is_array else t


# From type_description_interfaces/msg/FieldType.
_TYPE_IDS = {
    np.int8: 2, np.uint8: 3, np.int16: 4, np.uint16: 5, np.int32: 6, np.uint32: 7,
    np.int64: 8, np.uint64: 9, np.float32: 10, np.float64: 11, bool: 15, bytes: 16, str: 17,
}  # fmt: skip


@lru_cache(maxsize=None)
def type_hash_user_data(cls: Any) -> bytes:
    """The type hash (REP 2016), in the form in which ROS 2 nodes announce it."""
    nested = _nested_messages(cls)
    description = {
        "type_description": _describe(cls),
        "referenced_type_descriptions": [_describe(nested[name]) for name in sorted(nested)],
    }
    digest = hashlib.sha256(json.dumps(description).encode()).hexdigest()
    return f"typehash=RIHS01_{digest};".encode()


def _nested_messages(cls: Any) -> dict[str, Any]:
    result = {}
    for field in fields(cls).values():
        if is_message(field.type):
            result |= {field.type.__ros_type__: field.type, **_nested_messages(field.type)}
    return result


def _describe(cls: Any) -> dict[str, Any]:
    return {
        "type_name": cls.__ros_type__,
        "fields": [{"name": n, "type": _describe_type(f)} for n, f in fields(cls).items()],
    }


def _describe_type(field: Field) -> dict[str, Any]:
    type_id = 1 if is_message(field.type) else 21 if field.string_bound else _TYPE_IDS[field.type]
    if field.is_array:
        type_id += 48 if field.size else 96 if field.bound else 144
    return {
        "type_id": type_id,
        "capacity": field.size or field.bound,
        "string_capacity": field.string_bound,
        "nested_type_name": field.type.__ros_type__ if is_message(field.type) else "",
    }
