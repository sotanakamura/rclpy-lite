"""RIHS01 type hashes (REP 2016): SHA-256 over a canonical JSON type description."""

from __future__ import annotations

import hashlib
import json
from typing import Any

from .field_type import FieldType
from .message import ros_fields

# The member that IDL requires and rosidl adds to messages without fields.
EMPTY_MESSAGE_FIELDS = {"structure_needs_at_least_one_member": FieldType("uint8")}

# From type_description_interfaces/msg/FieldType.
_NESTED = 1
_BOUNDED_STRING = 21
_TYPE_IDS = {
    "int8": 2,
    "uint8": 3,
    "int16": 4,
    "uint16": 5,
    "int32": 6,
    "uint32": 7,
    "int64": 8,
    "uint64": 9,
    "float32": 10,
    "float64": 11,
    "bool": 15,
    "byte": 16,
    "string": 17,
}
_ARRAY = 48
_BOUNDED_SEQUENCE = 96
_UNBOUNDED_SEQUENCE = 144


def _describe_field(name: str, t: FieldType) -> dict[str, Any]:
    if t.is_nested:
        type_id = _NESTED
    elif t.string_bound is not None:
        type_id = _BOUNDED_STRING
    else:
        type_id = _TYPE_IDS[t.base]
    if t.array_size is not None:
        type_id += _ARRAY
    elif t.sequence_bound is not None:
        type_id += _BOUNDED_SEQUENCE
    elif t.is_sequence:
        type_id += _UNBOUNDED_SEQUENCE
    # The hash covers the text of this JSON, so the order of the keys matters.
    return {
        "name": name,
        "type": {
            "type_id": type_id,
            "capacity": t.array_size or t.sequence_bound or 0,
            "string_capacity": t.string_bound or 0,
            "nested_type_name": t.base if t.is_nested else "",
        },
    }


def _describe(cls: Any) -> dict[str, Any]:
    fields = ros_fields(cls) or EMPTY_MESSAGE_FIELDS
    return {
        "type_name": cls.__ros_type__,
        "fields": [_describe_field(name, t) for name, t in fields.items()],
    }


def _nested_messages(cls: Any) -> dict[str, Any]:
    """The messages nested in ``cls``, at any depth, by type name."""
    result = {}
    for t in ros_fields(cls).values():
        if t.message is not None:
            result |= {t.base: t.message, **_nested_messages(t.message)}
    return result


def type_hash(cls: Any) -> str:
    nested = _nested_messages(cls)
    description = {
        "type_description": _describe(cls),
        "referenced_type_descriptions": [_describe(nested[name]) for name in sorted(nested)],
    }
    text = json.dumps(description, separators=(", ", ": "))
    return "RIHS01_" + hashlib.sha256(text.encode()).hexdigest()
