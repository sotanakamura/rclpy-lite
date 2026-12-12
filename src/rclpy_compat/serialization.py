"""Conversion between messages and their serialized form (CDR)."""

from __future__ import annotations

from typing import Any, TypeVar

from ._rosidl import cdr

_M = TypeVar("_M")


def serialize_message(message: Any) -> bytes:
    return cdr.serialize(message)


def deserialize_message(serialized_message: bytes, message_type: type[_M]) -> _M:
    return cdr.deserialize(serialized_message, message_type)
