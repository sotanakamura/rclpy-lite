"""CDR (XCDR version 1) serialization, as used by ROS 2 on the wire.

The data starts with a 4-byte header that tells the byte order. After it, every
value is aligned to its own size, counted from the end of the header.
"""

from __future__ import annotations

import struct
import sys
from array import array
from typing import Any

import numpy as np

from .field_type import FieldType
from .message import NUMBER_CODES, ros_fields

_HEADER_SIZE = 4
_CODES = {**NUMBER_CODES, "bool": "?", "byte": "c"}
_SIZES = {code: struct.calcsize("<" + code) for code in _CODES.values()}


def serialize(message: Any) -> bytes:
    writer = _Writer()
    writer.message(message)
    return bytes(writer.data)


def deserialize(data: bytes, cls: type) -> Any:
    if len(data) < _HEADER_SIZE or data[0] != 0 or data[1] > 1:
        raise ValueError(f"not plain CDR: header {bytes(data[:_HEADER_SIZE]).hex()!r}")
    return _Reader(data).message(cls)


class _Writer:
    def __init__(self) -> None:
        self.data = bytearray((0, sys.byteorder == "little", 0, 0))

    def align(self, size: int) -> None:
        self.data += bytes(-(len(self.data) - _HEADER_SIZE) % size)

    def scalar(self, code: str, value: Any) -> None:
        self.align(_SIZES[code])
        self.data += struct.pack("=" + code, value)  # "=" also makes it check the range

    def message(self, message: Any) -> None:
        fields = ros_fields(type(message))
        if not fields:
            self.scalar("B", 0)  # ROS 2 gives empty messages a dummy member
        for name, t in fields.items():
            value = getattr(message, name)
            try:
                if t.is_array:
                    self.array(t, value)
                else:
                    self.value(t, value)
            except (TypeError, ValueError, OverflowError, struct.error) as error:
                raise ValueError(f"{type(message).__name__}.{name}: {error}") from None

    def value(self, t: FieldType, value: Any) -> None:
        if t.message is not None:
            if not isinstance(value, t.message):
                raise TypeError(f"expected {t.base}, got {type(value).__name__}")
            self.message(value)
        elif t.base == "string":
            if not isinstance(value, str):
                raise TypeError(f"expected str, got {value!r}")
            if t.string_bound is not None and len(value) > t.string_bound:
                raise ValueError(f"string is longer than {t.string_bound} characters")
            encoded = value.encode() + b"\0"
            self.scalar("I", len(encoded))
            self.data += encoded
        elif t.base == "bool" and not isinstance(value, (bool, np.bool_)):
            raise TypeError(f"expected bool, got {value!r}")
        else:
            self.scalar(_CODES[t.base], value)

    def array(self, t: FieldType, values: Any) -> None:
        if t.is_numeric:
            values = _to_numbers(NUMBER_CODES[t.base], values)
        elif isinstance(values, (str, bytes)):
            raise TypeError(f"expected a list, got {type(values).__name__}")
        if t.array_size is not None and len(values) != t.array_size:
            raise ValueError(f"expected {t.array_size} elements, got {len(values)}")
        if t.sequence_bound is not None and len(values) > t.sequence_bound:
            raise ValueError(f"expected at most {t.sequence_bound} elements, got {len(values)}")
        if t.is_sequence:
            self.scalar("I", len(values))
        if not t.is_numeric:
            for value in values:
                self.value(t, value)
        elif len(values):
            self.align(_SIZES[NUMBER_CODES[t.base]])
            self.data += values.tobytes()


def _to_numbers(code: str, values: Any) -> array[Any] | np.ndarray:
    """Return ``values`` as an array of type ``code``; fail rather than change a value."""
    if isinstance(values, array) and values.typecode == code:
        return values
    if isinstance(values, np.ndarray):
        if values.ndim != 1:
            raise ValueError(f"expected a one-dimensional array, got shape {values.shape}")
        if values.dtype == np.dtype(code):
            return values
        values = values.tolist()
    if isinstance(values, (bytes, bytearray, memoryview)):
        if code != "B":
            raise TypeError(f"expected numbers, got {type(values).__name__}")
        values = bytes(values)
    return array(code, values)  # checks the type and range of every element


class _Reader:
    def __init__(self, data: bytes) -> None:
        self.data = memoryview(data)
        self.offset = _HEADER_SIZE
        self.byte_order = "<" if data[1] else ">"
        self.swap = bool(data[1]) != (sys.byteorder == "little")

    def align(self, size: int) -> None:
        self.offset += -(self.offset - _HEADER_SIZE) % size

    def take(self, size: int) -> memoryview:
        start = self.offset
        self.offset += size
        if self.offset > len(self.data):
            raise ValueError(f"truncated message: {len(self.data)} bytes")
        return self.data[start : self.offset]

    def scalar(self, code: str) -> Any:
        self.align(_SIZES[code])
        return struct.unpack(self.byte_order + code, self.take(_SIZES[code]))[0]

    def message(self, cls: Any) -> Any:
        fields = ros_fields(cls)
        if not fields:
            self.scalar("B")
        message = cls.__new__(cls)  # faster than cls(...), which also makes default values
        for name, t in fields.items():
            vars(message)[name] = self.array(t) if t.is_array else self.value(t)
        return message

    def value(self, t: FieldType) -> Any:
        if t.message is not None:
            return self.message(t.message)
        if t.base == "string":
            return str(self.take(self.scalar("I"))[:-1], "utf-8")
        return self.scalar(_CODES[t.base])

    def array(self, t: FieldType) -> Any:
        count = self.scalar("I") if t.array_size is None else t.array_size
        if not t.is_numeric:
            return [self.value(t) for _ in range(count)]
        code = NUMBER_CODES[t.base]
        values = array(code)
        if count:
            self.align(_SIZES[code])
            values.frombytes(self.take(count * _SIZES[code]))
            if self.swap:
                values.byteswap()
        return values if t.is_sequence else np.array(values, code)
