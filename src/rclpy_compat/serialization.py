"""Conversion between messages and CDR, the format in which ROS 2 sends them.

After a 4-byte header, every value is aligned to its own size.
"""

import struct
from typing import Any, TypeVar

import numpy as np

from .message import FORMATS, Field, fields, is_message

_M = TypeVar("_M")


def serialize_message(message: Any) -> bytes:
    data = bytearray(b"\x00\x01\x00\x00")  # little endian
    _write(data, Field(type(message)), message)
    return bytes(data)


def deserialize_message(serialized_message: bytes, message_type: type[_M]) -> _M:
    return _Reader(serialized_message).read(Field(message_type))


def _align(data: bytearray, size: int) -> None:
    data += bytes(-(len(data) - 4) % size)


def _write_scalar(data: bytearray, code: str, value: Any) -> None:
    packed = struct.pack("<" + code, value)
    _align(data, len(packed))
    data += packed


def _write(data: bytearray, field: Field, value: Any) -> None:
    if field.is_array:
        is_number = issubclass(field.type, np.number)
        if is_number:
            if isinstance(value, (bytes, bytearray)):
                value = np.frombuffer(value, np.uint8)
            value = np.asarray(value, field.type).ravel()
        if not field.size:
            _write_scalar(data, "I", len(value))
        elif len(value) != field.size:
            raise ValueError(f"expected {field.size} elements, got {len(value)}")
        if not is_number:
            for item in value:
                _write(data, Field(field.type), item)
        elif len(value):
            _align(data, value.itemsize)
            data += value.tobytes()
    elif is_message(field.type):
        for name, inner in fields(field.type).items():
            try:
                _write(data, inner, getattr(value, name))
            except Exception as error:
                error.add_note(f"in {field.type.__name__}.{name}")
                raise
    elif field.type is str:
        text = value.encode() + b"\0"
        _write_scalar(data, "I", len(text))
        data += text
    else:
        _write_scalar(data, FORMATS[field.type], value)


class _Reader:
    def __init__(self, data: bytes) -> None:
        if bytes(data[:2]) not in (b"\x00\x00", b"\x00\x01"):
            raise ValueError("not plain CDR")
        self.data = memoryview(data)
        self.offset = 4
        self.order = "<" if data[1] else ">"

    def take(self, size: int, alignment: int = 1) -> memoryview:
        start = self.offset + -(self.offset - 4) % alignment
        self.offset = start + size
        if self.offset > len(self.data):
            raise ValueError("truncated message")
        return self.data[start : self.offset]

    def scalar(self, code: str) -> Any:
        size = struct.calcsize("<" + code)
        return struct.unpack(self.order + code, self.take(size, size))[0]

    def read(self, field: Field) -> Any:
        if field.is_array:
            count = field.size or self.scalar("I")
            if not issubclass(field.type, np.number):
                return [self.read(Field(field.type)) for _ in range(count)]
            if not count:
                return np.zeros(0, field.type)
            wire = np.dtype(field.type).newbyteorder(self.order)
            data = self.take(count * wire.itemsize, wire.itemsize)
            return np.frombuffer(data, wire).astype(field.type)
        if is_message(field.type):
            message = field.type.__new__(field.type)
            for name, inner in fields(field.type).items():
                vars(message)[name] = self.read(inner)
            return message
        if field.type is str:
            return str(self.take(self.scalar("I"))[:-1], "utf-8")
        return self.scalar(FORMATS[field.type])
