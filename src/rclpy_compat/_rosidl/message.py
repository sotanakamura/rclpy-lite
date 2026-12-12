"""The base class of all messages, and the types for the annotations of their fields.

    class Motor(Message):
        __ros_type__ = "my_robot_msgs/msg/Motor"

        id: uint8
        history: Annotated[Array, "float32[]"]
"""

from __future__ import annotations

import copy
import re
from array import array
from dataclasses import replace
from functools import lru_cache
from typing import Annotated, Any, ClassVar, TypeAlias, get_args, get_origin, get_type_hints

import numpy as np

from .field_type import FieldType, parse_type

# Type checkers see these as int, float and bytes.
int8 = Annotated[int, "int8"]
uint8 = Annotated[int, "uint8"]
int16 = Annotated[int, "int16"]
uint16 = Annotated[int, "uint16"]
int32 = Annotated[int, "int32"]
uint32 = Annotated[int, "uint32"]
int64 = Annotated[int, "int64"]
uint64 = Annotated[int, "uint64"]
float32 = Annotated[float, "float32"]
float64 = Annotated[float, "float64"]
byte = Annotated[bytes, "byte"]

# What a field with numbers holds in a received message. "Any" is there because
# lists, NumPy arrays and so on can be assigned as well.
Array: TypeAlias = array[Any] | Any  # for T[] and T[<=N]
FixedArray: TypeAlias = np.ndarray | Any  # for T[N]

# The type codes shared by struct, array.array and numpy.
NUMBER_CODES = {
    "int8": "b",
    "uint8": "B",
    "int16": "h",
    "uint16": "H",
    "int32": "i",
    "uint32": "I",
    "int64": "q",
    "uint64": "Q",
    "float32": "f",
    "float64": "d",
}

_TYPE_NAME = re.compile(
    r"[a-z][a-z0-9_]*/(msg/[A-Z][A-Za-z0-9]*|srv/[A-Z][A-Za-z0-9]*_(Request|Response))"
)
_FIELD_NAME = re.compile(r"[A-Za-z][A-Za-z0-9_]*")


class Message:
    """Fields that are not given start as zero, empty, or the default in the class.

    Values are checked when the message is published, not when they are assigned.
    """

    __ros_type__ = ""

    def __init__(self, **values: Any) -> None:
        for name, value in {**_defaults(type(self)), **values}.items():
            setattr(self, name, value)

    def __setattr__(self, name: str, value: Any) -> None:
        if name not in ros_fields(type(self)):
            raise AttributeError(f"{type(self).__name__} has no field {name!r}")
        super().__setattr__(name, value)

    def __repr__(self) -> str:
        values = ", ".join(f"{name}={value!r}" for name, value in vars(self).items())
        return f"{type(self).__name__}({values})"

    def __eq__(self, other: object) -> bool:
        return type(self) is type(other) and all(
            np.array_equal(value, getattr(other, name)) for name, value in vars(self).items()
        )


def _defaults(cls: type[Message]) -> dict[str, Any]:
    return {
        name: copy.deepcopy(getattr(cls, name)) if hasattr(cls, name) else _zero(t)
        for name, t in ros_fields(cls).items()
    }


def _zero(t: FieldType) -> Any:
    size = t.array_size or 0
    if t.is_array and t.is_numeric:
        code = NUMBER_CODES[t.base]
        return array(code) if t.is_sequence else np.zeros(size, code)
    if t.is_array:
        return [_zero(FieldType(t.base, message=t.message)) for _ in range(size)]
    if t.message is not None:
        return t.message()
    return {"string": "", "bool": False, "byte": b"\0", "float32": 0.0, "float64": 0.0}.get(t.base, 0)


@lru_cache(maxsize=None)
def ros_fields(cls: Any) -> dict[str, FieldType]:
    """The fields of a message class, read from its annotations."""
    if not issubclass(cls, Message):
        raise TypeError(f"{cls!r} does not inherit from rclpy_compat.msgs.Message")
    if not _TYPE_NAME.fullmatch(cls.__ros_type__):
        raise ValueError(
            f"{cls.__name__}.__ros_type__ must look like 'my_robot_msgs/msg/Motor', "
            f"not {cls.__ros_type__!r}"
        )
    result = {}
    for name, annotation in get_type_hints(cls, include_extras=True).items():
        if annotation is ClassVar or get_origin(annotation) is ClassVar:
            continue
        try:
            if not _FIELD_NAME.fullmatch(name):
                raise ValueError("not a valid field name")
            result[name] = _field_type(annotation, cls.__ros_type__.split("/")[0])
        except ValueError as error:
            raise ValueError(f"{cls.__ros_type__}, field {name!r}: {error}") from None
    return result


def _field_type(annotation: Any, package: str) -> FieldType:
    if isinstance(annotation, type) and issubclass(annotation, Message):
        return FieldType(annotation.__ros_type__, message=annotation)
    if annotation in (bool, str, float):
        return FieldType({bool: "bool", str: "string", float: "float64"}[annotation])
    if annotation is int:
        raise ValueError("int is ambiguous; use uint8, int32, ...")

    python_type, t = annotation, None
    if get_origin(annotation) is Annotated:
        python_type, text = get_args(annotation)[:2]
        t = parse_type(text, package)
    if get_origin(python_type) is list:
        item = _field_type(get_args(python_type)[0], package)
        if item.is_array:
            raise ValueError("ROS 2 has no arrays of arrays")
        if item.is_numeric:
            raise ValueError(f"for numbers, use Annotated[Array, '{item.base}[]']")
        if t is None:
            return replace(item, is_sequence=True)
        if t.base != item.base or not t.is_array:
            raise ValueError(f"{text!r} does not describe a list of {item.base}")
        return replace(t, message=item.message)
    if t is None:
        raise ValueError(f"unsupported type {annotation!r}")
    if t.is_nested:
        raise ValueError(f"for {text!r}, use the message class, or a list of it")
    return t
