"""Field types in the notation of ``.msg`` files, such as ``float32[3]``."""

from __future__ import annotations

import re
from dataclasses import dataclass, field

INTEGERS = {
    "int8": (-(2**7), 2**7 - 1),
    "uint8": (0, 2**8 - 1),
    "int16": (-(2**15), 2**15 - 1),
    "uint16": (0, 2**16 - 1),
    "int32": (-(2**31), 2**31 - 1),
    "uint32": (0, 2**32 - 1),
    "int64": (-(2**63), 2**63 - 1),
    "uint64": (0, 2**64 - 1),
}
FLOATS = ("float32", "float64")
PRIMITIVES = (*INTEGERS, *FLOATS, "bool", "byte", "string")


@dataclass(frozen=True)
class FieldType:
    """A field type.

    ``base`` is a member of PRIMITIVES or a full name like ``std_msgs/msg/Header``.
    ``array_size`` is set for ``T[N]``. ``is_sequence`` is set for ``T[]`` and,
    together with ``sequence_bound``, for ``T[<=N]``.
    """

    base: str
    string_bound: int | None = None
    array_size: int | None = None
    is_sequence: bool = False
    sequence_bound: int | None = None
    message: type | None = field(default=None, compare=False)  # the class of a nested message

    @property
    def is_nested(self) -> bool:
        return "/" in self.base

    @property
    def is_numeric(self) -> bool:
        return self.base in INTEGERS or self.base in FLOATS

    @property
    def is_array(self) -> bool:
        return self.is_sequence or self.array_size is not None


_TYPE = re.compile(
    r"(?P<base>[A-Za-z][A-Za-z0-9_/]*)(<=(?P<string_bound>\d+))?"
    r"(?P<array>\[((?P<bounded><=)?(?P<size>\d+))?\])?"
)


def parse_type(text: str, package: str) -> FieldType:
    """``package`` is where a message named without its package is looked up."""
    match = _TYPE.fullmatch(text)
    if not match:
        raise ValueError(f"invalid type {text!r}")
    base = match["base"]
    if base == "char":
        base = "uint8"  # they are the same type in ROS 2
    if base == "wstring":
        raise ValueError("wstring is not supported")
    if base not in PRIMITIVES:
        parts = base.split("/")
        if len(parts) == 1 and not base[0].isupper():
            raise ValueError(f"unknown type {base!r}")
        if len(parts) > 3 or (len(parts) == 3 and parts[1] != "msg"):
            raise ValueError(f"invalid type {text!r}")
        base = f"{parts[0] if len(parts) > 1 else package}/msg/{parts[-1]}"
    string_bound = match["string_bound"]
    if string_bound and base != "string":
        raise ValueError(f"invalid type {text!r}")
    size = int(match["size"]) if match["size"] else None
    is_sequence = match["array"] is not None and (size is None or bool(match["bounded"]))
    if size == 0:
        raise ValueError(f"array size must not be zero: {text!r}")
    return FieldType(
        base=base,
        string_bound=int(string_bound) if string_bound else None,
        array_size=None if is_sequence else size,
        is_sequence=is_sequence,
        sequence_bound=size if is_sequence else None,
    )
