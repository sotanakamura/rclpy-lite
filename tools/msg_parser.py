"""Parser for ``.msg``, ``.srv`` and ``.action`` files."""

from __future__ import annotations

import ast
import re
from dataclasses import dataclass
from typing import Any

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


class InvalidDefinition(ValueError):
    """An interface definition that cannot be parsed or is not supported."""


@dataclass(frozen=True)
class Field:
    name: str
    type: FieldType
    default: Any = None


@dataclass(frozen=True)
class MessageSpec:
    type_name: str  # e.g. "std_msgs/msg/String"
    fields: tuple[Field, ...]
    constants: tuple[tuple[str, Any], ...]


_NAME = re.compile(r"(?P<name>[A-Za-z][A-Za-z0-9_]*)\s*(?P<equals>=)?\s*(?P<value>.*)")


def _parse_scalar(base: str, text: str) -> Any:
    text = text.strip()
    try:
        if base == "bool":
            return {"true": True, "1": True, "false": False, "0": False}[text.lower()]
        if base in FLOATS:
            return float(text)
        if base == "string":
            if len(text) >= 2 and text[0] == text[-1] and text[0] in "\"'":
                return str(ast.literal_eval(text))
            return text
        low, high = INTEGERS["uint8" if base == "byte" else base]
        value = int(text)
        if not low <= value <= high:
            raise ValueError
        return bytes([value]) if base == "byte" else value
    except (KeyError, ValueError, SyntaxError):
        raise InvalidDefinition(f"invalid {base} value {text!r}") from None


def _parse_value(field_type: FieldType, text: str) -> Any:
    if field_type.is_nested:
        raise InvalidDefinition("a nested message cannot have a default value")
    if not field_type.is_array:
        return _parse_scalar(field_type.base, text)
    if not (text.startswith("[") and text.endswith("]")):
        raise InvalidDefinition(f"invalid array value {text!r}")
    if field_type.base == "string":
        try:
            return [str(item) for item in ast.literal_eval(text)]
        except (ValueError, SyntaxError):
            raise InvalidDefinition(f"invalid array value {text!r}") from None
    inner = text[1:-1].strip()
    return [_parse_scalar(field_type.base, item) for item in inner.split(",")] if inner else []


def parse_message(type_name: str, text: str) -> MessageSpec:
    """Parse the contents of a ``.msg`` file, or of one part of the others."""
    package = type_name.split("/")[0]
    fields: list[Field] = []
    constants: list[tuple[str, Any]] = []
    names: set[str] = set()
    for number, line in enumerate(text.splitlines(), 1):
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        try:
            type_text, *rest = line.split(None, 1)
            match = _NAME.fullmatch("".join(rest))
            if not match:
                raise InvalidDefinition(f"cannot parse {line!r}")
            field_type = parse_type(type_text, package)
            name = match["name"]
            if name in names:
                raise InvalidDefinition(f"duplicate name {name!r}")
            names.add(name)
            if match["equals"]:
                if field_type.is_array or field_type.is_nested:
                    raise InvalidDefinition("a constant must have a primitive type")
                constants.append((name, _parse_value(field_type, match["value"])))
            else:
                default = _parse_value(field_type, match["value"]) if match["value"] else None
                fields.append(Field(name, field_type, default))
        except ValueError as error:
            raise InvalidDefinition(f"{type_name}, line {number}: {error}") from None
    return MessageSpec(type_name, tuple(fields), tuple(constants))


PARTS = {"srv": ("Request", "Response"), "action": ("Goal", "Result", "Feedback")}


def parse_parts(type_name: str, text: str) -> list[MessageSpec]:
    """Parse the contents of a ``.srv`` or ``.action`` file."""
    names = PARTS[type_name.split("/")[1]]
    texts = re.split(r"^---.*$", text, flags=re.MULTILINE)
    if len(texts) != len(names):
        raise InvalidDefinition(f"{type_name}: expected {len(names)} parts, got {len(texts)}")
    return [parse_message(f"{type_name}_{name}", part) for name, part in zip(names, texts)]
