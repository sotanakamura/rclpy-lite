"""Parser for ``.msg`` and ``.srv`` interface definitions."""

from __future__ import annotations

import ast
import re
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

# Import this on its own: the package needs the files that are generated here.
sys.path.insert(0, str(Path(__file__).parents[1] / "src" / "rclpy_compat" / "_rosidl"))

from field_type import FLOATS, INTEGERS, FieldType, parse_type  # noqa: E402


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
    """Parse the contents of a ``.msg`` file, or of one section of a ``.srv`` file."""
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


def parse_service(type_name: str, text: str) -> tuple[MessageSpec, MessageSpec]:
    """Parse the contents of a ``.srv`` file into its request and response."""
    sections = re.split(r"^---[ \t]*$", text.replace("\r\n", "\n"), flags=re.MULTILINE)
    if len(sections) != 2:
        raise InvalidDefinition(f"{type_name}: expected exactly one '---' line")
    return (
        parse_message(f"{type_name}_Request", sections[0]),
        parse_message(f"{type_name}_Response", sections[1]),
    )
