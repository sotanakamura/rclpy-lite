"""Regenerate src/rclpy_compat/msgs from the official ROS 2 interface definitions.

    python tools/update_interfaces.py

Downloads the .msg and .srv files and writes them out as Python classes.
"""

from __future__ import annotations

import io
import re
import shutil
import tarfile
import urllib.request
from pathlib import Path, PurePosixPath

from msg_parser import (
    FLOATS,
    INTEGERS,
    FieldType,
    InvalidDefinition,
    MessageSpec,
    parse_message,
    parse_service,
)

ROOT = Path(__file__).resolve().parent.parent
OUTPUT = ROOT / "src" / "rclpy_compat" / "msgs"
LICENSES = ROOT / "licenses"

REPOSITORIES = (
    "common_interfaces",
    "example_interfaces",
    "geometry2",
    "rcl_interfaces",
    "rmw_dds_common",
    "unique_identifier_msgs",
)


def download(repository: str) -> tuple[dict[PurePosixPath, str], str]:
    """Return the definitions by path, like std_msgs/msg/String.msg, and the license."""
    url = f"https://codeload.github.com/ros2/{repository}/tar.gz/refs/heads/lyrical"
    print("fetching", url)
    with urllib.request.urlopen(url) as response:
        archive = tarfile.open(fileobj=io.BytesIO(response.read()))
    definitions: dict[PurePosixPath, str] = {}
    licenses: dict[PurePosixPath, str] = {}
    for member in archive.getmembers():
        path = PurePosixPath(member.name)
        if not member.isfile():
            continue
        if path.suffix in (".msg", ".srv") and path.parent.name == path.suffix[1:]:
            # With only three parts, the repository itself is the package.
            package = repository if len(path.parts) == 3 else path.parent.parent.name
            if package != "test_msgs":
                text = archive.extractfile(member).read().decode("utf-8")
                definitions[PurePosixPath(package, path.parent.name, path.name)] = text
        elif path.name == "LICENSE":
            licenses[path] = archive.extractfile(member).read().decode("utf-8")
    shallowest = min(licenses, key=lambda p: len(p.parts))
    return definitions, licenses[shallowest].replace("\r\n", "\n")


def parse(definitions: dict[PurePosixPath, str]) -> dict[str, MessageSpec]:
    """Return the messages by type name; a service becomes its request and response."""
    specs: dict[str, MessageSpec] = {}
    for path, text in definitions.items():
        type_name = str(path.with_suffix(""))
        try:
            if path.suffix == ".srv":
                parsed = parse_service(type_name, text)
            else:
                parsed = (parse_message(type_name, text),)
        except InvalidDefinition as error:
            print("  skipped:", error)
            continue
        specs.update((spec.type_name, spec) for spec in parsed)
    return specs


def annotation(t: FieldType) -> str:
    text = {"string": "str", "byte": "bytes"}.get(t.base, t.base.split("/")[-1])
    if t.string_bound:
        text = f'Annotated[{text}, "<={t.string_bound}"]'
    if t.is_array:
        text = f"NDArray[{text}]" if t.is_numeric else f"list[{text}]"
    if t.array_size:
        return f"Annotated[{text}, {t.array_size}]"
    if t.sequence_bound:
        return f'Annotated[{text}, "<={t.sequence_bound}"]'
    return text


def class_lines(spec: MessageSpec) -> list[str]:
    constants = [f"    {name} = {value!r}" for name, value in spec.constants]
    fields = []
    for field in spec.fields:
        default = "" if field.default is None else f" = {field.default!r}"
        fields.append(f"    {field.name}: {annotation(field.type)}{default}")
    blank = [""] if constants and fields else []
    body = [*constants, *blank, *fields] or ["    pass"]
    return [f"class {spec.type_name.split('/')[-1]}(Message):", *body]


def service_code(name: str) -> str:
    return f"class {name}:\n    Request = {name}_Request\n    Response = {name}_Response"


def module_code(prefix: str, messages: dict[str, MessageSpec], source: str) -> str:
    """The module for all ``messages`` whose name starts with ``prefix``."""
    needs = {
        name: sorted({f.type.base for f in spec.fields if f.type.is_nested})
        for name, spec in messages.items()
        if name.startswith(prefix)
    }
    ordered: list[str] = []

    def add(name: str) -> None:
        """Put a message after those nested in it."""
        if name in needs and name not in ordered:
            for nested in needs[name]:
                add(nested)
            ordered.append(name)

    for name in needs:
        add(name)

    names: list[str] = []
    blocks: list[str] = []
    for type_name in ordered:
        name = type_name.split("/")[-1]
        names.append(name)
        blocks.append("\n".join(class_lines(messages[type_name])))
        if name.endswith("_Response"):
            names.append(name.removesuffix("_Response"))
            blocks.append(service_code(names[-1]))
    body = "\n\n\n".join(blocks)

    words = set(re.findall(r"\w+", re.sub('".*?"', "", body)))
    numbers = [name for name in (*FLOATS, *INTEGERS) if name in words]
    imports = ["from .. import Message"]
    outside = sorted({n for nested in needs.values() for n in nested if n not in needs})
    if clashes := {n.split("/")[-1] for n in outside} & set(names):
        raise RuntimeError(f"{prefix} imports and defines {clashes}")
    for package in sorted({n.split("/")[0] for n in outside}):
        short = [n.split("/")[-1] for n in outside if n.startswith(f"{package}/")]
        imports.append(f"from ..{package}.msg import {', '.join(short)}")
    if "NDArray" in words:
        imports.insert(0, "from numpy.typing import NDArray")
    if numbers:
        imports.insert(0, f"from numpy import {', '.join(numbers)}")
    if "Annotated" in words:
        imports.insert(0, "from typing import Annotated")

    header = [f"# Generated by tools/update_interfaces.py from {source}.", *imports]
    return "\n".join(header) + f"\n\n\n{body}\n"


def main() -> None:
    messages: dict[str, MessageSpec] = {}
    licenses: dict[str, str] = {}
    repositories: dict[str, str] = {}  # by package
    for repository in REPOSITORIES:
        definitions, licenses[repository] = download(repository)
        repositories.update((path.parts[0], repository) for path in definitions)
        messages.update(parse(definitions))

    for path in OUTPUT.iterdir():
        if path.is_dir():
            shutil.rmtree(path)
    for prefix in sorted({name.rpartition("/")[0] + "/" for name in messages}):
        package, kind, _ = prefix.split("/")
        directory = OUTPUT / package
        directory.mkdir(exist_ok=True)
        (directory / "__init__.py").touch()
        source = f"https://github.com/ros2/{repositories[package]}"
        text = module_code(prefix, messages, source)
        (directory / f"{kind}.py").write_text(text, "utf-8", newline="\n")

    shutil.rmtree(LICENSES, ignore_errors=True)
    LICENSES.mkdir()
    for repository, text in licenses.items():
        (LICENSES / f"{repository}.txt").write_text(text, "utf-8", newline="\n")


if __name__ == "__main__":
    main()
