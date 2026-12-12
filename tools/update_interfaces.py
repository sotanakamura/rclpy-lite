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

DISTROS = ("lyrical", "jazzy", "humble")  # newest first; the first is the default
REPOSITORIES = (
    "common_interfaces",
    "example_interfaces",
    "geometry2",
    "rcl_interfaces",
    "rmw_dds_common",
    "unique_identifier_msgs",
)

# The different definitions of one message, each with the distributions using it.
Versions = list[tuple[list[str], MessageSpec]]


def download(repository: str, distro: str) -> tuple[dict[PurePosixPath, str], str]:
    """Return the definitions by path, like std_msgs/msg/String.msg, and the license."""
    url = f"https://codeload.github.com/ros2/{repository}/tar.gz/refs/heads/{distro}"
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


def collect_versions(by_distro: dict[str, dict[str, MessageSpec]]) -> dict[str, Versions]:
    """A distribution without some message gets the version of the newest one that
    has it. That keeps messages available that were removed upstream."""
    result: dict[str, Versions] = {}
    for type_name in sorted({name for specs in by_distro.values() for name in specs}):
        versions: Versions = []
        for distro in DISTROS:
            spec = by_distro[distro].get(type_name)
            if spec is None:
                print(f"{type_name} is not in {distro}")
                continue
            for distros, known in versions:
                if known == spec:
                    distros.append(distro)
                    break
            else:
                versions.append(([distro], spec))
        if len(versions) > 1:
            print(f"{type_name} has the versions", [distros for distros, _ in versions])
        result[type_name] = versions
    return result


def ros_type(t: FieldType) -> str:
    """The opposite of parse_type()."""
    text = t.base.replace("/msg/", "/")
    if t.string_bound is not None:
        text += f"<={t.string_bound}"
    if t.array_size is not None:
        text += f"[{t.array_size}]"
    elif t.is_sequence:
        text += f"[<={t.sequence_bound}]" if t.sequence_bound else "[]"
    return text


def annotation(t: FieldType) -> str:
    if t.is_array and t.is_numeric:
        return f'Annotated[{"Array" if t.is_sequence else "FixedArray"}, "{ros_type(t)}"]'
    if t.string_bound is not None:
        item = f'Annotated[str, "string<={t.string_bound}"]'
    else:
        item = "str" if t.base == "string" else t.base.split("/")[-1]
    if not t.is_array:
        return item
    if t.is_sequence and t.sequence_bound is None:
        return f"list[{item}]"
    return f'Annotated[list[{item}], "{ros_type(t)}"]'


def class_lines(spec: MessageSpec) -> list[str]:
    lines = [
        f"class {spec.type_name.split('/')[-1]}(Message):",
        f'    __ros_type__ = "{spec.type_name}"',
    ]
    if spec.constants:
        lines += ["", *(f"    {name} = {value!r}" for name, value in spec.constants)]
    if spec.fields:
        lines.append("")
    for field in spec.fields:
        default = "" if field.default is None else f" = {field.default!r}"
        lines.append(f"    {field.name}: {annotation(field.type)}{default}")
    return lines


def message_code(versions: Versions) -> str:
    if len(versions) == 1:
        return "\n".join(class_lines(versions[0][1]))
    blocks = []
    for index, (distros, spec) in enumerate(versions):
        if index == 0:
            older = tuple(distro for distros, _ in versions[1:] for distro in distros)
            # Type checkers look at this version only.
            condition = f"if TYPE_CHECKING or DISTRO not in {older!r}:"
        else:
            condition = f"elif DISTRO in {tuple(distros)!r}:"
        lines = [f"    {line}" if line else "" for line in class_lines(spec)]
        blocks.append("\n".join([condition.replace("'", '"'), "", *lines]))
    return "\n\n".join(blocks)


def service_code(name: str) -> str:
    return f"class {name}:\n    Request = {name}_Request\n    Response = {name}_Response"


def module_code(prefix: str, messages: dict[str, Versions], source: str) -> str:
    """The module for all ``messages`` whose name starts with ``prefix``."""
    needs = {
        name: sorted({f.type.base for _, s in versions for f in s.fields if f.type.is_nested})
        for name, versions in messages.items()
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
        blocks.append(message_code(messages[type_name]))
        if name.endswith("_Response"):
            names.append(name.removesuffix("_Response"))
            blocks.append(service_code(names[-1]))
    body = "\n\n\n".join(blocks)

    words = set(re.findall(r"\w+", re.sub('".*?"', "", body)))
    ours = ("Array", "FixedArray", "Message", "byte", *FLOATS, *INTEGERS)
    imports = [f"from .. import {', '.join(n for n in ours if n in words)}"]
    if "DISTRO" in words:
        imports.insert(0, "from ..._distro import DISTRO")
    outside = sorted({n for nested in needs.values() for n in nested if n not in needs})
    if clashes := {n.split("/")[-1] for n in outside} & set(names):
        raise RuntimeError(f"{prefix} imports and defines {clashes}")
    for package in sorted({n.split("/")[0] for n in outside}):
        short = [n.split("/")[-1] for n in outside if n.startswith(f"{package}/")]
        imports.append(f"from ..{package}.msg import {', '.join(short)}")
    if typing := [n for n in ("TYPE_CHECKING", "Annotated") if n in words]:
        imports = [f"from typing import {', '.join(typing)}", "", *imports]

    header = [f"# Generated by tools/update_interfaces.py from {source}.", *imports, ""]
    exported = ["__all__ = [", *(f'    "{name}",' for name in sorted(names)), "]"]
    return "\n".join([*header, *exported]) + f"\n\n\n{body}\n"


def main() -> None:
    by_distro: dict[str, dict[str, MessageSpec]] = {distro: {} for distro in DISTROS}
    licenses: dict[str, str] = {}
    repositories: dict[str, str] = {}  # by package
    for distro in DISTROS:
        for repository in REPOSITORIES:
            definitions, license_text = download(repository, distro)
            licenses.setdefault(repository, license_text)
            for path in definitions:
                repositories.setdefault(path.parts[0], repository)
            by_distro[distro].update(parse(definitions))
    messages = collect_versions(by_distro)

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
