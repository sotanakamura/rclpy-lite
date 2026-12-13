"""Regenerate the message packages in src/rclpy_lite from the official definitions.

    python tools/update_interfaces.py

Downloads the .msg, .srv and .action files of ROS 2 Lyrical and writes them out as Python classes.
"""

from __future__ import annotations

import io
import re
import shutil
import tarfile
import textwrap
import urllib.request
from pathlib import Path, PurePosixPath

from msg_parser import (
    FLOATS,
    INTEGERS,
    FieldType,
    InvalidDefinition,
    MessageSpec,
    parse_message,
    parse_parts,
)

ROOT = Path(__file__).resolve().parent.parent
OUTPUT = ROOT / "src" / "rclpy_lite"
LICENSES = ROOT / "licenses"

PACKAGES = {  # by repository
    "common_interfaces": [
        "diagnostic_msgs",
        "geometry_msgs",
        "nav_msgs",
        "sensor_msgs",
        "shape_msgs",
        "std_msgs",
        "std_srvs",
        "stereo_msgs",
        "trajectory_msgs",
        "visualization_msgs",
    ],
    "example_interfaces": ["example_interfaces"],
    "geometry2": ["tf2_msgs"],
    "rcl_interfaces": ["action_msgs", "builtin_interfaces", "rcl_interfaces", "rosgraph_msgs"],
    "rmw_dds_common": ["rmw_dds_common"],  # for ros2 node list
    "unique_identifier_msgs": ["unique_identifier_msgs"],  # for actions
}


def download(repository: str) -> tuple[dict[str, list[MessageSpec]], str]:
    """Return the interfaces by type name, like std_msgs/msg/String, and the license.

    A message is a single MessageSpec; services and actions have one for each part.
    """
    url = f"https://codeload.github.com/ros2/{repository}/tar.gz/refs/heads/lyrical"
    print("fetching", url)
    with urllib.request.urlopen(url) as response:
        archive = tarfile.open(fileobj=io.BytesIO(response.read()))
    files = {
        PurePosixPath(member.name): archive.extractfile(member).read().decode("utf-8")
        for member in archive.getmembers()
        if member.isfile() and member.name.endswith((".msg", ".srv", ".action", "/LICENSE"))
    }
    interfaces = {}
    for path, text in files.items():
        if path.name == "LICENSE":
            continue
        package, kind = path.parts[-3].removesuffix("-lyrical"), path.suffix[1:]
        if package in PACKAGES[repository]:
            type_name = f"{package}/{kind}/{path.stem}"
            try:
                interfaces[type_name] = (
                    [parse_message(type_name, text)]
                    if kind == "msg"
                    else parse_parts(type_name, text)
                )
            except InvalidDefinition as error:
                print("  skipped:", error)
    license_path = min((p for p in files if p.name == "LICENSE"), key=lambda p: len(p.parts))
    return interfaces, files[license_path].replace("\r\n", "\n")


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
    name = spec.type_name.split("/")[-1].split("_")[-1]  # Request, for SetBool_Request
    return [f"class {name}(Message):", *body]


def interface_code(type_name: str, specs: list[MessageSpec]) -> str:
    classes = ["\n".join(class_lines(spec)) for spec in specs]
    if "/msg/" in type_name:
        return classes[0]
    name = type_name.split("/")[-1]
    return f"class {name}:\n" + textwrap.indent("\n\n".join(classes), "    ")


def module_code(interfaces: dict[str, list[MessageSpec]], source: str) -> str:
    """The module with the ``interfaces`` of one package and kind."""
    needs = {
        name: sorted({f.type.base for spec in specs for f in spec.fields if f.type.is_nested})
        for name, specs in interfaces.items()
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

    body = "\n\n\n".join(interface_code(name, interfaces[name]) for name in ordered)

    words = set(re.findall(r"\w+", re.sub('".*?"', "", body)))
    numbers = [name for name in (*FLOATS, *INTEGERS) if name in words]
    imports = ["from .. import Message"]
    outside = sorted({n for nested in needs.values() for n in nested if n not in needs})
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
    for directory in (LICENSES, *(p for p in OUTPUT.iterdir() if p.is_dir() and p.name != "rclpy")):
        shutil.rmtree(directory)
    LICENSES.mkdir()
    for repository, packages in PACKAGES.items():
        interfaces, license_text = download(repository)
        (LICENSES / f"{repository}.txt").write_text(license_text, "utf-8", newline="\n")
        for package in packages:
            (OUTPUT / package).mkdir()
            (OUTPUT / package / "__init__.py").touch()
            for kind in ("msg", "srv", "action"):
                prefix = f"{package}/{kind}/"
                own = {name: i for name, i in interfaces.items() if name.startswith(prefix)}
                if own:
                    text = module_code(own, f"https://github.com/ros2/{repository}")
                    (OUTPUT / package / f"{kind}.py").write_text(text, "utf-8", newline="\n")


if __name__ == "__main__":
    main()
