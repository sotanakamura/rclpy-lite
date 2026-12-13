"""Regenerate the message packages in src/rclpy_lite from the official definitions.

    python tools/update_interfaces.py

Downloads the .msg, .srv and .action files for each of DISTROS and writes them out as Python
classes. Where they differ, the classes look at rclpy_lite.ROS_DISTRO.
"""

from __future__ import annotations

import io
import re
import shutil
import tarfile
import urllib.request
from functools import lru_cache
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

DISTROS = ("humble", "jazzy", "lyrical")

PACKAGES = {  # by repository
    "ros2/common_interfaces": [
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
    "ros2/example_interfaces": ["example_interfaces"],
    "ros2/geometry2": ["tf2_msgs"],
    "ros2/rcl_interfaces": [
        "action_msgs",
        "builtin_interfaces",
        "lifecycle_msgs",
        "rcl_interfaces",
        "rosgraph_msgs",
    ],
    "ros2/rmw_dds_common": ["rmw_dds_common"],  # for ros2 node list
    "ros2/unique_identifier_msgs": ["unique_identifier_msgs"],  # for actions
    "moveit/moveit_msgs": ["moveit_msgs"],
    "OctoMap/octomap_msgs": ["octomap_msgs"],
    "ros-controls/control_msgs": ["control_msgs"],
    "ros-controls/ros2_control": ["controller_manager_msgs"],
    "ros-drivers/ackermann_msgs": ["ackermann_msgs"],
    "ros-geographic-info/geographic_info": ["geographic_msgs"],
    "ros-navigation/navigation2": ["nav2_msgs"],
    "ros-perception/vision_msgs": ["vision_msgs"],
    "wg-perception/object_recognition_msgs": ["object_recognition_msgs"],
}

# The branch or tag for each of DISTROS. The repositories not listed have branches with these names.
# For the others, see https://github.com/ros/rosdistro/blob/master/lyrical/distribution.yaml
VERSIONS = {
    "ros2/rmw_dds_common": ("lyrical", "lyrical", "lyrical"),  # node.py handles Humble
    "moveit/moveit_msgs": ("2.2.3", "2.6.0", "2.7.2"),
    "OctoMap/octomap_msgs": ("2.0.1", "2.0.1", "2.0.1"),
    "ros-controls/control_msgs": ("4.9.0", "5.11.0", "6.11.0"),
    "ros-controls/ros2_control": ("2.54.4", "4.50.0", "6.14.0"),
    "ros-drivers/ackermann_msgs": ("2.0.2", "2.0.2", "2.0.2"),
    "ros-geographic-info/geographic_info": ("1.0.6", "1.0.6", "1.0.6"),
    "ros-navigation/navigation2": ("1.1.20", "1.3.14", "1.5.3"),
    "ros-perception/vision_msgs": ("4.1.1", "4.1.1", "4.3.0"),
    "wg-perception/object_recognition_msgs": ("2.0.0", "2.0.0", "2.0.0"),
}

# The parts of an interface, for each distro that has it.
Versions = dict[str, list[MessageSpec]]


@lru_cache
def download(repository: str, ref: str) -> tuple[dict[str, list[MessageSpec]], str]:
    """Return the interfaces by type name, like std_msgs/msg/String, and the license.

    A message is a single MessageSpec; services and actions have one for each part.
    """
    url = f"https://codeload.github.com/{repository}/tar.gz/{ref}"
    print("fetching", url)
    with urllib.request.urlopen(url) as response:
        archive = tarfile.open(fileobj=io.BytesIO(response.read()))
    files = {
        PurePosixPath(member.name): archive.extractfile(member).read().decode("utf-8")
        for member in archive.getmembers()
        if member.isfile()
        and member.name.endswith((".msg", ".srv", ".action", "/LICENSE", "/package.xml"))
    }
    interfaces = {}
    for path, text in files.items():
        if path.name in ("LICENSE", "package.xml"):
            continue
        # The first part is a directory for the whole archive.
        package = path.parts[-3] if len(path.parts) > 3 else repository.split("/")[1]
        kind = path.suffix[1:]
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
    # Some have no license file, and only name the license and the authors in package.xml.
    license_path = min(
        (p for p in files if p.name in ("LICENSE", "package.xml")),
        key=lambda p: (len(p.parts), p.name != "LICENSE"),
    )
    return interfaces, files[license_path].replace("\r\n", "\n")


def annotation(t: FieldType, aliases: dict[str, str]) -> str:
    names = {"string": "str", "byte": "bytes", **aliases}
    text = names.get(t.base, t.base.split("/")[-1])
    if t.string_bound:
        text = f'Annotated[{text}, "<={t.string_bound}"]'
    if t.is_array:
        text = f"NDArray[{text}]" if t.is_numeric else f"list[{text}]"
    if t.array_size:
        return f"Annotated[{text}, {t.array_size}]"
    if t.sequence_bound:
        return f'Annotated[{text}, "<={t.sequence_bound}"]'
    return text


def merged(versions: dict[str, list[str]]) -> list[str]:
    """The lines of all versions, those that are not in every one inside of an ``if``."""
    rest = {distro: list(lines) for distro, lines in versions.items()}
    result = []
    last = list(versions)
    while heads := {distro: lines[0] for distro, lines in rest.items() if lines}:
        # Prefer a line that no version has further down, so that the common ones stay together.
        later = {line for lines in rest.values() for line in lines[1:]}
        line = next((line for line in heads.values() if line not in later), min(heads.values()))
        distros = [distro for distro, head in heads.items() if head == line]
        for distro in distros:
            del rest[distro][0]
        if distros != list(versions):
            if distros != last:
                others = [distro for distro in versions if distro not in distros]
                if len(distros) == 1:
                    result.append(f'if ROS_DISTRO == "{distros[0]}":')
                elif len(others) == 1:
                    result.append(f'if ROS_DISTRO != "{others[0]}":')
                else:
                    raise ValueError(f"not expected with three distros: {distros}")
            line = f"    {line}"
        result.append(line)
        last = distros
    return result


def class_lines(versions: dict[str, MessageSpec], aliases: dict[str, str] = {}) -> list[str]:
    """``aliases`` are messages that go by another name in this module, by type name."""
    constants, fields = {}, {}
    for distro, spec in versions.items():
        constants[distro] = [f"{name} = {value!r}" for name, value in spec.constants]
        fields[distro] = [
            f"{field.name}: {annotation(field.type, aliases)}"
            + ("" if field.default is None else f" = {field.default!r}")
            for field in spec.fields
        ]
    constant_lines, field_lines = merged(constants), merged(fields)
    blank = [""] if constant_lines and field_lines else []
    body = [*constant_lines, *blank, *field_lines] or ["pass"]
    type_name = next(iter(versions.values())).type_name
    name = type_name.split("/")[-1].split("_")[-1]  # Request, for SetBool_Request
    return [f"class {name}(Message):", *(f"    {line}" if line else "" for line in body)]


def interface_code(type_name: str, versions: Versions, aliases: dict[str, str]) -> str:
    parts = len(next(iter(versions.values())))
    classes = [
        class_lines({distro: specs[i] for distro, specs in versions.items()}, aliases)
        for i in range(parts)
    ]
    if "/msg/" in type_name:
        lines = classes[0]
    else:
        lines = [f"class {type_name.split('/')[-1]}:"]
        for i, part in enumerate(classes):
            lines += [""] * (i > 0) + [f"    {line}" if line else "" for line in part]
    if len(versions) < len(DISTROS):
        names = " and ".join(distro.title() for distro in versions)
        lines.insert(1, f'    """Only in {names}."""\n')
    return "\n".join(lines)


def module_code(interfaces: dict[str, Versions], source: str) -> str:
    """The module with the ``interfaces`` of one package and kind."""
    needs = {
        name: sorted(
            {
                field.type.base
                for specs in versions.values()
                for spec in specs
                for field in spec.fields
                if field.type.is_nested
            }
        )
        for name, versions in interfaces.items()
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

    outside = sorted({n for nested in needs.values() for n in nested if n not in needs})
    own = {name.split("/")[-1] for name in needs}
    aliases = {n: f"{n.split('/')[-1]}Msg" for n in outside if n.split("/")[-1] in own}
    body = "\n\n\n".join(interface_code(name, interfaces[name], aliases) for name in ordered)

    words = set(re.findall(r"\w+", re.sub('".*?"', "", body)))
    numbers = [name for name in (*FLOATS, *INTEGERS) if name in words]
    imports = ["from .. import ROS_DISTRO, Message" if "ROS_DISTRO" in words else "from .. import Message"]
    for package in sorted({n.split("/")[0] for n in outside}):
        short = [
            n.split("/")[-1] + (f" as {aliases[n]}" if n in aliases else "")
            for n in outside
            if n.startswith(f"{package}/")
        ]
        imports.append(f"from ..{package}.msg import {', '.join(short)}")
    if "NDArray" in words:
        imports.insert(0, "from numpy.typing import NDArray")
    if numbers:
        imports.insert(0, f"from numpy import {', '.join(numbers)}")
    if "Annotated" in words:
        imports.insert(0, "from typing import Annotated")

    names = [aliases.get(name, name.split("/")[-1]) for name in outside]
    if len({*own, *names}) < len(own) + len(names):
        raise ValueError(f"two classes have the same name: {sorted([*own, *names])}")

    header = [f"# Generated by tools/update_interfaces.py from {source}.", *imports]
    return "\n".join(header) + f"\n\n\n{body}\n"


def main() -> None:
    for directory in (LICENSES, *(p for p in OUTPUT.iterdir() if p.is_dir() and p.name != "rclpy")):
        shutil.rmtree(directory)
    LICENSES.mkdir()
    for repository, packages in PACKAGES.items():
        interfaces: dict[str, Versions] = {}
        # The latest comes first, for the order of the classes.
        for distro, ref in reversed([*zip(DISTROS, VERSIONS.get(repository, DISTROS))]):
            found, license_text = download(repository, ref)
            for name, specs in found.items():
                interfaces.setdefault(name, {})[distro] = specs
            if distro == DISTROS[-1]:
                license_file = LICENSES / f"{repository.split('/')[1]}.txt"
                license_file.write_text(license_text, "utf-8", newline="\n")
        interfaces = {
            name: {distro: versions[distro] for distro in DISTROS if distro in versions}
            for name, versions in interfaces.items()
        }
        for package in packages:
            (OUTPUT / package).mkdir()
            (OUTPUT / package / "__init__.py").touch()
            for kind in ("msg", "srv", "action"):
                prefix = f"{package}/{kind}/"
                own = {name: v for name, v in interfaces.items() if name.startswith(prefix)}
                if own:
                    text = module_code(own, f"https://github.com/{repository}")
                    (OUTPUT / package / f"{kind}.py").write_text(text, "utf-8", newline="\n")


if __name__ == "__main__":
    main()
