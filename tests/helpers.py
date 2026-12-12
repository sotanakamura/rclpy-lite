"""Builds message classes from .msg text, with the code generator."""

import sys
from pathlib import Path

from rclpy_compat import msgs

sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))

from msg_parser import parse_message  # noqa: E402
from update_interfaces import class_lines  # noqa: E402


def message_from_text(type_name, text, *nested):
    code = "from typing import Annotated\n"
    code += "\n".join(class_lines(parse_message(type_name, text)))
    namespace = {name: getattr(msgs, name) for name in msgs.__all__}
    namespace |= {"__name__": __name__, **{cls.__name__: cls for cls in nested}}
    exec(code, namespace)
    return namespace[type_name.split("/")[-1]]
