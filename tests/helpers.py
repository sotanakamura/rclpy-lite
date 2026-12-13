"""Builds message classes from .msg text, with the code generator."""

import sys
from pathlib import Path

import numpy as np
from numpy.typing import NDArray

from rclpy_lite import Message

sys.path.insert(0, str(Path(__file__).parents[1] / "tools"))

from msg_parser import FLOATS, INTEGERS, parse_message  # noqa: E402
from update_interfaces import class_lines  # noqa: E402


def message_from_text(type_name, text, *nested):
    code = "from typing import Annotated\n"
    code += "\n".join(class_lines({"lyrical": parse_message(type_name, text)}))
    namespace = {name: getattr(np, name) for name in (*INTEGERS, *FLOATS)}
    module = ".".join(type_name.split("/")[:2])
    namespace |= {"__name__": module, "Message": Message, "NDArray": NDArray}
    namespace |= {cls.__name__: cls for cls in nested}
    exec(code, namespace)
    return namespace[type_name.split("/")[-1]]
