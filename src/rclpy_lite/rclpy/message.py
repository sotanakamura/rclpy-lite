"""The base class of messages. The annotations of a class say what goes over the wire:

    # my_robot_msgs/msg.py
    class Motor(Message):
        id: uint8                                # from numpy
        label: str
        history: NDArray[float32]                # float32[]
        currents: Annotated[NDArray[float32], 3]  # float32[3]
        notes: Annotated[list[str], "<=5"]       # string[<=5]
"""

import copy
from functools import lru_cache
from typing import (
    Annotated,
    Any,
    NamedTuple,
    dataclass_transform,
    get_args,
    get_origin,
    get_type_hints,
)

import numpy as np
from numpy.typing import NDArray

# How the struct module calls the types of single values.
FORMATS = {
    bool: "?", bytes: "c", np.float32: "f", np.float64: "d",
    np.int8: "b", np.int16: "h", np.int32: "i", np.int64: "q",
    np.uint8: "B", np.uint16: "H", np.uint32: "I", np.uint64: "Q",
}  # fmt: skip


@dataclass_transform(kw_only_default=True)  # lets editors complete Motor(id=...)
class Message:
    """Fields that are not given start as zero, empty, or the default in the class."""

    __ros_type__ = ""  # e.g. "std_msgs/msg/String"

    def __init_subclass__(cls) -> None:
        """Derive the type name from the module: my_robot_msgs.msg -> my_robot_msgs/msg/Motor

        The parts of services and actions are nested classes: std_srvs/srv/SetBool_Request.
        """
        path = cls.__module__.split(".")
        if "__ros_type__" in vars(cls):
            return
        if len(path) > 1 and path[-1] in ("msg", "srv", "action"):
            cls.__ros_type__ = f"{path[-2]}/{path[-1]}/{cls.__qualname__.replace('.', '_')}"
        elif not cls.__ros_type__:
            raise TypeError(
                f"Move {cls.__name__} to <package>/msg.py, or give it a type name: "
                f'__ros_type__ = "<package>/msg/{cls.__name__}"'
            )

    def __init__(self, **values: Any) -> None:
        for name, field in fields(type(self)).items():
            if name not in values:
                default = getattr(type(self), name, None)
                values[name] = _zero(field) if default is None else copy.deepcopy(default)
        for name, value in values.items():
            setattr(self, name, value)

    def __setattr__(self, name: str, value: Any) -> None:
        if name not in fields(type(self)):
            raise AttributeError(f"{type(self).__name__} has no field {name!r}")
        super().__setattr__(name, value)

    def __repr__(self) -> str:
        values = ", ".join(f"{name}={value!r}" for name, value in vars(self).items())
        return f"{type(self).__name__}({values})"

    def __eq__(self, other: object) -> bool:
        return type(self) is type(other) and all(
            np.array_equal(value, getattr(other, name)) for name, value in vars(self).items()
        )


class Field(NamedTuple):
    type: Any  # a key of FORMATS, str, or a message class; of the elements, for an array
    is_array: bool = False
    size: int = 0  # of T[N]
    bound: int = 0  # of T[<=N]
    string_bound: int = 0


@lru_cache(maxsize=None)
def fields(cls: type) -> dict[str, Field]:
    """The fields of a message class, by name."""
    result = {n: _field(t) for n, t in get_type_hints(cls, include_extras=True).items()}
    for name, field in result.items():
        if field.type not in FORMATS and field.type is not str and not is_message(field.type):
            raise TypeError(f"{cls.__name__}.{name}: use int32, float64, ... not {field.type}")
    # ROS 2 gives messages without fields this one.
    return result or {"structure_needs_at_least_one_member": Field(np.uint8)}


def is_message(t: Any) -> bool:
    return isinstance(t, type) and issubclass(t, Message)


def _field(annotation: Any) -> Field:
    size = bound = 0
    if get_origin(annotation) is Annotated:
        annotation, length = get_args(annotation)
        if isinstance(length, int):
            size = length
        else:
            bound = int(length.removeprefix("<="))
    if get_origin(annotation) in (NDArray, np.ndarray):  # depends on the version of numpy
        while args := get_args(annotation):
            annotation = args[-1]
        return Field(annotation, True, size, bound)
    if get_origin(annotation) is list:
        item = _field(get_args(annotation)[0])
        return Field(item.type, True, size, bound, item.string_bound)
    return Field(annotation, string_bound=bound)


def _zero(field: Field) -> Any:
    is_number = issubclass(field.type, np.number)
    if field.is_array:
        if is_number:
            return np.zeros(field.size, field.type)
        return [_zero(Field(field.type)) for _ in range(field.size)]
    if is_number:
        return field.type(0).item()
    return b"\0" if field.type is bytes else field.type()
