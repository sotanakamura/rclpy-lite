"""Parameters, with the services through which ``ros2 param`` and other nodes reach them."""

from __future__ import annotations

from enum import Enum
from typing import TYPE_CHECKING, Any, Callable

import numpy as np

from ..rcl_interfaces import msg, srv

if TYPE_CHECKING:
    from .node import Node


class Parameter:
    class Type(Enum):
        NOT_SET = 0
        BOOL = 1
        INTEGER = 2
        DOUBLE = 3
        STRING = 4
        BYTE_ARRAY = 5
        BOOL_ARRAY = 6
        INTEGER_ARRAY = 7
        DOUBLE_ARRAY = 8
        STRING_ARRAY = 9

    def __init__(self, name: str, type_: Type | None = None, value: Any = None) -> None:
        self.name = name
        self.type_ = type_ or _type_of(value)
        self.value = value

    def __repr__(self) -> str:
        return f"Parameter({self.name!r}, {self.type_}, {self.value!r})"

    def get_parameter_value(self) -> msg.ParameterValue:
        result = msg.ParameterValue(type=self.type_.value)
        if self.type_ != Parameter.Type.NOT_SET:
            setattr(result, _field(self.type_), self.value)
        return result

    def to_parameter_msg(self) -> msg.Parameter:
        return msg.Parameter(name=self.name, value=self.get_parameter_value())

    @staticmethod
    def from_parameter_msg(message: msg.Parameter) -> Parameter:
        type_ = Parameter.Type(message.value.type)
        value = None
        if type_ != Parameter.Type.NOT_SET:
            value = getattr(message.value, _field(type_))
        if isinstance(value, np.ndarray):
            value = value.tolist()
        return Parameter(message.name, type_, value)


def _field(type_: Parameter.Type) -> str:
    return f"{type_.name.lower()}_value"  # such as double_array_value


def _type_of(value: Any) -> Parameter.Type:
    if value is None:
        return Parameter.Type.NOT_SET
    names = {bool: "BOOL", int: "INTEGER", float: "DOUBLE", str: "STRING"}
    if type(value) in names:
        return Parameter.Type[names[type(value)]]
    if isinstance(value, (list, tuple)):
        types = {type(item) for item in value}
        if types <= {bytes}:  # also if empty, as in rclpy
            return Parameter.Type.BYTE_ARRAY
        if len(types) == 1 and types <= set(names):
            return Parameter.Type[f"{names[types.pop()]}_ARRAY"]
    raise TypeError(
        f"a parameter is a bool, int, float or str, or a list of one of them, not {value!r}"
    )


class Parameters:
    """The parameters of a node."""

    def __init__(self, node: Node) -> None:
        self._node = node
        self.values: dict[str, Parameter] = {}
        self._descriptors: dict[str, msg.ParameterDescriptor] = {}
        self.callbacks: list[Callable[[list[Parameter]], msg.SetParametersResult]] = []

    def declare(
        self, name: str, value: Any, descriptor: msg.ParameterDescriptor | None
    ) -> Parameter:
        if name in self.values:
            raise ValueError(f"parameter {name!r} is already declared")
        parameter = Parameter(name, value=value)
        if not self.values:
            self._create_services()
        self.values[name] = parameter
        self._descriptors[name] = descriptor or msg.ParameterDescriptor()
        self._descriptors[name].name = name
        return parameter

    def set(self, parameters: list[Parameter]) -> msg.SetParametersResult:
        """Set all of them, or none if there is something wrong."""
        for parameter in parameters:
            if reason := self._problem(parameter):
                return msg.SetParametersResult(successful=False, reason=reason)
        for callback in self.callbacks:
            result = callback(parameters)
            if not result.successful:
                return result
        self.values.update({parameter.name: parameter for parameter in parameters})
        return msg.SetParametersResult(successful=True)

    def _problem(self, parameter: Parameter) -> str:
        name, value = parameter.name, parameter.value
        if name not in self.values:
            return f"{name} is not declared"
        descriptor, old_type = self._descriptors[name], self.values[name].type_
        if descriptor.read_only:
            return f"{name} is read-only"
        if parameter.type_ != old_type and not descriptor.dynamic_typing:
            return f"{name} must be {old_type.name}, not {parameter.type_.name}"
        for limits in (*descriptor.integer_range, *descriptor.floating_point_range):
            if not limits.from_value <= value <= limits.to_value:
                return f"{name} must be from {limits.from_value} to {limits.to_value}"
        return ""

    def _describe(self, name: str) -> msg.ParameterDescriptor:
        if name not in self.values:
            return msg.ParameterDescriptor(name=name)
        self._descriptors[name].type = self.values[name].type_.value
        return self._descriptors[name]

    def _create_services(self) -> None:
        def create(srv_type: Any, name: str, callback: Callable[[Any, Any], Any]) -> None:
            self._node.create_service(srv_type, f"{self._node.get_name()}/{name}", callback)

        create(srv.GetParameters, "get_parameters", self._on_get)
        create(srv.GetParameterTypes, "get_parameter_types", self._on_get_types)
        create(srv.SetParameters, "set_parameters", self._on_set)
        create(srv.SetParametersAtomically, "set_parameters_atomically", self._on_set_atomically)
        create(srv.DescribeParameters, "describe_parameters", self._on_describe)
        create(srv.ListParameters, "list_parameters", self._on_list)

    def _on_get(self, request: Any, response: Any) -> Any:
        found = [self.values.get(name, Parameter(name)) for name in request.names]
        response.values = [parameter.get_parameter_value() for parameter in found]
        return response

    def _on_get_types(self, request: Any, response: Any) -> Any:
        found = [self.values.get(name, Parameter(name)) for name in request.names]
        response.types = [parameter.type_.value for parameter in found]
        return response

    def _on_set(self, request: Any, response: Any) -> Any:
        response.results = [
            self.set([Parameter.from_parameter_msg(message)]) for message in request.parameters
        ]
        return response

    def _on_set_atomically(self, request: Any, response: Any) -> Any:
        response.result = self.set([Parameter.from_parameter_msg(m) for m in request.parameters])
        return response

    def _on_describe(self, request: Any, response: Any) -> Any:
        response.descriptors = [self._describe(name) for name in request.names]
        return response

    def _on_list(self, request: Any, response: Any) -> Any:
        """The depth in the request is ignored."""
        names = [
            name
            for name in self.values
            if not request.prefixes or any(f"{name}.".startswith(f"{p}.") for p in request.prefixes)
        ]
        response.result.names = names
        response.result.prefixes = sorted({n.rpartition(".")[0] for n in names if "." in n})
        return response
