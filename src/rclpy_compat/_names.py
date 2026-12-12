"""ROS 2 name rules and their mapping to DDS names."""

import re

from .exceptions import (
    InvalidNamespaceException,
    InvalidNodeNameException,
    InvalidTopicNameException,
)

_TOKEN = r"[A-Za-z_][A-Za-z0-9_]*"
_NODE_NAME = re.compile(_TOKEN)
_ABSOLUTE_NAME = re.compile(rf"(/{_TOKEN})+")


def validate_node_name(name: str) -> str:
    if not _NODE_NAME.fullmatch(name):
        raise InvalidNodeNameException(
            f"Invalid node name {name!r}: use letters, digits and underscores, "
            "not starting with a digit"
        )
    return name


def normalize_namespace(namespace: str | None) -> str:
    """Return an absolute namespace; the root namespace is ``/``."""
    if not namespace or namespace == "/":
        return "/"
    if not namespace.startswith("/"):
        namespace = "/" + namespace
    if not _ABSOLUTE_NAME.fullmatch(namespace):
        raise InvalidNamespaceException(f"Invalid namespace {namespace!r}")
    return namespace


def join(namespace: str, name: str) -> str:
    return f"/{name}" if namespace == "/" else f"{namespace}/{name}"


def expand_topic_name(topic: str, node_name: str, namespace: str) -> str:
    """Resolve a relative, absolute or private (``~``) name to an absolute one."""
    if topic == "~" or topic.startswith("~/"):
        expanded = join(namespace, node_name) + topic[1:]
    elif topic.startswith("/"):
        expanded = topic
    else:
        expanded = join(namespace, topic)
    if not _ABSOLUTE_NAME.fullmatch(expanded):
        raise InvalidTopicNameException(f"Invalid topic name {topic!r}")
    return expanded


def dds_topic_name(topic: str) -> str:
    """``/chatter`` -> ``rt/chatter``"""
    return "rt" + topic


def dds_type_name(ros_type: str) -> str:
    """``std_msgs/msg/String`` -> ``std_msgs::msg::dds_::String_``"""
    package, kind, name = ros_type.split("/")
    return f"{package}::{kind}::dds_::{name}_"
