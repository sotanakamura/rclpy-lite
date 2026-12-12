"""ROS 2 interfaces: ``from rclpy_compat.msgs.std_msgs.msg import String``.

The classes were generated from the official ``.msg`` and ``.srv`` files. They
live in this namespace so that they cannot clash with the packages of a real
ROS 2 installation.

A few messages differ between ROS 2 distributions (``sensor_msgs/msg/Range``,
for example). Set the ``ROS_DISTRO`` environment variable to the distribution
you are talking to; the default is ``lyrical``.

To write your own messages, inherit from :class:`Message`, like the classes in
these modules do.
"""

from .._rosidl.message import (
    Array,
    FixedArray,
    Message,
    byte,
    float32,
    float64,
    int8,
    int16,
    int32,
    int64,
    uint8,
    uint16,
    uint32,
    uint64,
)

__all__ = [
    "Array",
    "FixedArray",
    "Message",
    "byte",
    "float32",
    "float64",
    "int16",
    "int32",
    "int64",
    "int8",
    "uint16",
    "uint32",
    "uint64",
    "uint8",
]
