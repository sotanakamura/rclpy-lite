"""rclpy-style API for talking to ROS 2 nodes without a ROS installation.

The packages in here are laid out like those of ROS 2: ``rclpy`` and one for each
message package. The latter are generated from the official ``.msg`` files.

Not affiliated with or endorsed by the ROS project. Only a subset of rclpy is
implemented; see the README for the list.
"""

from typing import Literal

from .rclpy.message import Message

# The ROS 2 release of the other side, for the messages that differ between them.
# To change it, do so before importing any message.
ROS_DISTRO: Literal["humble", "jazzy", "lyrical"] = "lyrical"

__version__ = "0.5.1"

__all__ = ["ROS_DISTRO", "Message"]
