"""rclpy-style API for talking to ROS 2 nodes without a ROS installation.

The packages in here are laid out like those of ROS 2: ``rclpy`` and one for each
message package. The latter are generated from the official ``.msg`` files.

Not affiliated with or endorsed by the ROS project. Only a subset of rclpy is
implemented; see the README for the list.
"""

from .rclpy.message import Message

__version__ = "0.4.0"

__all__ = ["Message"]
