"""rclpy-style API for talking to ROS 2 nodes without a ROS installation.

Not affiliated with or endorsed by the ROS project. Only a subset of rclpy is
implemented; see the README for the list.
"""

from ._runtime import init, ok, shutdown, spin, spin_once

__version__ = "0.0.1"

__all__ = ["init", "ok", "shutdown", "spin", "spin_once"]
