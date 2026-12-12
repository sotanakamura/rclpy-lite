"""The ROS 2 distribution whose message versions are used."""

import os

DISTRO = os.environ.get("ROS_DISTRO", "").strip().lower()
