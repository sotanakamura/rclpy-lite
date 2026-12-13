# rclpy-lite

Talk to ROS 2 nodes from plain Python, with an API modelled on `rclpy`.

- **No ROS installation needed.** `pip install` is all it takes, on Windows, macOS and Linux.
- **Direct DDS communication** through [Cyclone DDS](https://cyclonedds.io). No bridge or extra process on the ROS side.
- **Works with Humble, Jazzy and Lyrical.** There is nothing to set; CI tests all three.
- **Topics only.** Services and actions are not supported.
- **A subset of rclpy, not a full replacement.** This is an unofficial project, not affiliated with or endorsed by the ROS project.

> **Pre-alpha.** The API may still change.

## Supported API

| Area | Available |
|---|---|
| Top level | `init`, `shutdown`, `ok`, `spin`, `spin_once` |
| `Node` | `create_publisher`, `create_subscription`, `create_timer`, the matching `destroy_*`, `get_logger` (a standard `logging.Logger`), `get_clock().now().to_msg()` |
| `QoSProfile` | `depth`, `history`, `reliability`, `durability`, and the preset `qos_profile_sensor_data` |
| Messages | The official packages below; your own, as classes; `serialize_message`, `deserialize_message` |

**Not available:** services, actions, parameters, executors, lifecycle nodes,
`--ros-args` remapping, namespaces, simulated time. Nodes and topics do show up in `ros2 node list`,
`ros2 topic list` and `rqt_graph`.

Call `shutdown` from the thread that spins. Publishing from other threads is fine.

The bundled messages are those of Lyrical. All of them also work with Jazzy and Humble, except for a few that do not exist
there yet, such as `nav_msgs/Trajectory` in Humble. `geometry_msgs/Pose2D`, which Lyrical has dropped, is not bundled.

`sensor_msgs/Range` has no `variance` in Humble. Sending it works, but to receive it from Humble, use this class instead:

```python
class Range(Message):
    __ros_type__ = "sensor_msgs/msg/Range"

    header: Header
    radiation_type: uint8
    field_of_view: float32
    min_range: float32
    max_range: float32
    range: float32
```

## Install

```
pip install rclpy-lite
```

Python 3.11 to 3.13. Python 3.14 has to wait for Cyclone DDS wheels.

## Use

Put `rclpy_lite.` in front of the packages you import; the rest looks like ordinary rclpy code.

```python
from rclpy_lite import rclpy
from rclpy_lite.rclpy.node import Node
from rclpy_lite.std_msgs.msg import String


class Listener(Node):
    def __init__(self):
        super().__init__("listener")
        self.create_subscription(String, "chatter", self.on_message, 10)

    def on_message(self, msg):
        self.get_logger().info(f"I heard: {msg.data}")


rclpy.init()
try:
    rclpy.spin(Listener())
except KeyboardInterrupt:
    pass
finally:
    rclpy.shutdown()
```

Then, on the ROS 2 machine:

```
ros2 topic pub /chatter std_msgs/msg/String "{data: hello}"
```

[examples/](https://github.com/sotanakamura/rclpy-lite/tree/main/examples) has a complete talker and listener.

### Messages

These packages are bundled: `builtin_interfaces`, `diagnostic_msgs`, `geometry_msgs`, `nav_msgs`, `rcl_interfaces`,
`rosgraph_msgs`, `sensor_msgs`, `shape_msgs`, `std_msgs`, `stereo_msgs`, `tf2_msgs`, `trajectory_msgs` and
`visualization_msgs`.

Arrays of numbers are NumPy arrays, of one dimension, when you receive them. You can assign NumPy arrays of any shape,
lists or `bytes`: `Image(data=frame)` works with an OpenCV frame.

Misspelled field names fail right away. Values are checked only roughly, when you publish: a number that is out of range
is an error, but an integer NumPy array is converted as NumPy does it, so 256 becomes 0 in a `uint8[]`. The maximum
lengths in types such as `string<=3` are not checked.

#### Your own messages

Write them as classes, with the same fields in the same order as on the ROS 2 side. Put them in `my_robot_msgs/msg.py`:
the folder is the name of the ROS package, so that the class `Motor` becomes `my_robot_msgs/msg/Motor`.

```python
from typing import Annotated

from numpy import float32, uint8
from numpy.typing import NDArray
from rclpy_lite import Message
from rclpy_lite.std_msgs.msg import Header


class Motor(Message):
    STOPPED = 0  # without an annotation: a constant

    header: Header
    id: uint8 = 1  # the default; without one, fields start as zero or empty
    currents: Annotated[NDArray[float32], 3]
    history: NDArray[float32]
    notes: list[str]
```

```python
from my_robot_msgs.msg import Motor

msg = Motor(history=[1.0, 2.0])
```

To define a message elsewhere, such as in a script, add `__ros_type__ = "my_robot_msgs/msg/Motor"` to the class.

| `.msg` | Python |
|---|---|
| `int8` ... `uint64`, `float32`, `float64` | the same name, from `numpy` |
| `bool`, `string`, `byte` | `bool`, `str`, `bytes` |
| `float32[]`, `string[]`, `Motor[]` | `NDArray[float32]`, `list[str]`, `list[Motor]` |
| `float32[3]`, `string[3]` | `Annotated[NDArray[float32], 3]`, `Annotated[list[str], 3]` |
| `float32[<=3]`, `string<=3` | `Annotated[NDArray[float32], "<=3"]`, `Annotated[str, "<=3"]` |

`wstring` fields are not supported.

## Settings

| Environment variable | Meaning |
|---|---|
| `ROS_DOMAIN_ID` | DDS domain, as in ROS 2. Default 0. |
| `ROS_STATIC_PEERS` | Addresses of other machines, separated by `;`, as in ROS 2. For networks that block multicast. |
| `CYCLONEDDS_URI` | Cyclone DDS configuration, for everything else. |

## No messages arriving?

1. **Domain.** `ROS_DOMAIN_ID` must be the same on both sides, and `ROS_LOCALHOST_ONLY` must not be set on the ROS side.
2. **Firewall.** Allow Python to receive UDP on ports 7400 and up. Windows blocks this on public networks by default.
3. **QoS.** Many sensor topics are best effort; subscribe with `qos_profile_sensor_data`. A mismatch is logged as a warning while spinning.
4. **Multicast.** Many Wi-Fi networks, and WSL2 or Docker with NAT, drop it. Name the other machine explicitly:

   ```powershell
   $env:ROS_STATIC_PEERS = "192.168.1.20"
   ```

   If the other side runs `rclpy-lite` too, set it there as well.

## Development

```
pip install -e .[dev]
pytest
```

The tests marked `ros` talk to a real ROS 2 in Docker. They run in CI, and locally on Linux.

`python tools/update_interfaces.py` regenerates the bundled message classes from the ROS 2 repositories.

## License

MIT. The message classes in `src/rclpy_lite`, outside of `rclpy`, are generated from the interface definitions of the ROS 2
project, which have their own licenses, Apache-2.0 or BSD-3-Clause; see [licenses/](https://github.com/sotanakamura/rclpy-lite/tree/main/licenses).
