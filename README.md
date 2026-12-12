# rclpy-compat

Talk to ROS 2 nodes from plain Python, with an API modelled on `rclpy`.

- **No ROS installation needed.** `pip install` is all it takes, on Windows, macOS and Linux.
- **Direct DDS communication** through [Cyclone DDS](https://cyclonedds.io). No bridge or extra process on the ROS side.
- **A subset of rclpy, not a full replacement.** This is an unofficial project, not affiliated with or endorsed by the ROS project.

> **Pre-alpha.** The API may still change.

## Supported API

| Area | Available |
|---|---|
| Top level | `init`, `shutdown`, `try_shutdown`, `ok`, `spin`, `spin_once`, `create_node` |
| `Node` | `create_publisher`, `create_subscription`, `create_timer`, the matching `destroy_*`, `get_logger`, `get_clock`, names and namespaces |
| `QoSProfile` | `depth`, `history`, `reliability`, `durability`, and the presets such as `qos_profile_sensor_data` |
| Executors | `SingleThreadedExecutor` |
| Messages | The official packages, under `rclpy_compat.msgs`; your own, as classes; `serialize_message`, `deserialize_message` |

**Not available yet:** services, parameters, showing up in `ros2 node list`, actions, lifecycle nodes,
`--ros-args` remapping, simulated time. Topics do show up in `ros2 topic list`.

## Install

```
pip install rclpy-compat
```

Python 3.11 to 3.13. Python 3.14 has to wait for Cyclone DDS wheels.

## Use

Change the imports; the rest looks like ordinary rclpy code.

```python
import rclpy_compat as rclpy
from rclpy_compat.node import Node
from rclpy_compat.msgs.std_msgs.msg import String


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
    rclpy.try_shutdown()
```

Then, on the ROS 2 machine:

```
ros2 topic pub /chatter std_msgs/msg/String "{data: hello}"
```

[examples/](https://github.com/sotanakamura/rclpy-compat/tree/main/examples) has a complete talker and listener.

### Messages

The official interface packages (`std_msgs`, `geometry_msgs`, `sensor_msgs`, `nav_msgs`, `tf2_msgs`, ...) are bundled.
Fields have the same Python types as in rclpy: `array.array` for `T[]` of numbers, `numpy.ndarray` for `T[N]` of
numbers. Images and point clouds can be assigned from NumPy arrays or `bytes`, and are copied as one block.

Values are checked when you publish, not when you assign them as in rclpy: the error then names the field, e.g.
`Image.height: ...`. Misspelled field names fail right away.

#### Your own messages

Write them as classes, with the same fields in the same order as on the ROS 2 side. `__ros_type__` is the name that
`ros2 topic list -t` shows.

```python
from typing import Annotated

from rclpy_compat.msgs import Array, FixedArray, Message, uint8
from rclpy_compat.msgs.std_msgs.msg import Header


class Motor(Message):
    __ros_type__ = "my_robot_msgs/msg/Motor"

    STOPPED = 0  # without an annotation: a constant

    header: Header
    id: uint8 = 1  # the default; without one, fields start as zero or empty
    currents: Annotated[FixedArray, "float32[3]"]
    history: Annotated[Array, "float32[]"]
    notes: list[str]


msg = Motor(history=[1.0, 2.0])
```

| `.msg` | Python |
|---|---|
| `int8` ... `uint64`, `float32`, `float64`, `byte` | the same name, from `rclpy_compat.msgs` |
| `bool`, `string` | `bool`, `str` |
| `float32[]`, `float32[<=3]` | `Annotated[Array, "float32[]"]`, `Annotated[Array, "float32[<=3]"]` |
| `float32[3]` | `Annotated[FixedArray, "float32[3]"]` |
| `string[]`, `Motor[]` | `list[str]`, `list[Motor]` |
| `string<=3`, `string[3]` | `Annotated[str, "string<=3"]`, `Annotated[list[str], "string[3]"]` |

`wstring` fields are not supported.

## Settings

| Environment variable | Meaning |
|---|---|
| `ROS_DOMAIN_ID` | DDS domain, as in ROS 2. Default 0. |
| `ROS_DISTRO` | The release on the ROS side: `humble`, `jazzy` or `lyrical` (default). Matters for the few messages that changed between releases, e.g. `sensor_msgs/Range`. |
| `CYCLONEDDS_URI` | Cyclone DDS configuration, e.g. to list peers when multicast is blocked. |

## No messages arriving?

1. **Domain.** `ROS_DOMAIN_ID` must be the same on both sides, and `ROS_LOCALHOST_ONLY` must not be set on the ROS side.
2. **Firewall.** Allow Python to receive UDP on ports 7400 and up. Windows blocks this on public networks by default.
3. **QoS.** Many sensor topics are best effort; subscribe with `qos_profile_sensor_data`. A mismatch is logged as a warning while spinning.
4. **Multicast.** Many Wi-Fi networks, and WSL2 or Docker with NAT, drop it. Name the other machine explicitly:

   ```powershell
   $env:CYCLONEDDS_URI = '<CycloneDDS><Domain><Discovery><Peers><Peer Address="192.168.1.20"/></Peers><ParticipantIndex>auto</ParticipantIndex></Discovery></Domain></CycloneDDS>'
   ```

## Development

```
pip install -e .[dev]
pytest
```

The tests marked `ros` talk to a real ROS 2 in Docker. They run in CI, and locally on Linux with
`RCLPY_COMPAT_ROS_DISTRO=lyrical pytest -m ros`.

`python tools/update_interfaces.py` regenerates the bundled message classes from the ROS 2 repositories.

## License

MIT. The message classes in `src/rclpy_compat/msgs` are generated from the interface definitions of the ROS 2
project, which have their own licenses, Apache-2.0 or BSD-3-Clause; see [licenses/](https://github.com/sotanakamura/rclpy-compat/tree/main/licenses).
