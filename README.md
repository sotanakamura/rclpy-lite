# rclpy-lite

Write `rclpy` code on a computer without ROS, and talk to real ROS 2 nodes.

```python
from rclpy_lite import rclpy                # instead of: import rclpy
from rclpy_lite.rclpy.node import Node      # instead of: from rclpy.node import Node
from rclpy_lite.std_msgs.msg import String  # instead of: from std_msgs.msg import String

rclpy.init()
node = Node("listener")
node.create_subscription(String, "chatter", lambda msg: print(msg.data), 10)
rclpy.spin(node)
```

- **The rclpy you know.** Nodes, callbacks and `spin` look the same; only the imports get a prefix.
- **Completion in your editor.** Messages are ordinary Python classes, so it suggests their fields and jumps to their
  definitions. Those of MoveIt, Nav2 and ros2_control are [included](#messages).
- **Only `pip install`.** On Windows, macOS and Linux, with no ROS, no build step and no bridge. It speaks DDS directly,
  through [Cyclone DDS](https://cyclonedds.io), and depends only on `cyclonedds` and `numpy`.
- **Topics, services, parameters and actions.** Topics work with the default settings of ROS 2, the others need
  [one setting on the ROS side](#services-parameters-and-actions).
- **Humble, Jazzy and Lyrical.** CI tests against all three. [One line](#jazzy-and-humble) selects the message
  definitions.

It is a subset of rclpy, not a full replacement. This is an unofficial project, not affiliated with or endorsed by the
ROS project.

> **Pre-alpha.** The API may still change.

## Supported API

| Area | Available |
|---|---|
| Top level | `init`, `shutdown`, `ok`, `spin`, `spin_once`, `spin_until_future_complete` |
| `Node` | `create_publisher`, `create_subscription`, `create_timer`, `create_service`, `create_client`, the matching `destroy_*`, `get_logger` (a standard `logging.Logger`), `get_clock().now().to_msg()` |
| Parameters | `declare_parameter`, `has_parameter`, `get_parameter`, `set_parameters`, `add_on_set_parameters_callback` |
| Clients | `wait_for_service`, `service_is_ready`, `call_async` |
| Actions | `ActionServer` and `ActionClient`, with feedback and canceling |
| `QoSProfile` | `depth`, `history`, `reliability`, `durability`, and the preset `qos_profile_sensor_data` |
| Messages | The official packages below; your own, as classes; `serialize_message`, `deserialize_message` |

**Not available:** executors, callback groups, `async` callbacks, lifecycle nodes, parameter files,
`--ros-args` remapping, namespaces, simulated time. Nodes and topics do show up in `ros2 node list`,
`ros2 topic list` and `rqt_graph`.

Call `shutdown` from the thread that spins. Publishing from other threads is fine.

### Services, parameters and actions

These work only with nodes that use Cyclone DDS too. ROS 2 uses Fast DDS by default, which numbers the requests in a way
that Cyclone DDS cannot read. So install the other one on the ROS 2 machine, and select it wherever you start nodes or
use the `ros2` command:

```
sudo apt install ros-$ROS_DISTRO-rmw-cyclonedds-cpp
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 daemon stop
```

Otherwise `wait_for_service` and `call_async` fail with a message that says so, and your services log a warning and
ignore the request. Topics work either way.

Some things differ from rclpy:

- The `execute_callback` of an `ActionServer` runs in a thread of its own. It may sleep, and sees
  `goal_handle.is_cancel_requested` without any executor.
- `spin_until_future_complete` also works inside a callback.
- The services for `ros2 param` appear with the first `declare_parameter`. Parameters always start with the value in the
  code. Changes are not announced on `/parameter_events`, and the `step` of a range is not checked.
- `get_parameter` raises a `KeyError` if the parameter is not declared.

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

[examples/](https://github.com/sotanakamura/rclpy-lite/tree/main/examples) has a complete talker and listener, and the same for services and actions.

### Messages

These packages are bundled, with their services and actions.

Of ROS 2 itself: `action_msgs`, `builtin_interfaces`, `diagnostic_msgs`,
`example_interfaces`, `geometry_msgs`, `lifecycle_msgs`, `nav_msgs`, `rcl_interfaces`, `rosgraph_msgs`, `sensor_msgs`, `shape_msgs`,
`std_msgs`, `std_srvs`, `stereo_msgs`, `tf2_msgs`, `trajectory_msgs`, `unique_identifier_msgs` and `visualization_msgs`.

Of other projects: `moveit_msgs`, `object_recognition_msgs` and `octomap_msgs` (MoveIt), `control_msgs` and
`controller_manager_msgs` (ros2_control), `nav2_msgs` and `geographic_msgs` (Nav2), `ackermann_msgs` and `vision_msgs`.

Arrays of numbers are NumPy arrays, of one dimension, when you receive them. You can assign NumPy arrays of any shape,
lists or `bytes`: `Image(data=frame)` works with an OpenCV frame.

Misspelled field names fail right away. Values are checked only roughly, when you publish: a number that is out of range
is an error, but an integer NumPy array is converted as NumPy does it, so 256 becomes 0 in a `uint8[]`. The maximum
lengths in types such as `string<=3` are not checked.

#### Jazzy and Humble

Some messages differ between the ROS 2 releases, especially those of MoveIt, Nav2 and ros2_control. The default is
Lyrical. If the other side runs Jazzy or Humble, say so before the other imports:

```python
import rclpy_lite

rclpy_lite.ROS_DISTRO = "jazzy"

from rclpy_lite import rclpy
from rclpy_lite.moveit_msgs.action import MoveGroup
```

The environment variable `ROS_DISTRO` is not used, since it names the release on your own machine.

With the wrong setting there may be no error, but fields that have the values of others. The classes show what differs:

```python
class Range(Message):
    ...
    range: float32
    if ROS_DISTRO != "humble":
        variance: float32
```

Editors suggest the fields of all releases; those that yours does not have are an error when you use them.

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

Services go into `my_robot_msgs/srv.py`, and actions into `my_robot_msgs/action.py`, with the classes `Goal`, `Result` and
`Feedback`:

```python
class SetSpeed:
    class Request(Message):
        speed: float32

    class Response(Message):
        success: bool
```

Elsewhere, the type names are `"my_robot_msgs/srv/SetSpeed_Request"`, `"my_robot_msgs/action/Drive_Goal"` and so on.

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

The tests marked `ros` talk to a real ROS 2 in Docker. They run in CI, and locally on Linux with the image that
[test.yml](https://github.com/sotanakamura/rclpy-lite/blob/main/.github/workflows/test.yml) builds.

`python tools/update_interfaces.py` regenerates the bundled message classes from the repositories that it lists.

## License

MIT. The message classes in `src/rclpy_lite`, outside of `rclpy`, are generated from the interface definitions of ROS 2 and
the other projects named above, which have their own licenses, Apache-2.0 or BSD-3-Clause; see [licenses/](https://github.com/sotanakamura/rclpy-lite/tree/main/licenses).
