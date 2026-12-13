"""Interoperability with a real ROS 2, running in Docker on the host network."""

import os
import shutil
import subprocess
import sys
import time

import pytest

from rclpy_lite import rclpy
from rclpy_lite.control_msgs.msg import DynamicJointState, PidState
from rclpy_lite.diagnostic_msgs.msg import DiagnosticStatus
from rclpy_lite.example_interfaces.action import Fibonacci
from rclpy_lite.example_interfaces.srv import AddTwoInts
from rclpy_lite.geometry_msgs.msg import Twist
from rclpy_lite.moveit_msgs.msg import MotionPlanRequest, PlanningScene
from rclpy_lite.nav2_msgs.msg import Costmap
from rclpy_lite.sensor_msgs.msg import JointState, Range
from rclpy_lite.std_msgs.msg import String
from rclpy_lite.vision_msgs.msg import Detection3D, Detection3DArray
from rclpy_lite.rclpy.action import ActionClient, ActionServer
from rclpy_lite.rclpy.qos import qos_profile_sensor_data

DISTRO = os.environ.get("ROS_DISTRO") or "lyrical"

pytestmark = [
    pytest.mark.ros,
    pytest.mark.skipif(
        sys.platform != "linux" or not shutil.which("docker"), reason="needs Docker on Linux"
    ),
]


def ros2(*args, cyclone=False):
    """Uses the image that .github/workflows/test.yml builds."""
    rmw = "rmw_cyclonedds_cpp" if cyclone else "rmw_fastrtps_cpp"
    command = ["docker", "run", "--rm", "--init", "--network", "host", "-e", "ROS_DOMAIN_ID=87"]
    command += ["-e", f"RMW_IMPLEMENTATION={rmw}", f"ros-test:{DISTRO}"]
    command += ["timeout", "40", "ros2", *args]
    return subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)


def finish(process, node):
    """Keep our node running until the ros2 command ends; return its output."""
    deadline = time.monotonic() + 60
    while process.poll() is None and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    if process.poll() is None:
        process.kill()
    stdout, stderr = process.communicate()
    assert process.returncode == 0, stdout + stderr
    return stdout, stderr


@pytest.mark.parametrize(
    ("msg", "type_name", "expected"),
    [
        (String(data="from lite"), "std_msgs/msg/String", "data: from lite"),
        (JointState(name=["elbow"], position=[1.5]), "sensor_msgs/msg/JointState", "- elbow"),
        (Range(range=2.5), "sensor_msgs/msg/Range", "\nrange: 2.5"),
    ],
)
def test_ros2_topic_echo(node, msg, type_name, expected):
    publisher = node.create_publisher(type(msg), "to_ros", 10)
    node.create_timer(0.1, lambda: publisher.publish(msg))
    stdout, stderr = finish(ros2("topic", "echo", "--once", "/to_ros", type_name), node)
    assert expected in stdout
    assert "hash" not in stderr.lower()


@pytest.mark.parametrize(
    "msg, expected",
    [
        (DynamicJointState(joint_names=["elbow"]), "- elbow"),
        (Costmap(data=[7, 9]), "- 9"),
        (PlanningScene(name="kitchen", is_diff=True), "is_diff: true"),
        # These two differ between the distros.
        (MotionPlanRequest(max_cartesian_speed=2.5), "max_cartesian_speed: 2.5"),
        (PidState(output=2.5), "output: 2.5"),
        (Detection3DArray(detections=[Detection3D(id="cup")]), "id: cup"),
    ],
    ids=lambda value: type(value).__name__,
)
def test_messages_of_other_packages(node, msg, expected):
    """The last field shows that both sides agree on all the ones before."""
    publisher = node.create_publisher(type(msg), "other", 10)
    node.create_timer(0.1, lambda: publisher.publish(msg))
    args = ("topic", "echo", "--once", "/other", msg.__ros_type__)
    stdout, stderr = finish(ros2(*args), node)
    assert expected in stdout
    assert "hash" not in stderr.lower()


def test_ros2_topic_pub(node):
    strings, twists, ranges = [], [], []
    node.create_subscription(String, "s", strings.append, 10)
    node.create_subscription(Twist, "t", twists.append, qos_profile_sensor_data)
    node.create_subscription(Range, "r", ranges.append, 10)
    first = ros2("topic", "pub", "-r", "10", "-t", "20", "/s", "std_msgs/msg/String", "{data: hi}")
    finish(first, node)
    second = ros2(
        "topic", "pub", "-r", "10", "-t", "20", "/t", "geometry_msgs/msg/Twist", "{linear: {x: 2.5}}"
    )
    finish(second, node)
    third = ros2(
        "topic", "pub", "-r", "10", "-t", "20", "/r", "sensor_msgs/msg/Range", "{range: 2.5}"
    )
    finish(third, node)
    assert strings and strings[0].data == "hi"
    assert twists and twists[0].linear.x == 2.5
    assert ranges and ranges[0].range == 2.5


def test_node_is_listed(node):
    node.create_publisher(String, "from_us", 10)
    node.create_subscription(Twist, "to_us", print, 10)
    stdout, _ = finish(ros2("node", "list", "--no-daemon", "--spin-time", "5"), node)
    assert "/test_node" in stdout.splitlines()
    stdout, _ = finish(ros2("node", "info", "--no-daemon", "--spin-time", "5", "/test_node"), node)
    subscribers, publishers = stdout.split("Service Servers:")[0].split("Publishers:")
    assert "/to_us: geometry_msgs/msg/Twist" in subscribers
    assert "/from_us: std_msgs/msg/String" in publishers


def test_topic_is_listed(node):
    node.create_publisher(String, "listed", 10)
    stdout, _ = finish(ros2("topic", "list", "-t", "--no-daemon", "--spin-time", "5"), node)
    assert "/listed [std_msgs/msg/String]" in stdout


def add(request, response):
    response.sum = request.a + request.b
    return response


def test_topic_with_cyclone(node):
    received = []
    node.create_subscription(String, "s", received.append, 10)
    args = ("topic", "pub", "-r", "10", "-t", "20", "/s", "std_msgs/msg/String", "{data: hi}")
    finish(ros2(*args, cyclone=True), node)
    assert received and received[0].data == "hi"


@pytest.mark.parametrize("cyclone", [False, True])
def test_bytes(node, cyclone):
    publisher = node.create_publisher(DiagnosticStatus, "bytes", 10)
    msg = DiagnosticStatus(level=DiagnosticStatus.WARN, name="from lite")
    node.create_timer(0.1, lambda: publisher.publish(msg))
    args = ("topic", "echo", "--once", "/bytes", "diagnostic_msgs/msg/DiagnosticStatus")
    stdout, _ = finish(ros2(*args, cyclone=cyclone), node)
    assert "name: from lite" in stdout


def test_ros2_service_call(node):
    node.create_service(AddTwoInts, "add", add)
    args = ("service", "call", "/add", "example_interfaces/srv/AddTwoInts", "{a: 2, b: 3}")
    stdout, _ = finish(ros2(*args, cyclone=True), node)
    assert "sum=5" in stdout


def test_service_call_from_fast_dds(node, log):
    node.create_service(AddTwoInts, "add", lambda *_: pytest.fail("misread a request"))
    args = ("service", "call", "/add", "example_interfaces/srv/AddTwoInts", "{a: 2, b: 3}")
    process = ros2(*args)
    deadline = time.monotonic() + 60
    while "Cannot serve" not in log.getvalue() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    process.kill()
    process.communicate()
    assert "RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" in log.getvalue()


def test_ros2_param(node):
    node.declare_parameter("speed", 1.5)
    no_daemon = ("--no-daemon", "--spin-time", "5")
    stdout, _ = finish(ros2("param", "list", "/test_node", *no_daemon, cyclone=True), node)
    assert "speed" in stdout
    args = ("param", "set", "/test_node", "speed", "2.5", *no_daemon)
    stdout, _ = finish(ros2(*args, cyclone=True), node)
    assert "successful" in stdout and node.get_parameter("speed").value == 2.5
    args = ("param", "get", "/test_node", "speed", *no_daemon)
    stdout, _ = finish(ros2(*args, cyclone=True), node)
    assert "2.5" in stdout


def test_ros2_action_send_goal(node):
    def execute(goal_handle):
        for i in range(3):
            goal_handle.publish_feedback(Fibonacci.Feedback(sequence=[40 + i]))
            time.sleep(0.1)
        goal_handle.succeed()
        return Fibonacci.Result(sequence=[50 + goal_handle.request.order])

    ActionServer(node, Fibonacci, "count", execute)
    args = ("action", "send_goal", "--feedback", "/count", "example_interfaces/action/Fibonacci")
    stdout, _ = finish(ros2(*args, "{order: 5}", cyclone=True), node)
    assert "42" in stdout and "55" in stdout and "SUCCEEDED" in stdout


def test_call_a_ros2_service(node):
    server = ros2("run", "examples_rclpy_minimal_service", "service", cyclone=True)
    try:
        client = node.create_client(AddTwoInts, "add_two_ints")
        assert client.wait_for_service(timeout_sec=30)
        future = client.call_async(AddTwoInts.Request(a=2, b=3))
        rclpy.spin_until_future_complete(node, future, timeout_sec=10)
        assert future.result().sum == 5
    finally:
        server.terminate()
        server.communicate()


def test_send_a_goal_to_ros2(node):
    server = ros2("run", "examples_rclpy_minimal_action_server", "server", cyclone=True)
    try:
        client = ActionClient(node, Fibonacci, "fibonacci")
        assert client.wait_for_server(timeout_sec=30)
        feedback = []
        future = client.send_goal_async(Fibonacci.Goal(order=3), feedback.append)
        rclpy.spin_until_future_complete(node, future, timeout_sec=10)
        assert future.result().accepted
        future = future.result().get_result_async()
        rclpy.spin_until_future_complete(node, future, timeout_sec=20)
        assert future.result().result.sequence.tolist() == [0, 1, 1, 2]
        assert feedback
    finally:
        server.terminate()
        server.communicate()
