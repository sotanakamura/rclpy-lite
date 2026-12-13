"""A node with a service, an action and a parameter, run as a separate process."""

import sys

from rclpy_lite import rclpy
from rclpy_lite.example_interfaces.action import Fibonacci
from rclpy_lite.example_interfaces.srv import AddTwoInts
from rclpy_lite.rclpy.action import ActionServer
from rclpy_lite.rclpy.node import Node


def add(request, response):
    response.sum = request.a + request.b
    return response


def execute(goal_handle):
    goal_handle.publish_feedback(Fibonacci.Feedback(sequence=[1]))
    goal_handle.succeed()
    return Fibonacci.Result(sequence=[1, goal_handle.request.order])


rclpy.init(domain_id=int(sys.argv[1]))
node = Node("service_peer")
node.create_service(AddTwoInts, "add", add)
node.declare_parameter("names", ["a", "bc"])
server = ActionServer(node, Fibonacci, "fibonacci", execute)
rclpy.spin(node)
