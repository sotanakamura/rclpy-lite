"""Add two numbers. On the ROS 2 side, with RMW_IMPLEMENTATION=rmw_cyclonedds_cpp:

ros2 service call /add_two_ints example_interfaces/srv/AddTwoInts "{a: 2, b: 3}"
"""

from rclpy_lite import rclpy
from rclpy_lite.example_interfaces.srv import AddTwoInts
from rclpy_lite.rclpy.node import Node


class Adder(Node):
    def __init__(self):
        super().__init__("adder")
        self.create_service(AddTwoInts, "add_two_ints", self.add)

    def add(self, request, response):
        response.sum = request.a + request.b
        self.get_logger().info(f"{request.a} + {request.b} = {response.sum}")
        return response


def main():
    rclpy.init()
    try:
        rclpy.spin(Adder())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
