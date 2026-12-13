"""Compute Fibonacci numbers. On the ROS 2 side, with RMW_IMPLEMENTATION=rmw_cyclonedds_cpp:

ros2 action send_goal --feedback /fibonacci example_interfaces/action/Fibonacci "{order: 5}"
ros2 param set /fibonacci_server delay 0.2
"""

import time

from rclpy_lite import rclpy
from rclpy_lite.example_interfaces.action import Fibonacci
from rclpy_lite.rclpy.action import ActionServer, CancelResponse
from rclpy_lite.rclpy.node import Node


class FibonacciServer(Node):
    def __init__(self):
        super().__init__("fibonacci_server")
        self.declare_parameter("delay", 1.0)
        self.server = ActionServer(
            self,
            Fibonacci,
            "fibonacci",
            self.execute,
            cancel_callback=lambda goal_handle: CancelResponse.ACCEPT,
        )

    def execute(self, goal_handle):
        """Runs in its own thread, so it may sleep."""
        sequence = [0, 1]
        for _ in range(1, goal_handle.request.order):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return Fibonacci.Result(sequence=sequence)
            sequence.append(sequence[-1] + sequence[-2])
            goal_handle.publish_feedback(Fibonacci.Feedback(sequence=sequence))
            time.sleep(self.get_parameter("delay").value)
        goal_handle.succeed()
        return Fibonacci.Result(sequence=sequence)


def main():
    rclpy.init()
    try:
        rclpy.spin(FibonacciServer())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
