"""Send a goal to /fibonacci, for example of action_server.py."""

from rclpy_lite import rclpy
from rclpy_lite.example_interfaces.action import Fibonacci
from rclpy_lite.rclpy.action import ActionClient
from rclpy_lite.rclpy.node import Node


def main():
    rclpy.init()
    try:
        node = Node("fibonacci_client")
        client = ActionClient(node, Fibonacci, "fibonacci")
        while not client.wait_for_server(timeout_sec=1.0):
            node.get_logger().info("Waiting for the server")

        def on_feedback(message):
            node.get_logger().info(f"So far: {message.feedback.sequence}")

        future = client.send_goal_async(Fibonacci.Goal(order=5), on_feedback)
        rclpy.spin_until_future_complete(node, future)
        goal_handle = future.result()
        if not goal_handle.accepted:
            node.get_logger().error("The goal was refused")
            return
        future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(node, future)
        node.get_logger().info(f"Result: {future.result().result.sequence}")
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
