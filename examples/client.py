"""Call /add_two_ints, for example of service.py."""

from rclpy_lite import rclpy
from rclpy_lite.example_interfaces.srv import AddTwoInts
from rclpy_lite.rclpy.node import Node


def main():
    rclpy.init()
    try:
        node = Node("client")
        client = node.create_client(AddTwoInts, "add_two_ints")
        while not client.wait_for_service(timeout_sec=1.0):
            node.get_logger().info("Waiting for the service")
        future = client.call_async(AddTwoInts.Request(a=2, b=3))
        rclpy.spin_until_future_complete(node, future)
        node.get_logger().info(f"2 + 3 = {future.result().sum}")
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.shutdown()


if __name__ == "__main__":
    main()
