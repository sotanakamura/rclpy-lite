"""Publish to /chatter. On the ROS 2 side: ros2 topic echo /chatter"""

import rclpy_compat as rclpy
from rclpy_compat.msgs.std_msgs.msg import String
from rclpy_compat.node import Node


class Talker(Node):
    def __init__(self):
        super().__init__("talker")
        self.publisher = self.create_publisher(String, "chatter", 10)
        self.create_timer(1.0, self.on_timer)
        self.count = 0

    def on_timer(self):
        msg = String()
        msg.data = f"Hello World: {self.count}"
        self.count += 1
        self.publisher.publish(msg)
        self.get_logger().info(f"Publishing: {msg.data}")


def main():
    rclpy.init()
    try:
        rclpy.spin(Talker())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
