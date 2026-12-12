"""Print /chatter. On the ROS 2 side: ros2 run demo_nodes_cpp talker"""

import rclpy_compat as rclpy
from rclpy_compat.msgs.std_msgs.msg import String
from rclpy_compat.node import Node


class Listener(Node):
    def __init__(self):
        super().__init__("listener")
        self.create_subscription(String, "chatter", self.on_message, 10)

    def on_message(self, msg):
        self.get_logger().info(f"I heard: {msg.data}")


def main():
    rclpy.init()
    try:
        rclpy.spin(Listener())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
