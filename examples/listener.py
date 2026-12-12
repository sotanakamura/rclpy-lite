"""Print /chatter. On the ROS 2 side: ros2 run demo_nodes_cpp talker"""

from rclpy_lite import rclpy
from rclpy_lite.rclpy.node import Node
from rclpy_lite.std_msgs.msg import String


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
        rclpy.shutdown()


if __name__ == "__main__":
    main()
