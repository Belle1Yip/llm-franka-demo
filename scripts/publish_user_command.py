"""Publish a Chinese user command to /user_command for planner testing."""

import argparse
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class UserCommandPublisher(Node):
    def __init__(self) -> None:
        super().__init__("user_command_publisher")
        self.pub = self.create_publisher(String, "/user_command", 10)

    def publish(self, text: str) -> None:
        msg = String()
        msg.data = text
        self.pub.publish(msg)
        self.get_logger().info(f"published: {msg.data}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--text", default="把红色球放到蓝色方块上")
    args = parser.parse_args()

    rclpy.init()
    node = UserCommandPublisher()
    for _ in range(10):
        node.publish(args.text)
        time.sleep(0.2)
    node.destroy_node()
    try:
        if rclpy.ok():
            rclpy.shutdown()
    except Exception:
        pass


if __name__ == "__main__":
    main()
