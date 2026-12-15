"""Publish a simulated task command to /task_command for bridge testing."""

import argparse
import json
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


class TaskCommandPublisher(Node):
    def __init__(self) -> None:
        super().__init__("task_command_publisher")
        self.pub = self.create_publisher(String, "/task_command", 10)

    def publish(self, data: str) -> None:
        msg = String()
        msg.data = data
        self.pub.publish(msg)
        self.get_logger().info(f"published: {msg.data}")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--action", default="pick_and_place")
    parser.add_argument("--object", default="red_ball")
    parser.add_argument("--target", default="blue_box")
    args = parser.parse_args()

    task = {
        "action": args.action,
        "object": args.object,
        "target": args.target,
    }

    rclpy.init()
    node = TaskCommandPublisher()
    for _ in range(10):
        node.publish(json.dumps(task, ensure_ascii=False))
        time.sleep(0.2)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
