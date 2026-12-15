"""Turn a Chinese user command into a structured task JSON."""

import json
import os
import re
import urllib.error
import urllib.request

import rclpy
from rclpy.node import Node
from std_msgs.msg import String


SYSTEM_PROMPT = """你是机器人任务规划器。把用户的中文指令转成 JSON，只能输出 JSON，不要输出任何解释。
可用动作：
1. pick_and_place：抓取并放置
物体名只能是：red_ball, blue_box
输出格式：{"action": "pick_and_place", "object": "red_ball", "target": "blue_box", "place": "on_top"}
"""


def parse_mock(text: str) -> dict:
    if "红色球" in text and "蓝色方块" in text and ("放" in text or "放到" in text):
        return {
            "action": "pick_and_place",
            "object": "red_ball",
            "target": "blue_box",
            "place": "on_top",
        }
    if "红色球" in text and ("抓" in text or "拿" in text):
        return {"action": "pick", "object": "red_ball"}
    return {"action": "unsupported", "raw": text}


class TaskPlannerNode(Node):
    def __init__(self) -> None:
        super().__init__("task_planner")
        self.sub = self.create_subscription(
            String, "/user_command", self.on_user_command, 10
        )
        self.pub = self.create_publisher(String, "/task_command", 10)

        self.api_key = os.environ.get("LLM_API_KEY")
        self.base_url = os.environ.get(
            "LLM_BASE_URL", "https://api.deepseek.com/v1"
        ).rstrip("/")
        self.model = os.environ.get("LLM_MODEL", "deepseek-chat")
        self.mode = "mock" if not self.api_key else "llm"
        self.get_logger().info(f"planner mode: {self.mode}")

    def on_user_command(self, msg: String) -> None:
        if self.mode == "llm":
            task = self._ask_llm(msg.data)
        else:
            task = parse_mock(msg.data)

        out = String()
        out.data = json.dumps(task, ensure_ascii=False)
        self.pub.publish(out)
        self.get_logger().info(f"published task: {out.data}")

    def _ask_llm(self, user_text: str) -> dict:
        payload = {
            "model": self.model,
            "messages": [
                {"role": "system", "content": SYSTEM_PROMPT},
                {"role": "user", "content": user_text},
            ],
            "temperature": 0,
        }
        req = urllib.request.Request(
            f"{self.base_url}/chat/completions",
            data=json.dumps(payload).encode("utf-8"),
            headers={
                "Authorization": f"Bearer {self.api_key}",
                "Content-Type": "application/json",
            },
            method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=30) as resp:
                body = json.loads(resp.read().decode("utf-8"))
            content = body["choices"][0]["message"]["content"]
            content = re.sub(r"^```(?:json)?|```$", "", content.strip()).strip()
            task = json.loads(content)
            if not isinstance(task, dict):
                raise ValueError("LLM did not return a JSON object")
            return task
        except (urllib.error.URLError, KeyError, json.JSONDecodeError, ValueError) as exc:
            self.get_logger().error(f"LLM call failed, using mock fallback: {exc}")
            return parse_mock(user_text)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = TaskPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
