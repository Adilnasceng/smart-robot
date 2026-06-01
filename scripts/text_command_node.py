#!/usr/bin/env python3

import json
import os
import sys
import threading

from command_interpreter import interpret_command
from command_interpreter import normalize_text


class TextCommandNode:
    def __init__(self, rclpy_module, node_cls, string_cls):
        self.rclpy = rclpy_module
        self.node = node_cls("text_command_node")
        self.publisher = self.node.create_publisher(string_cls, "/smart_robot/task", 10)
        self.string_cls = string_cls
        self.interpreter_provider = os.getenv("SMART_ROBOT_COMMAND_INTERPRETER", "rule")
        self._thread = threading.Thread(target=self._input_loop, daemon=True)
        self._thread.start()
        self.node.get_logger().info(
            f"Metin komut node'u hazir. Interpreter={self.interpreter_provider}. "
            "Ornek: mavi kupun yanina git"
        )

    def _input_loop(self):
        while self.rclpy.ok():
            try:
                command = input("smart-robot> ").strip()
            except EOFError:
                self.rclpy.shutdown()
                return
            except KeyboardInterrupt:
                self.rclpy.shutdown()
                return

            if not command:
                continue

            if normalize_text(command) in ("cikis", "exit", "quit"):
                self.node.get_logger().info("Komut arayuzu kapatiliyor.")
                self.rclpy.shutdown()
                return

            task = interpret_command(command, self.interpreter_provider)
            payload = json.dumps(task, ensure_ascii=False)

            if task["errors"]:
                self.node.get_logger().warn(f"Komut anlasilamadi: {payload}")
                continue

            msg = self.string_cls()
            msg.data = payload
            self.publisher.publish(msg)
            self.node.get_logger().info(f"Gorev yayinlandi: {payload}")


def parse_only(argv):
    command = " ".join(argv[2:]).strip()
    if not command:
        print("Usage: text_command_node.py --parse-only '<command>'", file=sys.stderr)
        return 2

    provider = os.getenv("SMART_ROBOT_COMMAND_INTERPRETER", "rule")
    print(json.dumps(interpret_command(command, provider), ensure_ascii=False, indent=2))
    return 0


def main(args=None):
    if len(sys.argv) > 1 and sys.argv[1] == "--parse-only":
        raise SystemExit(parse_only(sys.argv))

    import rclpy
    from rclpy.node import Node
    from std_msgs.msg import String

    rclpy.init(args=args)
    text_node = TextCommandNode(rclpy, Node, String)
    try:
        rclpy.spin(text_node.node)
    except KeyboardInterrupt:
        pass
    finally:
        text_node.node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
