#!/usr/bin/env python3

import json
import re
import sys
import threading
import unicodedata


COLOR_ALIASES = {
    "blue": ("mavi", "blue"),
    "red": ("kirmizi", "red"),
    "green": ("yesil", "green"),
}

OBJECT_ALIASES = {
    "cube": (
        "kup",
        "kupu",
        "kupun",
        "kupunun",
        "cube",
        "box",
        "kutu",
        "kutuyu",
        "kutunun",
        "yuk",
        "yuku",
        "yukun",
    ),
    "door": (
        "kapi",
        "kapisi",
        "kapinin",
        "kapiya",
        "kapiyi",
        "gate",
        "door",
        "gecit",
    ),
}

ACTION_ALIASES = {
    "go_to_object": (
        "git",
        "gitmek",
        "bul",
        "yaklas",
        "yaklasmak",
        "yanina",
        "yakinina",
        "onune",
    ),
    "stop": ("dur", "bekle"),
}


def normalize_text(text):
    replacements = str.maketrans({
        "ç": "c",
        "ğ": "g",
        "ı": "i",
        "ö": "o",
        "ş": "s",
        "ü": "u",
        "Ç": "c",
        "Ğ": "g",
        "İ": "i",
        "I": "i",
        "Ö": "o",
        "Ş": "s",
        "Ü": "u",
    })
    normalized = text.translate(replacements).lower()
    normalized = unicodedata.normalize("NFKD", normalized)
    normalized = "".join(ch for ch in normalized if not unicodedata.combining(ch))
    normalized = re.sub(r"[^a-z0-9_ ]+", " ", normalized)
    return re.sub(r"\s+", " ", normalized).strip()


def find_first_alias(normalized_text, aliases_by_value):
    words = set(normalized_text.split())
    for value, aliases in aliases_by_value.items():
        for alias in aliases:
            if alias in words:
                return value
    return None


def parse_command(command_text):
    normalized = normalize_text(command_text)
    action = find_first_alias(normalized, ACTION_ALIASES)
    object_type = find_first_alias(normalized, OBJECT_ALIASES)
    color = find_first_alias(normalized, COLOR_ALIASES)

    errors = []
    if not normalized:
        errors.append("empty_command")
    if action is None:
        errors.append("unknown_action")
    if action == "go_to_object" and object_type is None:
        errors.append("unknown_object")
    if object_type == "cube" and color is None:
        errors.append("missing_color")

    task = {
        "raw_text": command_text,
        "normalized_text": normalized,
        "action": action,
        "object": object_type,
        "color": color,
        "errors": errors,
    }

    if object_type == "cube" and color:
        task["target_id"] = f"{color}_cube"
    elif object_type == "door":
        task["target_id"] = "gate"

    return task


class TextCommandNode:
    def __init__(self, rclpy_module, node_cls, string_cls):
        self.rclpy = rclpy_module
        self.node = node_cls("text_command_node")
        self.publisher = self.node.create_publisher(string_cls, "/smart_robot/task", 10)
        self.string_cls = string_cls
        self._thread = threading.Thread(target=self._input_loop, daemon=True)
        self._thread.start()
        self.node.get_logger().info(
            "Metin komut node'u hazir. Ornek: mavi kupun yanina git"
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

            task = parse_command(command)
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

    print(json.dumps(parse_command(command), ensure_ascii=False, indent=2))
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
