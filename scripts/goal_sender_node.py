#!/usr/bin/env python3

import json
import math
from pathlib import Path

import yaml
from ament_index_python.packages import PackageNotFoundError
from ament_index_python.packages import get_package_share_directory
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String


def get_default_targets_file():
    try:
        package_share = Path(get_package_share_directory("mysimrobot"))
        return str(package_share / "config" / "known_targets.yaml")
    except PackageNotFoundError:
        return str(Path(__file__).resolve().parents[1] / "config" / "known_targets.yaml")


def require_number(value, field_name, target_id):
    if not isinstance(value, (int, float)):
        raise ValueError(f"{target_id}: {field_name} sayisal olmali")
    return float(value)


def normalize_target(target_id, raw_target):
    if not isinstance(raw_target, dict):
        raise ValueError(f"{target_id}: hedef tanimi sozluk olmali")

    goal_pose = raw_target.get("goal_pose")
    if not isinstance(goal_pose, dict):
        raise ValueError(f"{target_id}: goal_pose eksik veya hatali")

    object_pose = raw_target.get("object_pose", {})
    if object_pose is None:
        object_pose = {}
    if not isinstance(object_pose, dict):
        raise ValueError(f"{target_id}: object_pose sozluk olmali")

    return {
        "id": target_id,
        "label": str(raw_target.get("label", target_id)),
        "object": raw_target.get("object"),
        "color": raw_target.get("color"),
        "object_x": object_pose.get("x"),
        "object_y": object_pose.get("y"),
        "goal_x": require_number(goal_pose.get("x"), "goal_pose.x", target_id),
        "goal_y": require_number(goal_pose.get("y"), "goal_pose.y", target_id),
        "yaw": require_number(goal_pose.get("yaw", 0.0), "goal_pose.yaw", target_id),
    }


def load_targets_from_file(targets_file):
    path = Path(targets_file).expanduser()
    if not path.exists():
        raise FileNotFoundError(f"Hedef dosyasi bulunamadi: {path}")

    with path.open("r", encoding="utf-8") as file:
        data = yaml.safe_load(file) or {}

    raw_targets = data.get("targets")
    if not isinstance(raw_targets, dict):
        raise ValueError(f"{path}: 'targets' sozlugu bulunamadi")

    targets = {}
    for target_id, raw_target in raw_targets.items():
        targets[str(target_id)] = normalize_target(str(target_id), raw_target)

    if not targets:
        raise ValueError(f"{path}: en az bir hedef tanimi gerekli")

    return targets


class GoalSenderNode(Node):
    def __init__(self):
        super().__init__("goal_sender_node")

        self.declare_parameter("task_topic", "/smart_robot/task")
        self.declare_parameter("action_name", "navigate_to_pose")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("server_wait_timeout", 5.0)
        self.declare_parameter("targets_file", get_default_targets_file())

        self.task_topic = self.get_parameter("task_topic").value
        self.action_name = self.get_parameter("action_name").value
        self.frame_id = self.get_parameter("frame_id").value
        self.server_wait_timeout = self.get_parameter("server_wait_timeout").value
        self.targets_file = self.get_parameter("targets_file").value
        self.targets = load_targets_from_file(self.targets_file)

        self.action_client = ActionClient(self, NavigateToPose, self.action_name)
        self.create_subscription(String, self.task_topic, self.task_callback, 10)

        self.get_logger().info(
            f"Goal sender hazir. Dinlenen konu: {self.task_topic}, "
            f"Nav2 action: {self.action_name}, hedef sayisi: {len(self.targets)}"
        )
        self.get_logger().info(f"Hedef dosyasi: {self.targets_file}")

    def task_callback(self, msg):
        try:
            task = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            self.get_logger().error(f"Gecersiz JSON gorev mesaji: {exc}")
            return

        if task.get("errors"):
            self.get_logger().warn(f"Hatalari olan gorev yoksayildi: {task}")
            return

        if task.get("action") == "stop":
            self.get_logger().warn("Dur komutu alindi, hedef iptali henuz eklenmedi.")
            return

        if task.get("action") != "go_to_object":
            self.get_logger().warn(f"Desteklenmeyen aksiyon: {task.get('action')}")
            return

        target = self.resolve_target(task)
        if target is None:
            self.get_logger().warn(f"Hedef bulunamadi: {task}")
            return

        self.send_goal(target, task)

    def resolve_target(self, task):
        target_id = task.get("target_id")
        if target_id in self.targets:
            return self.targets[target_id]

        object_type = task.get("object")
        color = task.get("color")
        for target in self.targets.values():
            if target["object"] == object_type and target["color"] == color:
                return target

        return None

    def send_goal(self, target, task):
        if not self.action_client.wait_for_server(timeout_sec=self.server_wait_timeout):
            self.get_logger().error(
                "Nav2 navigate_to_pose action server bulunamadi. "
                "Once navigation_launch.py calistirilmali."
            )
            return

        pose = PoseStamped()
        pose.header.frame_id = self.frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = target["goal_x"]
        pose.pose.position.y = target["goal_y"]
        pose.pose.position.z = 0.0

        yaw = target["yaw"]
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)

        goal = NavigateToPose.Goal()
        goal.pose = pose

        self.get_logger().info(
            f"'{task.get('raw_text')}' komutu icin hedef gonderiliyor: "
            f"{target['label']} -> x={target['goal_x']:.2f}, "
            f"y={target['goal_y']:.2f}, yaw={yaw:.2f}"
        )

        future = self.action_client.send_goal_async(goal)
        future.add_done_callback(self.goal_response_callback)

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("Nav2 hedefi reddetti.")
            return

        self.get_logger().info("Nav2 hedefi kabul etti.")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.result_callback)

    def result_callback(self, future):
        result = future.result()
        self.get_logger().info(f"Nav2 gorev sonucu kodu: {result.status}")


def main(args=None):
    rclpy.init(args=args)
    node = GoalSenderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
