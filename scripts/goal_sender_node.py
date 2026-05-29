#!/usr/bin/env python3

import json
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String


TARGETS = {
    "red_cube": {
        "label": "kirmizi kup",
        "object": "cube",
        "color": "red",
        "object_x": -4.5,
        "object_y": 3.3,
        "goal_x": -4.5,
        "goal_y": 2.45,
        "yaw": 1.5708,
    },
    "blue_cube": {
        "label": "mavi kup",
        "object": "cube",
        "color": "blue",
        "object_x": -2.5,
        "object_y": 3.3,
        "goal_x": -2.5,
        "goal_y": 2.45,
        "yaw": 1.5708,
    },
    "green_cube": {
        "label": "yesil kup",
        "object": "cube",
        "color": "green",
        "object_x": -0.5,
        "object_y": 3.3,
        "goal_x": -0.5,
        "goal_y": 2.45,
        "yaw": 1.5708,
    },
    "gate": {
        "label": "kapi",
        "object": "door",
        "color": None,
        "object_x": 1.5,
        "object_y": 0.0,
        "goal_x": 1.0,
        "goal_y": 0.0,
        "yaw": 0.0,
    },
}


class GoalSenderNode(Node):
    def __init__(self):
        super().__init__("goal_sender_node")

        self.declare_parameter("task_topic", "/smart_robot/task")
        self.declare_parameter("action_name", "navigate_to_pose")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("server_wait_timeout", 5.0)

        self.task_topic = self.get_parameter("task_topic").value
        self.action_name = self.get_parameter("action_name").value
        self.frame_id = self.get_parameter("frame_id").value
        self.server_wait_timeout = self.get_parameter("server_wait_timeout").value

        self.action_client = ActionClient(self, NavigateToPose, self.action_name)
        self.create_subscription(String, self.task_topic, self.task_callback, 10)

        self.get_logger().info(
            f"Goal sender hazir. Dinlenen konu: {self.task_topic}, "
            f"Nav2 action: {self.action_name}"
        )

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
        if target_id in TARGETS:
            return TARGETS[target_id]

        object_type = task.get("object")
        color = task.get("color")
        for target in TARGETS.values():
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
