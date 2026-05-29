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


def parse_color_detections(payload, min_confidence):
    if not isinstance(payload, dict):
        return []

    raw_detections = payload.get("detections", [])
    if not isinstance(raw_detections, list):
        return []

    detections = []
    for raw_detection in raw_detections:
        if not isinstance(raw_detection, dict):
            continue

        color = raw_detection.get("color")
        if not isinstance(color, str):
            continue

        try:
            confidence = float(raw_detection.get("confidence", 0.0))
        except (TypeError, ValueError):
            confidence = 0.0

        if confidence < min_confidence:
            continue

        detection = dict(raw_detection)
        detection["color"] = color
        detection["confidence"] = confidence
        detections.append(detection)

    return detections


class GoalSenderNode(Node):
    def __init__(self):
        super().__init__("goal_sender_node")

        self.declare_parameter("task_topic", "/smart_robot/task")
        self.declare_parameter("detection_topic", "/smart_robot/color_detections")
        self.declare_parameter("target_observation_topic", "/smart_robot/target_observation")
        self.declare_parameter("action_name", "navigate_to_pose")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("server_wait_timeout", 5.0)
        self.declare_parameter("targets_file", get_default_targets_file())
        self.declare_parameter("detection_max_age", 2.0)
        self.declare_parameter("detection_min_confidence", 0.2)

        self.task_topic = self.get_parameter("task_topic").value
        self.detection_topic = self.get_parameter("detection_topic").value
        self.target_observation_topic = self.get_parameter("target_observation_topic").value
        self.action_name = self.get_parameter("action_name").value
        self.frame_id = self.get_parameter("frame_id").value
        self.server_wait_timeout = self.get_parameter("server_wait_timeout").value
        self.targets_file = self.get_parameter("targets_file").value
        self.detection_max_age = float(self.get_parameter("detection_max_age").value)
        self.detection_min_confidence = float(
            self.get_parameter("detection_min_confidence").value
        )
        self.targets = load_targets_from_file(self.targets_file)

        self.action_client = ActionClient(self, NavigateToPose, self.action_name)
        self.target_observation_pub = self.create_publisher(
            String, self.target_observation_topic, 10
        )
        self.create_subscription(String, self.task_topic, self.task_callback, 10)
        self.create_subscription(String, self.detection_topic, self.detection_callback, 10)
        self.current_goal_handle = None
        self.current_goal_label = None
        self.current_target_color = None
        self.current_target_seen_reported = False
        self.goal_response_pending = False
        self.cancel_in_progress = False
        self.stop_requested_before_goal_accept = False
        self.latest_detections_by_color = {}

        self.get_logger().info(
            f"Goal sender hazir. Dinlenen konu: {self.task_topic}, "
            f"Nav2 action: {self.action_name}, hedef sayisi: {len(self.targets)}"
        )
        self.get_logger().info(
            f"Algilama dinleniyor: {self.detection_topic}, "
            f"hedef gozlemi: {self.target_observation_topic}"
        )
        self.get_logger().info(f"Hedef dosyasi: {self.targets_file}")

    def detection_callback(self, msg):
        try:
            payload = json.loads(msg.data)
        except json.JSONDecodeError as exc:
            self.get_logger().warn(f"Gecersiz algilama JSON mesaji: {exc}")
            return

        now = self.get_clock().now()
        detections = parse_color_detections(payload, self.detection_min_confidence)
        for detection in detections:
            self.latest_detections_by_color[detection["color"]] = {
                "detection": detection,
                "seen_at": now,
            }

        if self.current_target_color is None or self.current_target_seen_reported:
            return

        detection = self.get_recent_detection(self.current_target_color)
        if detection is None:
            return

        self.current_target_seen_reported = True
        self.get_logger().info(
            f"Kamera aktif hedefi gordu: {self.current_goal_label} "
            f"(x={detection.get('normalized_x')}, "
            f"area={detection.get('area_ratio')}, "
            f"confidence={detection.get('confidence')})"
        )
        self.publish_target_observation("seen", self.current_target_color, detection)

    def get_recent_detection(self, color):
        if color is None:
            return None

        entry = self.latest_detections_by_color.get(color)
        if entry is None:
            return None

        age = (self.get_clock().now() - entry["seen_at"]).nanoseconds / 1e9
        if age > self.detection_max_age:
            return None

        detection = dict(entry["detection"])
        detection["age_sec"] = round(age, 3)
        return detection

    def publish_target_observation(self, status, color, detection=None):
        payload = {
            "status": status,
            "target_label": self.current_goal_label,
            "color": color,
            "detection": detection,
        }
        msg = String()
        msg.data = json.dumps(payload, ensure_ascii=False)
        self.target_observation_pub.publish(msg)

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
            self.cancel_active_goal()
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

        self.current_goal_label = target["label"]
        self.current_target_color = target.get("color")
        self.current_target_seen_reported = False

        self.report_target_detection_state(target)

        self.get_logger().info(
            f"'{task.get('raw_text')}' komutu icin hedef gonderiliyor: "
            f"{target['label']} -> x={target['goal_x']:.2f}, "
            f"y={target['goal_y']:.2f}, yaw={yaw:.2f}"
        )

        self.goal_response_pending = True
        future = self.action_client.send_goal_async(goal)
        future.add_done_callback(
            lambda response: self.goal_response_callback(response, target["label"])
        )

    def goal_response_callback(self, future, target_label):
        self.goal_response_pending = False
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(f"Nav2 hedef cevabi alinamadi: {exc}")
            self.clear_current_target_state()
            return

        if not goal_handle.accepted:
            self.get_logger().error("Nav2 hedefi reddetti.")
            self.clear_current_target_state()
            return

        self.current_goal_handle = goal_handle
        self.current_goal_label = target_label
        self.get_logger().info("Nav2 hedefi kabul etti.")
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda result: self.result_callback(result, goal_handle)
        )

        if self.stop_requested_before_goal_accept:
            self.stop_requested_before_goal_accept = False
            self.cancel_active_goal()

    def cancel_active_goal(self):
        if self.current_goal_handle is None:
            if self.goal_response_pending:
                self.stop_requested_before_goal_accept = True
                self.get_logger().warn(
                    "Dur komutu alindi. Hedef henuz kabul edilmedi; kabul edilirse "
                    "hemen iptal edilecek."
                )
            else:
                self.get_logger().warn("Dur komutu alindi ancak aktif Nav2 hedefi yok.")
            return

        if self.cancel_in_progress:
            self.get_logger().warn("Hedef iptali zaten isleniyor.")
            return

        self.cancel_in_progress = True
        self.get_logger().warn(
            f"Dur komutu alindi. Aktif Nav2 hedefi iptal ediliyor: "
            f"{self.current_goal_label}"
        )
        cancel_future = self.current_goal_handle.cancel_goal_async()
        cancel_future.add_done_callback(self.cancel_response_callback)

    def cancel_response_callback(self, future):
        self.cancel_in_progress = False
        try:
            cancel_response = future.result()
        except Exception as exc:
            self.get_logger().error(f"Nav2 hedef iptali basarisiz: {exc}")
            return

        if cancel_response.goals_canceling:
            self.get_logger().info("Nav2 hedef iptalini kabul etti.")
        else:
            self.get_logger().warn("Nav2 iptal edilecek aktif hedef bulamadi.")
            self.current_goal_handle = None
            self.clear_current_target_state()
            self.current_target_color = None
            self.current_target_seen_reported = False

    def result_callback(self, future, goal_handle):
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().error(f"Nav2 gorev sonucu alinamadi: {exc}")
            return

        self.get_logger().info(f"Nav2 gorev sonucu kodu: {result.status}")
        if self.current_goal_handle is goal_handle:
            self.current_goal_handle = None
            self.clear_current_target_state()
            self.cancel_in_progress = False

    def clear_current_target_state(self):
        self.current_goal_label = None
        self.current_target_color = None
        self.current_target_seen_reported = False

    def report_target_detection_state(self, target):
        color = target.get("color")
        if color is None:
            self.get_logger().info(
                f"{target['label']} renkli kamera hedefi degil; "
                "bilinen koordinata gidilecek."
            )
            self.publish_target_observation("not_color_target", color)
            return

        detection = self.get_recent_detection(color)
        if detection is None:
            self.get_logger().info(
                f"Kamera {target['label']} rengini henuz gormedi. "
                "Bilinen YAML koordinatina gidilecek."
            )
            self.publish_target_observation("not_seen", color)
            return

        self.current_target_seen_reported = True
        self.get_logger().info(
            f"Kamera {target['label']} rengini komut oncesinde gordu "
            f"(x={detection.get('normalized_x')}, "
            f"area={detection.get('area_ratio')}, "
            f"confidence={detection.get('confidence')})."
        )
        self.publish_target_observation("seen", color, detection)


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
