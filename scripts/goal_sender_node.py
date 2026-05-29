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
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener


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


def parse_map_point(detection, expected_frame):
    if not isinstance(detection, dict):
        return None

    map_point = detection.get("map_point")
    if not isinstance(map_point, dict):
        return None

    if map_point.get("frame_id") != expected_frame:
        return None

    try:
        return float(map_point["x"]), float(map_point["y"]), float(map_point["z"])
    except (KeyError, TypeError, ValueError):
        return None


def detection_sort_key(detection):
    map_point = detection.get("map_point")
    map_z = -999.0
    if isinstance(map_point, dict):
        try:
            map_z = float(map_point.get("z", -999.0))
        except (TypeError, ValueError):
            map_z = -999.0

    return (
        detection.get("position_status") == "map_point_ready",
        map_z,
        detection.get("confidence", 0.0),
        detection.get("area_ratio", 0.0),
    )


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
        self.declare_parameter("use_detected_map_goal", True)
        self.declare_parameter("detected_goal_standoff", 0.75)
        self.declare_parameter("detected_goal_min_depth", 0.45)
        self.declare_parameter("detected_goal_min_z", 0.08)
        self.declare_parameter("update_goal_on_detection", True)
        self.declare_parameter("robot_base_frame", "base_link")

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
        self.use_detected_map_goal = bool(
            self.get_parameter("use_detected_map_goal").value
        )
        self.detected_goal_standoff = float(
            self.get_parameter("detected_goal_standoff").value
        )
        self.detected_goal_min_depth = float(
            self.get_parameter("detected_goal_min_depth").value
        )
        self.detected_goal_min_z = float(self.get_parameter("detected_goal_min_z").value)
        self.update_goal_on_detection = bool(
            self.get_parameter("update_goal_on_detection").value
        )
        self.robot_base_frame = self.get_parameter("robot_base_frame").value
        self.targets = load_targets_from_file(self.targets_file)

        self.action_client = ActionClient(self, NavigateToPose, self.action_name)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.target_observation_pub = self.create_publisher(
            String, self.target_observation_topic, 10
        )
        self.create_subscription(String, self.task_topic, self.task_callback, 10)
        self.create_subscription(String, self.detection_topic, self.detection_callback, 10)
        self.current_goal_handle = None
        self.current_goal_label = None
        self.current_target = None
        self.current_task = None
        self.current_target_color = None
        self.current_target_seen_reported = False
        self.current_goal_source = None
        self.replan_attempted_for_current_goal = False
        self.goal_response_pending = False
        self.cancel_in_progress = False
        self.stop_requested_before_goal_accept = False
        self.goal_sequence = 0
        self.active_goal_sequence = 0
        self.latest_detections_by_color = {}

        self.get_logger().info(
            f"Goal sender hazir. Dinlenen konu: {self.task_topic}, "
            f"Nav2 action: {self.action_name}, hedef sayisi: {len(self.targets)}"
        )
        self.get_logger().info(
            f"Algilama dinleniyor: {self.detection_topic}, "
            f"hedef gozlemi: {self.target_observation_topic}"
        )
        self.get_logger().info(
            f"Algilanan map_point hedefleri kullanilsin: {self.use_detected_map_goal}, "
            f"yaklasma mesafesi: {self.detected_goal_standoff:.2f}m, "
            f"min_depth={self.detected_goal_min_depth:.2f}m, "
            f"min_z={self.detected_goal_min_z:.2f}m, "
            f"hareket sirasinda guncelleme={self.update_goal_on_detection}"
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
        detections_by_color = {}
        for detection in detections:
            detections_by_color.setdefault(detection["color"], []).append(detection)

        for color, color_detections in detections_by_color.items():
            color_detections.sort(key=detection_sort_key, reverse=True)
            self.latest_detections_by_color[color] = {
                "detections": color_detections,
                "seen_at": now,
            }

        if self.current_target_color is None:
            return

        detections = self.get_recent_detections(self.current_target_color)
        if not detections:
            return

        detection = detections[0]
        if not self.current_target_seen_reported:
            self.current_target_seen_reported = True
            self.get_logger().info(
                f"Kamera aktif hedefi gordu: {self.current_goal_label} "
                f"(x={detection.get('normalized_x')}, "
                f"area={detection.get('area_ratio')}, "
                f"confidence={detection.get('confidence')})"
            )
            self.publish_target_observation("seen", self.current_target_color, detection)

        self.maybe_update_goal_from_detection(detections)

    def get_recent_detection(self, color):
        detections = self.get_recent_detections(color)
        if not detections:
            return None
        return detections[0]

    def get_recent_detections(self, color):
        if color is None:
            return []

        entry = self.latest_detections_by_color.get(color)
        if entry is None:
            return []

        age = (self.get_clock().now() - entry["seen_at"]).nanoseconds / 1e9
        if age > self.detection_max_age:
            return []

        detections = entry.get("detections", [])
        if not detections:
            return []

        recent_detections = []
        for detection in detections:
            detection_copy = dict(detection)
            detection_copy["age_sec"] = round(age, 3)
            recent_detections.append(detection_copy)

        return recent_detections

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

        detections = self.get_recent_detections(target.get("color"))
        goal_pose, detection = self.resolve_goal_pose_from_detections(
            target, detections
        )

        self.current_target = target
        self.current_task = task
        self.current_target_color = target.get("color")
        self.current_target_seen_reported = False
        self.replan_attempted_for_current_goal = False

        self.send_nav_goal(target, task, goal_pose, detection, is_update=False)

    def send_nav_goal(self, target, task, goal_pose, detection, is_update):
        pose = PoseStamped()
        pose.header.frame_id = self.frame_id
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = goal_pose["x"]
        pose.pose.position.y = goal_pose["y"]
        pose.pose.position.z = 0.0

        yaw = goal_pose["yaw"]
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)

        goal = NavigateToPose.Goal()
        goal.pose = pose

        self.current_goal_label = target["label"]
        self.current_goal_source = goal_pose["source"]

        if is_update:
            self.get_logger().info(
                f"Aktif hedef kamera algilamasiyla guncelleniyor: "
                f"{target['label']} -> x={goal_pose['x']:.2f}, "
                f"y={goal_pose['y']:.2f}, yaw={yaw:.2f}, "
                f"kaynak={goal_pose['source']}"
            )
            self.publish_target_observation(
                "goal_updated_from_detection", target.get("color"), detection
            )
        else:
            self.report_target_detection_state(target, detection, goal_pose)

        self.get_logger().info(
            f"'{task.get('raw_text')}' komutu icin hedef gonderiliyor: "
            f"{target['label']} -> x={goal_pose['x']:.2f}, "
            f"y={goal_pose['y']:.2f}, yaw={yaw:.2f}, "
            f"kaynak={goal_pose['source']}"
        )

        self.goal_response_pending = True
        self.goal_sequence += 1
        goal_sequence = self.goal_sequence
        self.active_goal_sequence = goal_sequence
        future = self.action_client.send_goal_async(goal)
        future.add_done_callback(
            lambda response: self.goal_response_callback(
                response, target["label"], goal_sequence
            )
        )

    def maybe_update_goal_from_detection(self, detections):
        if not self.update_goal_on_detection:
            return

        if self.current_goal_handle is None and not self.goal_response_pending:
            return

        if self.replan_attempted_for_current_goal:
            return

        if self.current_goal_source != "yaml":
            return

        if self.current_target is None or self.current_task is None:
            return

        goal_pose, detection = self.resolve_goal_pose_from_detections(
            self.current_target, detections
        )
        if goal_pose["source"] not in ("camera_map_point", "camera_already_near"):
            self.get_logger().info(
                f"Kamera hedefi goruldu ama guncelleme yapilamadi: "
                f"reason={goal_pose.get('fallback_reason')}"
            )
            return

        self.replan_attempted_for_current_goal = True
        self.send_nav_goal(
            self.current_target,
            self.current_task,
            goal_pose,
            detection,
            is_update=True,
        )

    def goal_response_callback(self, future, target_label, goal_sequence):
        if goal_sequence != self.active_goal_sequence:
            return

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
            lambda result: self.result_callback(result, goal_handle, goal_sequence)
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

    def result_callback(self, future, goal_handle, goal_sequence):
        if goal_sequence != self.active_goal_sequence:
            return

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
        self.current_target = None
        self.current_task = None
        self.current_target_color = None
        self.current_target_seen_reported = False
        self.current_goal_source = None
        self.replan_attempted_for_current_goal = False
        self.active_goal_sequence = 0

    def resolve_goal_pose(self, target, detection):
        yaml_goal = {
            "x": target["goal_x"],
            "y": target["goal_y"],
            "yaw": target["yaw"],
            "source": "yaml",
            "fallback_reason": None,
        }

        if not self.use_detected_map_goal:
            yaml_goal["fallback_reason"] = "detected_map_goal_disabled"
            return yaml_goal

        map_point = parse_map_point(detection, self.frame_id)
        if map_point is None:
            yaml_goal["fallback_reason"] = "missing_map_point"
            return yaml_goal

        detection_depth = self.get_detection_depth(detection)
        if detection_depth is not None and detection_depth < self.detected_goal_min_depth:
            yaml_goal["fallback_reason"] = "detected_point_too_close"
            return yaml_goal

        if map_point[2] < self.detected_goal_min_z:
            yaml_goal["fallback_reason"] = "detected_point_too_low"
            return yaml_goal

        robot_xy = self.get_robot_xy()
        if robot_xy is None:
            yaml_goal["fallback_reason"] = "missing_robot_tf"
            return yaml_goal

        object_x, object_y, object_z = map_point
        robot_x, robot_y = robot_xy
        dx = object_x - robot_x
        dy = object_y - robot_y
        distance = math.hypot(dx, dy)

        if distance <= self.detected_goal_standoff + 0.05:
            return {
                "x": robot_x,
                "y": robot_y,
                "yaw": math.atan2(dy, dx),
                "source": "camera_already_near",
                "object_x": object_x,
                "object_y": object_y,
                "object_z": object_z,
                "distance": distance,
                "fallback_reason": None,
            }

        unit_x = dx / distance
        unit_y = dy / distance
        goal_x = object_x - unit_x * self.detected_goal_standoff
        goal_y = object_y - unit_y * self.detected_goal_standoff
        yaw = math.atan2(object_y - goal_y, object_x - goal_x)

        return {
            "x": goal_x,
            "y": goal_y,
            "yaw": yaw,
            "source": "camera_map_point",
            "object_x": object_x,
            "object_y": object_y,
            "object_z": object_z,
            "fallback_reason": None,
        }

    def resolve_goal_pose_from_detections(self, target, detections):
        if not detections:
            return self.resolve_goal_pose(target, None), None

        fallback_pose = None
        fallback_detection = detections[0]

        for detection in detections:
            goal_pose = self.resolve_goal_pose(target, detection)
            if goal_pose["source"] in ("camera_map_point", "camera_already_near"):
                return goal_pose, detection

            if fallback_pose is None:
                fallback_pose = goal_pose

        return fallback_pose, fallback_detection

    def get_detection_depth(self, detection):
        if not isinstance(detection, dict):
            return None

        try:
            return float(detection["depth_m"])
        except (KeyError, TypeError, ValueError):
            return None

    def get_robot_xy(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.frame_id,
                self.robot_base_frame,
                Time(),
                timeout=Duration(seconds=0.05),
            )
        except TransformException as exc:
            self.get_logger().warn(
                f"Robot TF bulunamadi, YAML hedefine donuluyor: {exc}"
            )
            return None

        translation = transform.transform.translation
        return translation.x, translation.y

    def report_target_detection_state(self, target, detection, goal_pose):
        color = target.get("color")
        if color is None:
            self.get_logger().info(
                f"{target['label']} renkli kamera hedefi degil; "
                "bilinen koordinata gidilecek."
            )
            self.publish_target_observation("not_color_target", color)
            return

        if detection is None:
            self.get_logger().info(
                f"Kamera {target['label']} rengini henuz gormedi. "
                "Bilinen YAML koordinatina gidilecek."
            )
            self.publish_target_observation("not_seen", color)
            return

        self.current_target_seen_reported = goal_pose["source"] in (
            "camera_map_point",
            "camera_already_near",
        )
        self.get_logger().info(
            f"Kamera {target['label']} rengini komut oncesinde gordu "
            f"(x={detection.get('normalized_x')}, "
            f"area={detection.get('area_ratio')}, "
            f"confidence={detection.get('confidence')})."
        )

        if goal_pose["source"] == "camera_map_point":
            self.get_logger().info(
                f"Nav2 hedefi kamera map_point ile uretildi: "
                f"nesne=({goal_pose['object_x']:.2f}, {goal_pose['object_y']:.2f}, "
                f"{goal_pose['object_z']:.2f}), "
                f"hedef=({goal_pose['x']:.2f}, {goal_pose['y']:.2f})"
            )
            self.publish_target_observation("seen_using_map_goal", color, detection)
        elif goal_pose["source"] == "camera_already_near":
            self.get_logger().info(
                f"Kamera hedefine zaten yeterince yakin: "
                f"nesne=({goal_pose['object_x']:.2f}, {goal_pose['object_y']:.2f}, "
                f"{goal_pose['object_z']:.2f}), "
                f"mesafe={goal_pose['distance']:.2f}m. Mevcut konum korunacak."
            )
            self.publish_target_observation("already_near_map_goal", color, detection)
        else:
            self.get_logger().info(
                f"map_point kullanilamadi; YAML hedefine gidilecek. "
                f"position_status={detection.get('position_status', 'unknown')}, "
                f"reason={goal_pose.get('fallback_reason')}"
            )
            self.publish_target_observation("seen_using_yaml_goal", color, detection)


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
