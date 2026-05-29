#!/usr/bin/env python3

import json
import math
import struct

import rclpy
from geometry_msgs.msg import Point
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo
from sensor_msgs.msg import Image
from std_msgs.msg import String
from tf2_ros import Buffer
from tf2_ros import TransformException
from tf2_ros import TransformListener


COLOR_LABELS = {
    "red": "kirmizi hedef",
    "blue": "mavi hedef",
    "green": "yesil hedef",
}


def classify_color(r, g, b):
    if r > 120 and r > g * 1.45 and r > b * 1.45:
        return "red"
    if b > 120 and b > r * 1.35 and b > g * 1.20:
        return "blue"
    if g > 100 and g > r * 1.30 and g > b * 1.30:
        return "green"
    return None


def read_rgb(data, offset, encoding):
    if encoding in ("rgb8", "RGB8"):
        return data[offset], data[offset + 1], data[offset + 2]
    if encoding in ("bgr8", "BGR8"):
        return data[offset + 2], data[offset + 1], data[offset]
    if encoding in ("rgba8", "RGBA8"):
        return data[offset], data[offset + 1], data[offset + 2]
    if encoding in ("bgra8", "BGRA8"):
        return data[offset + 2], data[offset + 1], data[offset]
    raise ValueError(f"Desteklenmeyen image encoding: {encoding}")


def bytes_per_pixel(encoding):
    if encoding in ("rgb8", "RGB8", "bgr8", "BGR8"):
        return 3
    if encoding in ("rgba8", "RGBA8", "bgra8", "BGRA8"):
        return 4
    raise ValueError(f"Desteklenmeyen image encoding: {encoding}")


def read_depth_meters(data, offset, encoding):
    if encoding == "32FC1":
        return float(struct.unpack_from("<f", data, offset)[0])
    if encoding in ("16UC1", "mono16"):
        return float(struct.unpack_from("<H", data, offset)[0]) / 1000.0
    raise ValueError(f"Desteklenmeyen depth encoding: {encoding}")


def depth_bytes_per_pixel(encoding):
    if encoding == "32FC1":
        return 4
    if encoding in ("16UC1", "mono16"):
        return 2
    raise ValueError(f"Desteklenmeyen depth encoding: {encoding}")


def rotate_vector(quaternion, vector):
    q_vec = (quaternion.x, quaternion.y, quaternion.z)
    uv = cross(q_vec, vector)
    uuv = cross(q_vec, uv)
    return (
        vector[0] + 2.0 * (quaternion.w * uv[0] + uuv[0]),
        vector[1] + 2.0 * (quaternion.w * uv[1] + uuv[1]),
        vector[2] + 2.0 * (quaternion.w * uv[2] + uuv[2]),
    )


def cross(left, right):
    return (
        left[1] * right[2] - left[2] * right[1],
        left[2] * right[0] - left[0] * right[2],
        left[0] * right[1] - left[1] * right[0],
    )


def component_neighbors(ix, iy, width, height):
    if ix > 0:
        yield ix - 1, iy
    if ix + 1 < width:
        yield ix + 1, iy
    if iy > 0:
        yield ix, iy - 1
    if iy + 1 < height:
        yield ix, iy + 1


class ColorDetectorNode(Node):
    def __init__(self):
        super().__init__("color_detector_node")

        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("depth_topic", "/camera/depth/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("depth_camera_info_topic", "/camera/depth/camera_info")
        self.declare_parameter("detection_topic", "/smart_robot/color_detections")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("sample_step", 4)
        self.declare_parameter("min_area_ratio", 0.002)
        self.declare_parameter("depth_window_radius", 4)
        self.declare_parameter("min_depth", 0.1)
        self.declare_parameter("max_depth", 8.0)

        self.image_topic = self.get_parameter("image_topic").value
        self.depth_topic = self.get_parameter("depth_topic").value
        self.camera_info_topic = self.get_parameter("camera_info_topic").value
        self.depth_camera_info_topic = self.get_parameter("depth_camera_info_topic").value
        self.detection_topic = self.get_parameter("detection_topic").value
        self.map_frame = self.get_parameter("map_frame").value
        self.sample_step = max(1, int(self.get_parameter("sample_step").value))
        self.min_area_ratio = float(self.get_parameter("min_area_ratio").value)
        self.depth_window_radius = max(
            0, int(self.get_parameter("depth_window_radius").value)
        )
        self.min_depth = float(self.get_parameter("min_depth").value)
        self.max_depth = float(self.get_parameter("max_depth").value)

        self.publisher = self.create_publisher(String, self.detection_topic, 10)
        self.create_subscription(Image, self.image_topic, self.image_callback, 10)
        self.create_subscription(Image, self.depth_topic, self.depth_callback, 10)
        self.create_subscription(
            CameraInfo, self.camera_info_topic, self.camera_info_callback, 10
        )
        if self.depth_camera_info_topic != self.camera_info_topic:
            self.create_subscription(
                CameraInfo,
                self.depth_camera_info_topic,
                self.camera_info_callback,
                10,
            )
        self.create_timer(1.0, self.log_latest_detections)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.latest_detections = []
        self.latest_depth_msg = None
        self.latest_camera_info = None
        self.last_error = None
        self.last_tf_error = None

        self.get_logger().info(
            f"Color detector hazir. Image: {self.image_topic}, "
            f"depth: {self.depth_topic}, detections: {self.detection_topic}, "
            f"sample_step={self.sample_step}"
        )

    def depth_callback(self, msg):
        self.latest_depth_msg = msg

    def camera_info_callback(self, msg):
        self.latest_camera_info = msg

    def image_callback(self, msg):
        try:
            detections = self.detect_colors(msg)
        except ValueError as exc:
            error = str(exc)
            if error != self.last_error:
                self.get_logger().warn(error)
                self.last_error = error
            return

        self.latest_detections = detections
        payload = {
            "frame_id": msg.header.frame_id,
            "stamp": {
                "sec": msg.header.stamp.sec,
                "nanosec": msg.header.stamp.nanosec,
            },
            "image_width": msg.width,
            "image_height": msg.height,
            "detections": detections,
        }

        ros_msg = String()
        ros_msg.data = json.dumps(payload, ensure_ascii=False)
        self.publisher.publish(ros_msg)

    def detect_colors(self, msg):
        bpp = bytes_per_pixel(msg.encoding)
        data = msg.data
        xs = list(range(0, msg.width, self.sample_step))
        ys = list(range(0, msg.height, self.sample_step))
        grid_width = len(xs)
        grid_height = len(ys)
        color_grid = [[None for _ in range(grid_width)] for _ in range(grid_height)]
        total_samples = 0

        for iy, y in enumerate(ys):
            row_offset = y * msg.step
            for ix, x in enumerate(xs):
                offset = row_offset + x * bpp
                if offset + bpp > len(data):
                    continue

                r, g, b = read_rgb(data, offset, msg.encoding)
                total_samples += 1
                color_grid[iy][ix] = classify_color(r, g, b)

        if total_samples == 0:
            return []

        components = self.find_color_components(color_grid, xs, ys)
        detections = []
        for component in components:
            color = component["color"]
            stat = component["stats"]
            if stat["count"] == 0:
                continue

            area_ratio = stat["count"] / total_samples
            if area_ratio < self.min_area_ratio:
                continue

            pixel_x = stat["x"] / stat["count"]
            pixel_y = stat["y"] / stat["count"]
            detections.append({
                "color": color,
                "label": COLOR_LABELS[color],
                "pixel_x": round(pixel_x, 1),
                "pixel_y": round(pixel_y, 1),
                "normalized_x": round((pixel_x / max(1, msg.width - 1)) * 2.0 - 1.0, 3),
                "normalized_y": round((pixel_y / max(1, msg.height - 1)) * 2.0 - 1.0, 3),
                "area_ratio": round(area_ratio, 5),
                "confidence": round(min(1.0, area_ratio / 0.03), 3),
            })
            self.add_3d_position(detections[-1], pixel_x, pixel_y)

        detections.sort(
            key=lambda item: (
                item.get("position_status") == "map_point_ready",
                item.get("map_point", {}).get("z", -999.0),
                item["area_ratio"],
            ),
            reverse=True,
        )
        return detections

    def find_color_components(self, color_grid, xs, ys):
        height = len(color_grid)
        width = len(color_grid[0]) if height > 0 else 0
        visited = [[False for _ in range(width)] for _ in range(height)]
        components = []

        for iy in range(height):
            for ix in range(width):
                color = color_grid[iy][ix]
                if color is None or visited[iy][ix]:
                    continue

                stack = [(ix, iy)]
                visited[iy][ix] = True
                stats = {"count": 0, "x": 0, "y": 0}

                while stack:
                    current_x, current_y = stack.pop()
                    stats["count"] += 1
                    stats["x"] += xs[current_x]
                    stats["y"] += ys[current_y]

                    for next_x, next_y in component_neighbors(
                        current_x, current_y, width, height
                    ):
                        if visited[next_y][next_x]:
                            continue
                        if color_grid[next_y][next_x] != color:
                            continue

                        visited[next_y][next_x] = True
                        stack.append((next_x, next_y))

                components.append({"color": color, "stats": stats})

        return components

    def add_3d_position(self, detection, pixel_x, pixel_y):
        detection["position_status"] = "waiting_for_depth"
        if self.latest_depth_msg is None:
            return

        detection["position_status"] = "waiting_for_camera_info"
        if self.latest_camera_info is None:
            return

        depth = self.get_depth_at(pixel_x, pixel_y)
        detection["position_status"] = "no_valid_depth_at_target"
        if depth is None:
            return

        camera_point = self.project_pixel_to_camera(pixel_x, pixel_y, depth)
        detection["position_status"] = "invalid_camera_info"
        if camera_point is None:
            return

        detection["depth_m"] = round(depth, 3)
        detection["camera_point"] = {
            "frame_id": self.latest_camera_info.header.frame_id,
            "x": round(camera_point.x, 3),
            "y": round(camera_point.y, 3),
            "z": round(camera_point.z, 3),
        }

        detection["position_status"] = "waiting_for_map_tf"
        map_point = self.transform_point_to_map(camera_point)
        if map_point is not None:
            detection["map_point"] = {
                "frame_id": self.map_frame,
                "x": round(map_point.x, 3),
                "y": round(map_point.y, 3),
                "z": round(map_point.z, 3),
            }
            detection["position_status"] = "map_point_ready"

    def get_depth_at(self, pixel_x, pixel_y):
        if self.latest_depth_msg is None:
            return None

        msg = self.latest_depth_msg
        try:
            bpp = depth_bytes_per_pixel(msg.encoding)
        except ValueError as exc:
            error = str(exc)
            if error != self.last_error:
                self.get_logger().warn(error)
                self.last_error = error
            return None

        cx = int(round(pixel_x))
        cy = int(round(pixel_y))
        values = []

        for y in range(cy - self.depth_window_radius, cy + self.depth_window_radius + 1):
            if y < 0 or y >= msg.height:
                continue

            row_offset = y * msg.step
            for x in range(cx - self.depth_window_radius, cx + self.depth_window_radius + 1):
                if x < 0 or x >= msg.width:
                    continue

                offset = row_offset + x * bpp
                if offset + bpp > len(msg.data):
                    continue

                depth = read_depth_meters(msg.data, offset, msg.encoding)
                if (
                    math.isfinite(depth)
                    and self.min_depth <= depth <= self.max_depth
                    and depth > 0.0
                ):
                    values.append(depth)

        if not values:
            return None

        values.sort()
        return values[len(values) // 2]

    def project_pixel_to_camera(self, pixel_x, pixel_y, depth):
        info = self.latest_camera_info
        fx = info.k[0]
        fy = info.k[4]
        cx = info.k[2]
        cy = info.k[5]

        if fx == 0.0 or fy == 0.0:
            return None

        point = Point()
        point.x = (pixel_x - cx) * depth / fx
        point.y = (pixel_y - cy) * depth / fy
        point.z = depth
        return point

    def transform_point_to_map(self, camera_point):
        source_frame = self.latest_camera_info.header.frame_id
        if not source_frame:
            source_frame = self.latest_depth_msg.header.frame_id

        if not source_frame:
            return None

        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame,
                source_frame,
                Time(),
                timeout=Duration(seconds=0.05),
            )
        except TransformException as exc:
            error = str(exc)
            if error != self.last_tf_error:
                self.get_logger().debug(f"TF donusumu bekleniyor: {error}")
                self.last_tf_error = error
            return None

        rotated = rotate_vector(
            transform.transform.rotation,
            (camera_point.x, camera_point.y, camera_point.z),
        )
        translated = transform.transform.translation

        point = Point()
        point.x = rotated[0] + translated.x
        point.y = rotated[1] + translated.y
        point.z = rotated[2] + translated.z
        return point

    def log_latest_detections(self):
        if not self.latest_detections:
            return

        summary = ", ".join(
            f"{item['color']} x={item['normalized_x']} area={item['area_ratio']} "
            f"pos={item.get('position_status', 'none')}"
            for item in self.latest_detections
        )
        self.get_logger().info(f"Algilanan renkli hedefler: {summary}")


def main(args=None):
    rclpy.init(args=args)
    node = ColorDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
