#!/usr/bin/env python3

import json

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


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


class ColorDetectorNode(Node):
    def __init__(self):
        super().__init__("color_detector_node")

        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("detection_topic", "/smart_robot/color_detections")
        self.declare_parameter("sample_step", 4)
        self.declare_parameter("min_area_ratio", 0.002)

        self.image_topic = self.get_parameter("image_topic").value
        self.detection_topic = self.get_parameter("detection_topic").value
        self.sample_step = max(1, int(self.get_parameter("sample_step").value))
        self.min_area_ratio = float(self.get_parameter("min_area_ratio").value)

        self.publisher = self.create_publisher(String, self.detection_topic, 10)
        self.create_subscription(Image, self.image_topic, self.image_callback, 10)
        self.create_timer(1.0, self.log_latest_detections)

        self.latest_detections = []
        self.last_error = None

        self.get_logger().info(
            f"Color detector hazir. Image: {self.image_topic}, "
            f"detections: {self.detection_topic}, sample_step={self.sample_step}"
        )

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
        stats = {
            "red": {"count": 0, "x": 0, "y": 0},
            "blue": {"count": 0, "x": 0, "y": 0},
            "green": {"count": 0, "x": 0, "y": 0},
        }

        total_samples = 0
        for y in range(0, msg.height, self.sample_step):
            row_offset = y * msg.step
            for x in range(0, msg.width, self.sample_step):
                offset = row_offset + x * bpp
                if offset + bpp > len(data):
                    continue

                r, g, b = read_rgb(data, offset, msg.encoding)
                color = classify_color(r, g, b)
                total_samples += 1

                if color is None:
                    continue

                stats[color]["count"] += 1
                stats[color]["x"] += x
                stats[color]["y"] += y

        if total_samples == 0:
            return []

        detections = []
        for color, stat in stats.items():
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

        detections.sort(key=lambda item: item["area_ratio"], reverse=True)
        return detections

    def log_latest_detections(self):
        if not self.latest_detections:
            return

        summary = ", ".join(
            f"{item['color']} x={item['normalized_x']} area={item['area_ratio']}"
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
