#!/usr/bin/env python3
"""Publish a left-hand tactile heat-map as sensor_msgs/CompressedImage.

The packaged 1600x1600 background and pixel map are derived from the
calibrated left-hand tactile URDF. SDK point n maps to the URDF taxel n; side
points have null coordinates and are deliberately not drawn.
"""

from __future__ import annotations

import json
import math
import time
from io import BytesIO
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from PIL import Image, ImageDraw
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from revo3_driver.msg import TouchFrame, TouchModuleData
from sensor_msgs.msg import CompressedImage


EXPECTED_LAYOUTS = {
    0: ("mt_palm_36", 36, set()),
    2: ("mt_thumbpad_57", 57, {44, 45, 48, 57}),
    4: ("mt_fingerpad_52", 52, {11, 43, 52}),
    6: ("mt_fingerpad_52", 52, {11, 43, 52}),
    8: ("mt_fingerpad_52", 52, {11, 43, 52}),
    10: ("mt_fingerpad_52", 52, {11, 43, 52}),
}


def load_assets(asset_dir: Path):
    background_path = asset_dir / "left_taxels_1600.png"
    pixel_map_path = asset_dir / "left_taxel_pixels.json"
    with Image.open(background_path) as source:
        background = source.convert("RGB")
    with pixel_map_path.open(encoding="utf-8") as stream:
        document = json.load(stream)

    if document.get("hand_side") != "left" or tuple(document.get("image_size", ())) != background.size:
        raise ValueError("left tactile background and pixel-map metadata do not match")
    if background.size != (1600, 1600):
        raise ValueError(f"expected a 1600x1600 background, got {background.size}")

    raw_modules = document.get("module_points", {})
    if {int(key) for key in raw_modules} != set(EXPECTED_LAYOUTS):
        raise ValueError("pixel map does not contain exactly the six main-link modules")
    module_points = {}
    visible_count = 0
    for module_id, (_, point_count, excluded_numbers) in EXPECTED_LAYOUTS.items():
        positions = raw_modules[str(module_id)]
        if len(positions) != point_count:
            raise ValueError(f"module {module_id} pixel-map length is not {point_count}")
        for point_number, position in enumerate(positions, start=1):
            if point_number in excluded_numbers:
                if position is not None:
                    raise ValueError(f"module {module_id} side point {point_number} is not null")
                continue
            if (not isinstance(position, list) or len(position) != 2 or
                not all(isinstance(value, int) for value in position)):
                raise ValueError(f"module {module_id} point {point_number} has no pixel coordinate")
            x, y = position
            if not (0 <= x < background.width and 0 <= y < background.height):
                raise ValueError(f"module {module_id} point {point_number} lies outside the image")
            visible_count += 1
        module_points[module_id] = positions
    if visible_count != 285:
        raise ValueError(f"expected 285 visible taxels, got {visible_count}")
    return background, module_points


def decode_frame(frame: TouchFrame, module_points, threshold_mn: float):
    """Return visible pressed points keyed by (module_id, zero-based SDK index)."""
    forces = {}
    problems = []
    seen = set()
    for module in frame.modules:
        module_id = int(module.module_id)
        expected = EXPECTED_LAYOUTS.get(module_id)
        if expected is None:
            continue
        if module_id in seen:
            problems.append(f"duplicate module_id={module_id}")
            continue
        seen.add(module_id)
        layout_id, point_count, _ = expected
        if module.layout_id != layout_id or int(module.point_count) != point_count:
            problems.append(
                f"module_id={module_id}: expected {layout_id}/{point_count}, "
                f"got {module.layout_id}/{module.point_count}"
            )
            continue
        if int(module.sample_state) != TouchModuleData.SAMPLE_VALID:
            continue
        if len(module.points) != point_count:
            problems.append(
                f"module_id={module_id}: valid sample has {len(module.points)} points, "
                f"expected {point_count}"
            )
            continue
        for sdk_index, coordinate in enumerate(module_points[module_id]):
            if coordinate is not None:
                force_mn = int(module.points[sdk_index])
                if force_mn > threshold_mn:
                    forces[(module_id, sdk_index)] = force_mn
    return forces, problems


def draw_forces(background, module_points, forces, threshold_mn, full_scale_mn):
    image = background.copy()
    draw = ImageDraw.Draw(image)
    for (module_id, sdk_index), force_mn in forces.items():
        x, y = module_points[module_id][sdk_index]
        fraction = min(1.0, max(0.0, (force_mn - threshold_mn) / (full_scale_mn - threshold_mn)))
        radius = round(12 + 24 * math.sqrt(fraction))
        width = round(2 + 3 * fraction)
        color = (255, round(150 * (1.0 - fraction)), 0)
        draw.ellipse(
            (x - radius, y - radius, x + radius, y + radius),
            outline=color, width=width,
        )
    return image


def encode_image(image, compression: str, jpeg_quality: int):
    output = BytesIO()
    if compression == "png":
        image.save(output, format="PNG", compress_level=1)
    else:
        image.save(output, format="JPEG", quality=jpeg_quality, subsampling=0)
    return output.getvalue()


class LeftTouchImageNode(Node):
    def __init__(self):
        super().__init__("left_touch_image_node")
        self.declare_parameter("input_topic", "/revo3_left/touch/frame")
        self.declare_parameter("output_topic", "/revo3_left/touch/image/compressed")
        self.declare_parameter("publish_hz", 10.0)
        self.declare_parameter("threshold_mn", 100.0)
        self.declare_parameter("full_scale_mn", 3000.0)
        self.declare_parameter("compression", "png")
        self.declare_parameter("jpeg_quality", 90)
        self.declare_parameter("stale_after_s", 1.0)

        self._input_topic = str(self.get_parameter("input_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)
        publish_hz = float(self.get_parameter("publish_hz").value)
        self._threshold_mn = float(self.get_parameter("threshold_mn").value)
        self._full_scale_mn = float(self.get_parameter("full_scale_mn").value)
        self._compression = str(self.get_parameter("compression").value).lower()
        self._jpeg_quality = int(self.get_parameter("jpeg_quality").value)
        self._stale_after_s = float(self.get_parameter("stale_after_s").value)
        if not (0 <= self._threshold_mn < self._full_scale_mn):
            raise ValueError("threshold_mn must be non-negative and below full_scale_mn")
        if publish_hz <= 0 or self._stale_after_s <= 0:
            raise ValueError("publish_hz and stale_after_s must be positive")
        if self._compression not in ("png", "jpeg"):
            raise ValueError("compression must be png or jpeg")
        if not 1 <= self._jpeg_quality <= 100:
            raise ValueError("jpeg_quality must be between 1 and 100")

        asset_dir = Path(get_package_share_directory("revo3_driver")) / "config" / "tactile_image"
        self._background, self._module_points = load_assets(asset_dir)
        input_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )
        output_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._publisher = self.create_publisher(CompressedImage, output_topic, output_qos)
        self._subscription = self.create_subscription(
            TouchFrame, self._input_topic, self._on_frame, input_qos,
        )
        self._timer = self.create_timer(1.0 / publish_hz, self._publish_latest)
        self._latest_forces = {}
        self._pending_peaks = {}
        self._latest_stamp = None
        self._last_received_at = None
        self._stale = True
        self._dirty = True  # Publish the blank background once for late subscribers.
        self._warned = set()
        self.get_logger().info(
            f"{self._input_topic} -> {output_topic}, 1600x1600 {self._compression}, "
            f"{publish_hz:g} Hz maximum"
        )

    def _on_frame(self, frame: TouchFrame):
        forces, problems = decode_frame(frame, self._module_points, self._threshold_mn)
        for problem in problems:
            if problem not in self._warned:
                self.get_logger().warning(problem)
                self._warned.add(problem)
        self._latest_forces = forces
        for key, value in forces.items():
            self._pending_peaks[key] = max(value, self._pending_peaks.get(key, 0))
        self._latest_stamp = frame.header.stamp
        self._last_received_at = time.monotonic()
        self._stale = False
        self._dirty = True

    def _publish_latest(self):
        if self._last_received_at is not None and time.monotonic() - self._last_received_at > self._stale_after_s:
            if not self._stale:
                self._latest_forces = {}
                self._pending_peaks = {}
                self._latest_stamp = None
                self._stale = True
                self._dirty = True
        if not self._dirty:
            return

        forces = self._pending_peaks or self._latest_forces
        image = draw_forces(
            self._background, self._module_points, forces,
            self._threshold_mn, self._full_scale_mn,
        )
        message = CompressedImage()
        message.header.stamp = self._latest_stamp or self.get_clock().now().to_msg()
        message.header.frame_id = "revo3_left_touch_map"
        message.format = self._compression
        message.data = encode_image(image, self._compression, self._jpeg_quality)
        self._publisher.publish(message)
        self._pending_peaks = {}
        self._dirty = forces != self._latest_forces


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = LeftTouchImageNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
