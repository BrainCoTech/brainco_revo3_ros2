#!/usr/bin/env python3
"""ROS-only ViTai dashboard. Never imports the SDK or opens a capture device."""
import math
import os
import sys
import threading
import time

import numpy as np
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import WrenchStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image, PointCloud2, PointField
from std_srvs.srv import Trigger

from vitai_viewer_data import FINGERS, PRODUCTS, ViewerCache, matched_markers, describe_slip


class ViTaiViewerNode(Node):
    """Subscriptions run in one ROS executor thread; Qt only consumes snapshots."""
    def __init__(self, parameter_overrides=None):
        super().__init__("vitai_viewer", parameter_overrides=parameter_overrides)
        self.declare_parameter("hand_side", "right")
        self.declare_parameter("refresh_hz", 5.0)
        self.declare_parameter("stale_after_s", 2.0)
        # Confirmed force units are fixed labels; the viewer does not scale values.
        self.declare_parameter("xyz_z_unit", "unverified")
        self.units = {
            "force_unit": "N",
            "torque_unit": "N·m",
            "xyz_z_unit": str(self.get_parameter("xyz_z_unit").value).strip() or "unverified",
        }
        self.side = self.get_parameter("hand_side").value
        self.refresh_hz = float(self.get_parameter("refresh_hz").value)
        self.stale_after = float(self.get_parameter("stale_after_s").value)
        if self.side not in ("left", "right"):
            raise ValueError("hand_side must be left or right")
        if not (math.isfinite(self.refresh_hz) and 0 < self.refresh_hz <= 30
                and math.isfinite(self.stale_after) and self.stale_after > 0):
            raise ValueError("refresh_hz must be in (0, 30]; stale_after_s must be positive")
        self.cache = ViewerCache()
        self.calibration_clients = {}
        self.pending = {}
        self.request_lock = threading.Lock()
        self.subscribers = []
        # 图像只留最新帧；数值短队列吸收 GUI/GIL 调度抖动，仍有界且 best-effort。
        # 队列不能提高采集频率，也不能补回 DDS 已丢失的消息。
        image_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        numeric_qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        point_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        for finger in FINGERS:
            prefix = f"/revo3_{self.side}/vitai/{finger}"
            self.calibration_clients[finger] = self.create_client(Trigger, prefix + "/recalibrate")
            for product in PRODUCTS:
                if product in ("origin_markers", "marker_offsets"):
                    continue  # These fields now arrive together on /markers.
                kind = (CompressedImage if product == "raw_image" else Image if product == "depth_image"
                        else WrenchStamped if product == "force6d"
                        else DiagnosticArray if product == "slip_state" else PointCloud2)
                self.subscribers.append(self.create_subscription(
                    kind, prefix + "/" + product,
                    lambda msg, f=finger, p=product: self.receive(f, p, msg),
                    image_qos if kind in (CompressedImage, Image) else point_qos if kind is PointCloud2 else numeric_qos))
        self.timeout_timer = self.create_timer(0.2, self.expire_requests)

    @staticmethod
    def decode_compressed_rgb(message):
        """Decode JPEG/PNG with Qt, avoiding OpenCV's bundled Qt plugins."""
        image = QtGui.QImage.fromData(bytes(message.data))
        if image.isNull():
            raise ValueError("empty or malformed compressed RGB image")
        image = image.convertToFormat(QtGui.QImage.Format_RGB888)
        pointer = image.bits()
        pointer.setsize(image.byteCount())
        rows = np.frombuffer(pointer, dtype=np.uint8).reshape(
            image.height(), image.bytesPerLine()
        )
        return rows[:, :image.width() * 3].reshape(
            image.height(), image.width(), 3
        ).copy()

    @staticmethod
    def decode_depth_image(message):
        """Read a standard 32FC1 Image while respecting row padding and endian."""
        if message.encoding.upper() != "32FC1":
            raise ValueError(f"expected 32FC1 depth image, got {message.encoding!r}")
        if message.width <= 0 or message.height <= 0 or message.step < message.width * 4:
            raise ValueError("invalid 32FC1 depth image dimensions or step")
        payload = bytes(message.data)
        if len(payload) < message.height * message.step:
            raise ValueError("truncated 32FC1 depth image")
        value = np.ndarray(
            (message.height, message.width),
            dtype=">f4" if message.is_bigendian else "<f4",
            buffer=payload,
            strides=(message.step, 4),
        ).astype(np.float32, copy=True)
        if not np.isfinite(value).any():
            raise ValueError("32FC1 depth image has no finite pixels")
        return value

    @staticmethod
    def cloud_fields(message, names):
        """Read organized FLOAT32 clouds, respecting field offsets and row padding."""
        if message.width <= 0 or message.height <= 0:
            raise ValueError("empty point cloud")
        if message.point_step <= 0 or message.row_step < message.width * message.point_step:
            raise ValueError("invalid point cloud strides")
        if len(message.data) < message.height * message.row_step:
            raise ValueError("truncated point cloud data")
        fields = {field.name: field for field in message.fields}
        arrays = []
        for name in names:
            field = fields.get(name)
            if (field is None or field.datatype != PointField.FLOAT32 or field.count != 1
                    or field.offset < 0 or field.offset + 4 > message.point_step):
                raise ValueError(f"Missing or invalid FLOAT32 field: {name}")
            array = np.ndarray(
                (message.height, message.width),
                dtype=">f4" if message.is_bigendian else "<f4",
                buffer=message.data, offset=field.offset,
                strides=(message.row_step, message.point_step))
            arrays.append(array.reshape(-1))
        return np.column_stack(arrays).astype(float)

    def receive(self, finger, product, message):
        received = time.monotonic()  # Record callback entry, before conversion work.
        try:
            if product == "raw_image":
                value = self.decode_compressed_rgb(message)
            elif product == "depth_image":
                value = self.decode_depth_image(message)
            elif product == "force6d":
                w = message.wrench
                value = np.array([w.force.x, w.force.y, w.force.z,
                                  w.torque.x, w.torque.y, w.torque.z])
                if not np.isfinite(value).all():
                    raise ValueError("non-finite force/torque values")
            elif product == "slip_state":
                value = "; ".join(
                    f"{s.hardware_id}: {s.message}"for s in message.status)
            elif product == "markers" and isinstance(message, PointCloud2):
                values = self.cloud_fields(message, (
                    "origin_x", "origin_y", "current_x", "current_y", "offset_x", "offset_y"))
                for key, start in (("origin_markers", 0), ("markers", 2), ("marker_offsets", 4)):
                    points = values[:, start:start + 2]
                    if np.isnan(points).all():
                        # Publisher fills disabled/unavailable products with NaN.
                        self.cache.clear(finger, key)
                    elif not np.isfinite(points).all():
                        self.cache.reject(finger, key, "non-finite marker coordinates")
                    else:
                        value = np.column_stack((points, np.zeros(len(points))))
                        self.cache.put(finger, key, value, message.header, now=received)
                return
            else:
                if isinstance(message, PointCloud2):
                    value = self.cloud_fields(message, ("x", "y", "z"))
                else:
                    value = np.array([(p.x, p.y, p.z) for p in message.points], dtype=float).reshape(-1, 3)
                if not len(value) or not np.isfinite(value).all():
                    raise ValueError("empty or non-finite point cloud")
            self.cache.put(finger, product, value, message.header, now=received)
        except Exception as error:
            # Surface conversion errors in the selected panel without console floods.
            # A rejected message never refreshes the age of the last valid sample.
            self.cache.reject(finger, product, error)

    def recalibrate(self, finger):
        with self.request_lock:
            if finger in self.pending:
                return
            client = self.calibration_clients[finger]
            if not client.service_is_ready():
                self.cache.set_calibration(finger, "Service unavailable")
                return
            future = client.call_async(Trigger.Request())
            self.pending[finger] = (future, time.monotonic() + 5.0)
            self.cache.set_calibration(finger, "Waiting for service response...")

    def expire_requests(self):
        with self.request_lock:
            for finger, (future, deadline) in list(self.pending.items()):
                if future.done():
                    try:
                        result = future.result()
                        text = ("Queued (completion not reported)" if result.success else "Rejected")
                        self.cache.set_calibration(finger, text + ": " + result.message)
                    except Exception as error:
                        self.cache.set_calibration(finger, "Service error: " + str(error))
                elif time.monotonic() >= deadline:
                    future.cancel()
                    self.cache.set_calibration(finger, "Response timeout; calibration outcome unknown")
                else:
                    continue
                del self.pending[finger]


# GUI imports stay outside the acquisition node and never affect headless teleoperation.
from PyQt5 import QtCore, QtGui, QtWidgets
from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg
from matplotlib.figure import Figure
from matplotlib.cm import ScalarMappable
from matplotlib.colors import Normalize


class ImageTile(QtWidgets.QLabel):
    selected = QtCore.pyqtSignal()

    def mousePressEvent(self, event):
        if event.button() == QtCore.Qt.LeftButton:
            self.selected.emit()


class ViTaiViewerWindow(QtWidgets.QMainWindow):
    def __init__(self, node):
        super().__init__()
        # Qt text uses CJK when available; Matplotlib axes remain ASCII to avoid
        # per-frame font fallback warnings. Install fonts-noto-cjk for Chinese.
        font = self.font()
        families = set(QtGui.QFontDatabase().families())
        for family in ("Noto Sans CJK SC", "WenQuanYi Micro Hei", "WenQuanYi Zen Hei"):
            if family in families:
                font.setFamily(family)
                break
        font.setPointSize(9)
        self.setFont(font)
        self.node = node
        self.finger = "thumb"
        self._depth_key = None
        self._depth_display_range = {}
        self._depth_filtered = {}
        self._marker_key = None
        self._xyz_key = None
        self._xyz_limits = None
        self._tile_keys = {}
        self.setWindowTitle(f"Revo3 {node.side} — ViTai viewer")
        self.resize(1500, 960)
        root = QtWidgets.QWidget()
        self.setCentralWidget(root)
        layout = QtWidgets.QVBoxLayout(root)
        title = QtWidgets.QLabel(
            f"{node.side.upper()} HAND  |  Click a finger to inspect  |  r: recalibrate selected  |  ESC: close viewer")
        layout.addWidget(title)
        tiles = QtWidgets.QHBoxLayout()
        self.tiles, self.health = {}, {}
        for finger in FINGERS:
            column = QtWidgets.QVBoxLayout()
            label = QtWidgets.QLabel(finger.upper())
            image = ImageTile("No image")
            image.setAlignment(QtCore.Qt.AlignCenter)
            image.setMinimumSize(160, 110)
            image.setMaximumHeight(140)
            image.selected.connect(lambda f=finger: self.select_finger(f))
            health = QtWidgets.QLabel("No data")
            health.setWordWrap(True)
            column.addWidget(label)
            column.addWidget(image)
            column.addWidget(health)
            tiles.addLayout(column)
            self.tiles[finger], self.health[finger] = image, health
        layout.addLayout(tiles)

        body = QtWidgets.QHBoxLayout()
        self.tabs = QtWidgets.QTabWidget()
        self.large_image = QtWidgets.QLabel("No image")
        self.large_image.setAlignment(QtCore.Qt.AlignCenter)
        self.large_image.setMinimumSize(450, 330)
        self.tabs.addTab(self.large_image, "Raw image")
        self.large_depth = QtWidgets.QLabel("No depth image")
        self.large_depth.setAlignment(QtCore.Qt.AlignCenter)
        self.large_depth.setMinimumSize(450, 330)
        self.tabs.addTab(self.large_depth, "Depth image")
        self.marker_figure = Figure(figsize=(5, 4))
        self.marker_canvas = FigureCanvasQTAgg(self.marker_figure)
        self.marker_axis = self.marker_figure.add_subplot(111)
        # 保留 artist/坐标轴，避免每次 clear + tight_layout 的全量重建。
        self.marker_figure.subplots_adjust(left=0.13, right=0.97, bottom=0.12, top=0.79)
        self.marker_reference = self.marker_axis.scatter(
            [], [], s=30, c="#0072B2", marker="o", label="Reference", zorder=3)
        self.marker_current = self.marker_axis.scatter(
            [], [], s=30, c="#E69F00", marker="o", label="Current", zorder=4)
        self.marker_arrows = None
        self.marker_axis.plot([], [], color="#333333", label="Offset arrow")
        self.marker_axis.legend(loc="upper right", fontsize=8)
        self.marker_axis.set_xlabel("SDK x (pixels)")
        self.marker_axis.set_ylabel("SDK y (pixels)")
        self.marker_axis.set_aspect("equal", adjustable="box")
        self.tabs.addTab(self.marker_canvas, "Markers / offsets")
        self.xyz_figure = Figure(figsize=(5, 4))
        self.xyz_canvas = FigureCanvasQTAgg(self.xyz_figure)
        self.xyz_axis = self.xyz_figure.add_subplot(111, projection="3d")
        self.xyz_figure.subplots_adjust(left=0.02, right=0.84, bottom=0.08, top=0.90)
        self.xyz_points = None
        self.xyz_colors = ScalarMappable(norm=Normalize(0, 1), cmap="viridis")
        color_axis = self.xyz_figure.add_axes([0.85, 0.23, 0.025, 0.50])
        self.xyz_colorbar = self.xyz_figure.colorbar(self.xyz_colors, cax=color_axis)
        self.xyz_colorbar.set_label(f"Z ({node.units['xyz_z_unit']})", fontsize=8, labelpad=5)
        self.xyz_colorbar.ax.tick_params(labelsize=8, pad=2)
        self.xyz_axis.set_xlabel("X (pixels)")
        self.xyz_axis.set_ylabel("Y (pixels)")
        self.xyz_axis.set_zlabel(f"Z ({node.units['xyz_z_unit']})")
        self.tabs.addTab(self.xyz_canvas, "XYZ cloud")
        body.addWidget(self.tabs, 1)
        self.force_figure = Figure(figsize=(6, 4))
        self.force_figure.subplots_adjust(left=0.15, right=0.98, bottom=0.12, top=0.92, hspace=0.65)
        self.force_canvas = FigureCanvasQTAgg(self.force_figure)
        self.force_axes = self.force_figure.subplots(2, 1)
        self.force_lines = []
        for axis, labels in zip(self.force_axes, (("Fx", "Fy", "Fz"), ("Mx", "My", "Mz"))):
            self.force_lines.extend(axis.plot([], [], label=label)[0] for label in labels)
            axis.legend(loc="upper left", ncol=3)
            unit = node.units["force_unit" if labels[0] == "Fx" else "torque_unit"]
            axis.set_ylabel(f"{'Force' if labels[0] == 'Fx' else 'Torque'} ({unit})")
            axis.grid(alpha=0.25)
        for axis in self.force_axes:
            axis.set_xlabel("Time (s), 0 = now (ROS reception)", fontsize=9)
        self.force_values = QtWidgets.QLabel()
        self.force_values.setWordWrap(True)
        body.addWidget(self.force_canvas, 1)
        layout.addLayout(body, 1)
        layout.addWidget(self.force_values)
        self.legend_note = QtWidgets.QLabel(
            "Depth: grayscale, larger values = brighter; invalid pixels = black. "
            "Markers: blue = reference; orange = current; gray arrows = offset. "
            "XYZ: color represents Z; X and Y are pixels.")
        self.legend_note.setWordWrap(True)
        layout.addWidget(self.legend_note)
        self.details = QtWidgets.QLabel()
        self.details.setWordWrap(True)
        layout.addWidget(self.details)
        controls = QtWidgets.QHBoxLayout()
        controls.addWidget(QtWidgets.QLabel("Offset arrow scale:"))
        self.arrow_scale = QtWidgets.QDoubleSpinBox()
        self.arrow_scale.setRange(0.1, 100.0)
        self.arrow_scale.setValue(1.0)
        controls.addWidget(self.arrow_scale)
        controls.addStretch()
        for label, callback in (("Recalibrate selected (r)", self.recalibrate_selected),
                                ("Recalibrate all", self.recalibrate_all)):
            button = QtWidgets.QPushButton(label)
            button.clicked.connect(callback)
            controls.addWidget(button)
        layout.addLayout(controls)
        self.calibration_label = QtWidgets.QLabel("Before recalibration, keep the target fingertips contact-free.")
        self.calibration_label.setWordWrap(True)
        layout.addWidget(self.calibration_label)
        self.shortcuts = []
        for key, callback in (("R", self.recalibrate_selected), ("Escape", self.close)):
            shortcut = QtWidgets.QShortcut(QtGui.QKeySequence(key), self)
            shortcut.setAutoRepeat(False)
            shortcut.activated.connect(callback)
            self.shortcuts.append(shortcut)
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(round(1000 / node.refresh_hz))
        self.refresh()

    def select_finger(self, finger):
        self.finger = finger
        self.refresh()

    def recalibrate_selected(self):
        self.node.recalibrate(self.finger)
        self.refresh()

    def recalibrate_all(self):
        for finger in FINGERS:
            self.node.recalibrate(finger)
        self.refresh()

    @staticmethod
    def set_image(label, value):
        if value is None:
            label.clear()
            label.setText("No image")
            return
        array = np.ascontiguousarray(value, dtype=np.uint8)
        height, width = array.shape[:2]
        # QImage must own the buffer after this function returns.
        image = QtGui.QImage(array.data, width, height, array.strides[0], QtGui.QImage.Format_RGB888).copy()
        label.setPixmap(QtGui.QPixmap.fromImage(image).scaled(
            label.size(), QtCore.Qt.KeepAspectRatio, QtCore.Qt.SmoothTransformation))

    @staticmethod
    def depth_to_grayscale(value, display_min=0.0, display_max=1.0):
        """Map depth [0.0, 1.0] to grayscale [0, 255]."""
        if value is None:
            return None

        depth = np.asarray(value, dtype=np.float32)

        if depth.ndim != 2:
            return None

        valid_mask = np.isfinite(depth)

        if not valid_mask.any():
            return None

        if display_max <= display_min:
            return None

        gray = np.zeros(depth.shape, dtype=np.uint8)

        clipped = np.clip(
            depth[valid_mask],
            display_min,
            display_max,
        )

        normalized = (
            clipped - display_min
        ) / (
            display_max - display_min
        )

        gray[valid_mask] = (
            normalized * 255.0
        ).astype(np.uint8)

        return np.repeat(
            gray[:, :, None],
            3,
            axis=2
        )

    def health_text(self, sample, now):
        state, age, rate = sample.health(now, self.node.stale_after)
        if age is None:
            return "NO DATA (not received)"
        return f"{state}  {age:.1f}s old  {rate:.1f} Hz rx"

    def refresh(self):
        now = time.monotonic()
        snapshots = {f: self.node.cache.snapshot(f, include_history=(f == self.finger)) for f in FINGERS}
        for finger, (samples, _, _) in snapshots.items():
            image_sample = samples["raw_image"]
            tile_key = (image_sample.received, self.tiles[finger].width(), self.tiles[finger].height())
            if self._tile_keys.get(finger) != tile_key:
                self.set_image(self.tiles[finger], image_sample.value)
                self._tile_keys[finger] = tile_key
            self.tiles[finger].setStyleSheet(
                "border: 3px solid #268bd2;" if finger == self.finger else "border: 1px solid #888;")
            self.health[finger].setText("Image: " + self.health_text(samples["raw_image"], now)
                                       + "\nDepth: " + self.health_text(samples["depth_image"], now)
                                       + "\nForce: " + self.health_text(samples["force6d"], now))
        samples, history, _ = snapshots[self.finger]
        if self.tabs.currentIndex() == 0:
            self.set_image(self.large_image, samples["raw_image"].value)
        force = samples["force6d"]
        labels = ("Fx", "Fy", "Fz", "Mx", "My", "Mz")
        values = ["—"] * 6 if force.value is None else [f"{v:.4g}" for v in force.value]
        # Qt 自动换行，六个当前数值不再挤进 Matplotlib 标题导致右侧裁切。
        self.force_values.setText(
            f"{self.finger} | " + self.health_text(force, now) + "\n"
            + "   ".join(f"{k}={v}" for k, v in zip(labels[:3], values[:3]))
            + f" [{self.node.units['force_unit']}]     "
            + "   ".join(f"{k}={v}" for k, v in zip(labels[3:], values[3:]))
            + f" [{self.node.units['torque_unit']}]")
        self.force_axes[0].set_title(f"{self.finger}: Fx / Fy / Fz")
        self.force_axes[1].set_title("Mx / My / Mz")
        visible = [(t, v) for t, v in history if now - t <= 20]
        # 只构造一次时间/数据矩阵，六条曲线复用；保留真实接收空档。
        xs, rows, previous = [], [], None
        for t, v in visible:
            if previous is not None and t - previous > self.node.stale_after:
                xs.append(float("nan")); rows.append([float("nan")] * 6)
            xs.append(t - now); rows.append(v); previous = t
        matrix = np.asarray(rows).reshape(-1, 6)
        for i, line in enumerate(self.force_lines):
            line.set_data(xs, matrix[:, i])
        for axis in self.force_axes:
            axis.relim(); axis.autoscale_view(scalex=False)
            axis.set_xlim(-20, 0)
        self.force_canvas.draw_idle()
        if self.tabs.currentIndex() == 1:
            self.draw_depth(samples, now)
        elif self.tabs.currentIndex() == 2:
            self.draw_markers(samples, now)
        elif self.tabs.currentIndex() == 3:
            self.draw_xyz(samples, now)
        errors = [f"{key}: {s.error}" for key, s in samples.items() if s.error]
        self.details.setText(
            f"Selected: {self.finger} | Image: {self.health_text(samples['raw_image'], now)}\n"
            f"Depth: {self.health_text(samples['depth_image'], now)}\n"
            f"Slip: {samples['slip_state'].value or 'No data'} ({self.health_text(samples['slip_state'], now)})\n"
            + "; ".join(errors))
        actions = [f"{f}: {entry[2]}" for f, entry in snapshots.items() if entry[2]]
        self.calibration_label.setText("\n".join(actions) if actions else
                                       "Before recalibration, keep the target fingertips contact-free.")

    def draw_depth(self, samples, now):
        sample = samples["depth_image"]
        key = (self.finger, sample.received, self.large_depth.width(), self.large_depth.height())
        if key != self._depth_key:
            self.set_image(
                self.large_depth,
                self.depth_to_grayscale(sample.value)
            )
            self._depth_key = key

    def draw_markers(self, samples, now):
        axis = self.marker_axis
        origin, current, offsets = (samples[k] for k in ("origin_markers", "markers", "marker_offsets"))
        paired = matched_markers(origin, offsets)
        key = (self.finger, origin.received, current.received, offsets.received, self.arrow_scale.value())
        if key != self._marker_key:
            arrays = []
            for sample, artist in ((origin, self.marker_reference), (current, self.marker_current)):
                points = np.empty((0, 2)) if sample.value is None else sample.value[:, :2]
                artist.set_offsets(points)
                if len(points): arrays.append(points)
            if self.marker_arrows is not None:
                self.marker_arrows.remove()
                self.marker_arrows = None
            if paired:
                step = max(1, math.ceil(len(origin.value) / 400))
                a, b = origin.value[::step], offsets.value[::step] * self.arrow_scale.value()
                self.marker_arrows = axis.quiver(
                    a[:, 0], a[:, 1], b[:, 0], b[:, 1], angles="xy", scale_units="xy",
                    scale=1, color="#333333", width=0.003, zorder=2)
                arrays.append((a + b)[:, :2])
            if arrays:
                points = np.concatenate(arrays)
                lo, hi = points.min(axis=0), points.max(axis=0)
                margin = np.maximum((hi - lo) * 0.08, 1)
                axis.set_xlim(lo[0] - margin[0], hi[0] + margin[0])
                axis.set_ylim(hi[1] + margin[1], lo[1] - margin[1])
            self._marker_key = key
        axis.set_title("Current: " + self.health_text(current, now) + "\n"
                       + "Reference: " + self.health_text(origin, now) + "\n"
                       + "Offsets: " + self.health_text(offsets, now)
                       + ("" if paired else " | Reference/offsets unavailable or timestamps differ"), fontsize=8)
        self.marker_canvas.draw_idle()

    def draw_xyz(self, samples, now):
        sample = samples["vector"]
        key = (self.finger, sample.received)
        if key != self._xyz_key:
            if self._xyz_key is None or self._xyz_key[0] != self.finger:
                self._xyz_limits = None
            if self.xyz_points is not None:
                self.xyz_points.remove()
                self.xyz_points = None
            if sample.value is not None:
                step = max(1, math.ceil(len(sample.value) / 2000))
                points = sample.value[::step]
                low, high = float(points[:, 2].min()), float(points[:, 2].max())
                if high - low < 1e-12:
                    margin = max(abs(low) * 0.01, 1e-6)
                    low, high = low - margin, high + margin
                # 同一指尖色域只扩展，不逐帧收缩；相同颜色不会因微小波动反复跳变。
                # 切换指尖重置，色条始终显示实际范围；不假定 Z 的物理单位。
                if self._xyz_limits is not None:
                    low, high = min(low, self._xyz_limits[0]), max(high, self._xyz_limits[1])
                self._xyz_limits = (low, high)
                self.xyz_colors.set_norm(Normalize(low, high))
                self.xyz_points = self.xyz_axis.scatter(
                    points[:, 0], points[:, 1], points[:, 2], c=points[:, 2], s=9,
                    cmap=self.xyz_colors.cmap, norm=self.xyz_colors.norm, depthshade=False)
                self.xyz_axis.auto_scale_xyz(points[:, 0], points[:, 1], points[:, 2])
            self._xyz_key = key
        # 不清空坐标轴，保留鼠标调整的观察角度；关闭深度着色以使点色准确对应色条。
        self.xyz_axis.set_title("Color = Z | " + self.health_text(sample, now), fontsize=9)
        self.xyz_canvas.draw_idle()

    def closeEvent(self, event):
        # Closing the subscriber window never stops the acquisition node/hardware.
        self.timer.stop()
        event.accept()


def main(args=None):
    import signal
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")
            or os.environ.get("QT_QPA_PLATFORM") == "offscreen"):
        raise SystemExit("ViTai viewer needs a desktop display (DISPLAY/WAYLAND_DISPLAY). Run it on a ROS-connected desktop.")
    rclpy.init(args=args)
    node = None
    executor = None
    thread = None
    try:
        # Do not pass ROS CLI remaps/parameters to Qt's own argument parser.
        app = QtWidgets.QApplication.instance() or QtWidgets.QApplication([sys.argv[0]])
        node = ViTaiViewerNode()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        thread = threading.Thread(target=executor.spin, name="vitai-viewer-ros", daemon=True)
        thread.start()
        window = ViTaiViewerWindow(node)
        signal.signal(signal.SIGINT, lambda *_: window.close())
        window.show()
        app.exec_()
    finally:
        if executor is not None:
            executor.shutdown(timeout_sec=2.0)
        if thread is not None:
            thread.join(timeout=2.0)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
