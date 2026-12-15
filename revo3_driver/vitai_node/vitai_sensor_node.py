#!/usr/bin/env python3
# Copyright (c) 2025 BrainCo
# SPDX-License-Identifier: Apache-2.0
"""One ROS node manages vision sensors belonging to either or both Revo3 hands.

Each finger owns one SDK collector, one message-preparation worker, and independent
publication scheduler threads. SDK results overwrite latest-only caches. Message
conversion is completed before publication. Each ROS topic then republishes the
latest prepared message at its configured rate using an absolute monotonic clock,
so acquisition/conversion delays only make data older; they do not block the topic
publication scheduler. Message stamps remain the original acquisition timestamps.
"""

from collections import deque
import math
import os
import select
import signal
import termios
import threading
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import WrenchStamped
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data)
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CompressedImage, Image, PointCloud2, PointField
from std_srvs.srv import Trigger

from revo3_driver.msg import HandVisionState
from vitai_backend import ViTaiBackend
from vision_touch_routing import resolve_devices


# SDK 产品 -> (独立开关、话题后缀、消息转换类型)。关闭后不建发布器、不请求产品。
PRODUCTS = {
    "RAW_IMG": ("publish_raw_image", "raw_image", "compressed_jpeg"),
    # DEPTH_MAP is the ViTai SDK enum name. 
    "DEPTH_MAP": ("publish_depth_image", "depth_image", "image_32fc1"),
    # Three 2D marker products are collected independently according to the
    # existing switches, but published together as one PointCloud2 on /markers.
    "MARKER_ORIGIN_VECTOR": ("publish_origin_markers", "origin_markers", "marker2d_part"),
    "MARKER_CURRENT_VECTOR": ("publish_markers", "markers", "marker2d_part"),
    "MARKER_OFFSET_VECTOR": ("publish_marker_offsets", "marker_offsets", "marker2d_part"),
    # XYZ remains a separate standard PointCloud2.
    "XYZ_VECTOR": ("publish_xyz_vector", "vector", "pointcloud2_xyz"),
    "FORCE6D_VECTOR": ("publish_force6d", "force6d", "wrench"),
    "SLIP_STATE": ("publish_slip_state", "slip_state", "slip"),
}
PRODUCT_RATE_PARAMETERS = {
    "RAW_IMG": "image_rate_hz",
    "DEPTH_MAP": "image_rate_hz",
    "MARKER_ORIGIN_VECTOR": "marker_rate_hz",
    "MARKER_CURRENT_VECTOR": "marker_rate_hz",
    "MARKER_OFFSET_VECTOR": "marker_rate_hz",
    "XYZ_VECTOR": "marker_rate_hz",
    "FORCE6D_VECTOR": "force_rate_hz",
    "SLIP_STATE": "slip_rate_hz",
}
FINGERS = ("thumb", "index", "middle", "ring", "little")

# Health heartbeat for applications. It is independent of acquisition rates.
STATUS_PUBLISH_PERIOD_S = 1.0

# Stable application-facing status codes for each hand's overall diagnostic.
# DiagnosticStatus.level still carries the standard ROS severity.
VITAI_STATUS_OK = 0
VITAI_STATUS_HAND_INACTIVE = 1
VITAI_STATUS_INITIALIZING = 2
VITAI_STATUS_PRODUCTS_DISABLED = 3
VITAI_STATUS_NOT_CONFIGURED = 4
VITAI_STATUS_DISCOVERY_ERROR = 10
VITAI_STATUS_ASSIGNMENT_ERROR = 11
VITAI_STATUS_SENSOR_ERROR = 12

# RAW/depth use the same configured image_rate_hz for SDK acquisition and ROS
# publication. All products use latest-value-cache -> prebuilt message -> fixed-rate publication.
IMAGE_STREAMS = ("RAW_IMG", "DEPTH_MAP")

# Statistics window: 600 samples @20 Hz = 30 s of history in each report.
STATS_WINDOW = 600
# Gaps longer than this multiple of the target period count as "missed".
MISSED_PERIOD_FACTOR = 1.3

# ViTai supports opening five fingertip modules concurrently.  Keep at most five
# opens in flight globally (also safe when two hands are started together), and
# add a small per-finger launch stagger so all VTSensor constructors do not hit
# UVC/SDK setup on the exact same scheduler tick.  A transient open failure is
# retried locally with backoff instead of forcing all sensors through one lock.
SDK_MAX_CONCURRENT_OPENS = 5
SDK_OPEN_STAGGER_S = 0.1
SDK_OPEN_RETRIES = 3
SDK_OPEN_RETRY_BACKOFF_S = 0.25
SDK_OPEN_SEMAPHORE = threading.Semaphore(SDK_MAX_CONCURRENT_OPENS)
# Release is rare and can race with device discovery/open during hot-plug. Keep
# close serialized without serializing normal startup.
SDK_CLOSE_LOCK = threading.Lock()


class TerminalKeyboard:
    """读取控制终端而不是 launch 的 stdin 管道；无终端时保持无界面运行。"""

    def __init__(self, logger):
        self.fd = None
        self.saved = None
        try:
            self.fd = os.open("/dev/tty", os.O_RDWR | os.O_NONBLOCK)
            if os.tcgetpgrp(self.fd) != os.getpgrp():
                raise OSError("not the foreground terminal process group")
            self.saved = termios.tcgetattr(self.fd)
            mode = termios.tcgetattr(self.fd)
            mode[3] &= ~(termios.ICANON | termios.ECHO)
            termios.tcsetattr(self.fd, termios.TCSANOW, mode)
            logger.info("Keyboard: r = recalibrate all active sensors; ESC = exit ViTai node")
        except (OSError, termios.error) as error:
            self.close()
            logger.info(f"Keyboard unavailable ({error}); ROS services and Ctrl-C still work")

    def read_key(self):
        if self.fd is None or not select.select([self.fd], [], [], 0)[0]:
            return None
        data = os.read(self.fd, 64)
        if data.startswith(b"\x1b"):
            # 方向键也以 ESC 开头；短暂等待完整序列，避免误退出。
            if len(data) > 1:
                return None
            if select.select([self.fd], [], [], 0.05)[0]:
                os.read(self.fd, 64)
                return None
            return "escape"
        return "r" if b"r" in data.lower() else None

    def close(self):
        if self.fd is not None:
            try:
                if self.saved is not None:
                    termios.tcsetattr(self.fd, termios.TCSANOW, self.saved)
            except (OSError, termios.error):
                pass
            finally:
                os.close(self.fd)
                self.fd = None


class SensorWorker:
    """Single SDK owner with rate-scheduled acquisition and fixed-rate ROS output.

    The collection thread is the ONLY thread that touches the ViTai SDK session.
    Enabled products are acquired at their configured rates (optionally capped by
    collect_rate_hz) and written to latest-only caches. ROS timers publish from
    those caches independently, so slow acquisition repeats the newest sample and
    fast acquisition simply overwrites intermediate samples.
    """

    MARKER2D_PRODUCTS = (
        "MARKER_ORIGIN_VECTOR",
        "MARKER_CURRENT_VECTOR",
        "MARKER_OFFSET_VECTOR",
    )
    MARKERS2D_STREAM = "__MARKERS2D__"

    def __init__(self, node, backend, side, serial, config, products,
                 product_rates, model):
        self.node = node
        self.side = side
        self.serial = serial
        self.stop = threading.Event()
        self.recalibrate = threading.Event()
        self.initialized = threading.Event()
        self.failed = False
        self.phase = "starting"
        self.last_error = ""
        self.startup_started = time.monotonic()
        self.open_duration_s = None
        self.calibration_duration_s = None
        self.last_collect_monotonic = None

        finger = node.fingers[(side, serial)]
        self.finger = finger
        self.open_stagger_s = FINGERS.index(finger) * SDK_OPEN_STAGGER_S
        self.prefix = f"/revo3_{side}/vitai/{finger}"
        self.frame_id = f"revo3_{side}_vitai_{finger}"

        self.products = tuple(products)
        self.product_rates = dict(product_rates)

        # SDK products and ROS publication streams are intentionally different:
        # the three 2D marker SDK products become one PointCloud2 stream.
        self.marker2d_enabled = tuple(
            name for name in self.MARKER2D_PRODUCTS
            if name in self.products
        )

        self.publishers = {}

        # Normal one-product -> one-topic publishers.
        for name in self.products:
            if name in self.MARKER2D_PRODUCTS:
                continue

            _, topic, kind = PRODUCTS[name]
            msg_type = (
                PointCloud2 if kind == "pointcloud2_xyz" else
                WrenchStamped if kind == "wrench" else
                DiagnosticArray if kind == "slip" else
                Image if kind == "image_32fc1" else
                CompressedImage
            )
            self.publishers[name] = node.create_publisher(
                msg_type,
                self.prefix + "/" + topic,
                qos_profile_sensor_data,
            )

        # Combined 2D marker topic. Re-use the existing /markers name.
        if self.marker2d_enabled:
            self.publishers[self.MARKERS2D_STREAM] = node.create_publisher(
                PointCloud2,
                self.prefix + "/markers",
                qos_profile_sensor_data,
            )

        self.service = node.create_service(
            Trigger,
            self.prefix + "/recalibrate",
            self._calibrate_request,
        )

        # Latest-only raw SDK cache. The collector is the only writer. A separate
        # preparation thread converts changed samples into complete ROS messages,
        # keeping expensive JPEG/PointCloud construction out of the publish path.
        self.cache_lock = threading.Lock()
        self.latest = {}
        self.raw_sequence = {name: 0 for name in self.products}
        self.process_event = threading.Event()

        # Latest fully-built ROS message per publication stream. Publication threads
        # only take a reference and call publisher.publish(message). Repeating the same
        # object is intentional when acquisition/preparation is slower than ROS output.
        self.message_lock = threading.Lock()
        self.latest_messages = {}
        self.latest_message_stamps = {}
        self.processed_sequence = {}

        self.image_products = tuple(
            name for name in IMAGE_STREAMS if name in self.products
        )

        # Acquisition groups. Products that conceptually belong to one sample and
        # share one configured rate are requested together. This keeps RAW+depth
        # aligned, keeps the 2D marker components aligned, and avoids collecting any
        # product faster than its configured rate merely to refresh a cache.
        groups = []
        if "FORCE6D_VECTOR" in self.products:
            groups.append(("force", ("FORCE6D_VECTOR",),
                           self.product_rates["FORCE6D_VECTOR"]))
        if "SLIP_STATE" in self.products:
            groups.append(("slip", ("SLIP_STATE",),
                           self.product_rates["SLIP_STATE"]))

        marker_products = tuple(
            name for name in (*self.MARKER2D_PRODUCTS, "XYZ_VECTOR")
            if name in self.products
        )
        if marker_products:
            marker_rates = {self.product_rates[name] for name in marker_products}
            if len(marker_rates) != 1:
                raise ValueError("Marker and XYZ products must share marker_rate_hz")
            groups.append(("marker", marker_products, marker_rates.pop()))

        if self.image_products:
            image_rates = {self.product_rates[name] for name in self.image_products}
            if len(image_rates) != 1:
                raise ValueError(
                    "RAW_IMG and DEPTH_MAP must share one rate (image_rate_hz)"
                )
            groups.append(("image", self.image_products, image_rates.pop()))

        # collect_rate_hz remains an optional global ceiling. 0 means that each
        # acquisition group runs exactly at its own configured product rate.
        self.acquisition_groups = []
        for group_name, group_products, configured_rate in groups:
            effective_rate = configured_rate
            if node.collect_rate_hz:
                effective_rate = min(effective_rate, node.collect_rate_hz)
            self.acquisition_groups.append(
                (group_name, tuple(group_products), 1.0 / effective_rate)
            )

        # ---- Statistics: SDK collect calls and actual ROS publication periods.
        all_streams = self._publication_streams()
        self.stats_lock = threading.Lock()
        self.collect_durations = deque(maxlen=STATS_WINDOW)
        self.snapshot_durations = deque(maxlen=STATS_WINDOW)
        self.collect_periods = deque(maxlen=STATS_WINDOW)
        self.publish_periods = {
            stream: deque(maxlen=STATS_WINDOW) for stream in all_streams
        }
        self._last_publish = {stream: None for stream in all_streams}
        self.publish_durations = {
            stream: deque(maxlen=STATS_WINDOW) for stream in all_streams
        }
        self.publish_ages = {
            stream: deque(maxlen=STATS_WINDOW) for stream in all_streams
        }
        # Data stamps must not freeze under use_sim_time: use a system clock.
        self.system_clock = Clock(clock_type=ClockType.SYSTEM_TIME)

        self.thread = threading.Thread(
            target=self._collect_run,
            args=(backend, config, model),
            name=f"vitai-collect-{side}-{serial}",
            daemon=True,
        )
        self.process_thread = threading.Thread(
            target=self._process_run,
            name=f"vitai-process-{side}-{serial}",
            daemon=True,
        )

        # One absolute-clock scheduler thread per ROS stream. This deliberately avoids
        # executor/timer contention between heavy image/point-cloud topics and the
        # lightweight force/slip topics. Each thread publishes only a prebuilt message.
        self.publish_threads = []
        for stream in self._publication_streams():
            self.publish_threads.append(
                threading.Thread(
                    target=self._publish_run,
                    args=(stream,),
                    name=f"vitai-publish-{side}-{serial}-{stream}",
                    daemon=True,
                )
            )

    def start(self):
        self.thread.start()
        self.process_thread.start()
        for publish_thread in self.publish_threads:
            publish_thread.start()

    def _calibrate_request(self, _request, response):
        response.success = self.thread.is_alive() and not self.stop.is_set()
        if response.success:
            self.recalibrate.set()
        response.message = (
            "Calibration queued; remove contact from sensor"
            if response.success else "Sensor is not running"
        )
        return response

    @staticmethod
    def _advance_deadline(deadline, period, now):
        """Advance a clock without replaying missed periods."""
        if deadline > now:
            return deadline
        return deadline + (math.floor((now - deadline) / period) + 1) * period

    @staticmethod
    def _snapshot(kind, value):
        """Detach cached arrays from SDK-owned/reused buffers."""
        if kind in (
            "marker2d_part",
            "pointcloud2_xyz",
            "wrench",
            "compressed_jpeg",
            "image_32fc1",
        ):
            return np.asarray(value).copy()
        return value

    def _open_calibrated_session(self, backend, config, model):
        """Open sensors concurrently with bounded fan-out, stagger and retry."""
        session = None
        try:
            # Worker threads are started together. A small deterministic stagger
            # keeps the five constructors parallel while avoiding a same-tick UVC
            # enumeration/open burst.
            if self.open_stagger_s > 0.0:
                if self.stop.wait(self.open_stagger_s):
                    return None

            last_error = None
            open_started = time.monotonic()
            for attempt in range(1, SDK_OPEN_RETRIES + 1):
                if self.stop.is_set():
                    return None
                try:
                    self.phase = "opening"
                    with SDK_OPEN_SEMAPHORE:
                        if self.stop.is_set():
                            return None
                        session = backend.open(config, self.products, model)
                    last_error = None
                    break
                except Exception as error:
                    last_error = error
                    if attempt >= SDK_OPEN_RETRIES:
                        break
                    backoff = SDK_OPEN_RETRY_BACKOFF_S * attempt
                    self.node.get_logger().warning(
                        f"ViTai {self.side}/{self.serial}: open attempt "
                        f"{attempt}/{SDK_OPEN_RETRIES} failed: {error}; "
                        f"retrying in {backoff:.2f}s"
                    )
                    if self.stop.wait(backoff):
                        return None

            self.open_duration_s = time.monotonic() - open_started
            if session is None:
                if last_error is not None:
                    raise last_error
                raise RuntimeError("ViTai open returned no session")

            if self.stop.is_set():
                with SDK_CLOSE_LOCK:
                    session.close()
                return None

            # Calibration is per-sensor and may proceed concurrently after open.
            self.phase = "calibrating"
            calibration_started = time.monotonic()
            session.calibrate()
            self.calibration_duration_s = time.monotonic() - calibration_started
            self.initialized.set()
            self.phase = "running"
            return session
        except Exception:
            if session is not None:
                try:
                    with SDK_CLOSE_LOCK:
                        session.close()
                except Exception as release_error:
                    self.node.get_logger().error(
                        f"ViTai release after initialization failure: {release_error}"
                    )
            raise

    def _collect_run(self, backend, config, model):
        """Acquire each product group at its configured rate and refresh caches."""
        session = None
        try:
            session = self._open_calibrated_session(backend, config, model)
            if session is None:
                return

            if not self.acquisition_groups:
                return

            # Absolute deadlines prevent drift. All groups start in phase; groups
            # due on the same wake-up are merged into one SDK collect() call.
            now = time.monotonic()
            next_due = {
                group_name: now
                for group_name, _products, _period in self.acquisition_groups
            }
            periods = {
                group_name: period
                for group_name, _products, period in self.acquisition_groups
            }
            group_products = {
                group_name: products
                for group_name, products, _period in self.acquisition_groups
            }
            last_collect_t = None

            while not self.stop.is_set():
                wake_at = min(next_due.values())
                if self.stop.wait(max(0.0, wake_at - time.monotonic())):
                    break

                if self.recalibrate.is_set():
                    self.recalibrate.clear()
                    self.phase = "calibrating"
                    try:
                        session.calibrate()
                    finally:
                        self.phase = "running"

                now = time.monotonic()
                due_groups = [
                    group_name for group_name, deadline in next_due.items()
                    if now >= deadline
                ]
                if not due_groups:
                    continue

                # Preserve self.products order while de-duplicating products from
                # groups that become due on the same scheduler tick.
                due_products = {
                    product
                    for group_name in due_groups
                    for product in group_products[group_name]
                }
                requested = tuple(
                    product for product in self.products if product in due_products
                )
                if not requested:
                    for group_name in due_groups:
                        next_due[group_name] = self._advance_deadline(
                            next_due[group_name], periods[group_name], now
                        )
                    continue

                collect_t0 = time.monotonic() if self.node.debug_timing else None
                data = session.collect(requested)
                collect_t1 = time.monotonic()
                self.last_collect_monotonic = collect_t1

                if self.node.debug_timing:
                    with self.stats_lock:
                        self.collect_durations.append(collect_t1 - collect_t0)
                        if last_collect_t is not None:
                            self.collect_periods.append(collect_t1 - last_collect_t)
                last_collect_t = collect_t1

                # Advance only the groups that were serviced. If collect() itself
                # ran late, skipped deadlines are not replayed in a burst.
                for group_name in due_groups:
                    next_due[group_name] = self._advance_deadline(
                        next_due[group_name], periods[group_name], collect_t1
                    )

                if self.stop.is_set():
                    break

                # Every product returned by this collect() shares one reception
                # stamp. ROS timers may publish that same sample more than once.
                stamp = self.system_clock.now().to_msg()
                snapshot_t0 = time.monotonic() if self.node.debug_timing else None
                snapshots = {}
                for name in requested:
                    value = data.get(name)
                    if value is None:
                        continue
                    snapshots[name] = self._snapshot(PRODUCTS[name][2], value)

                if snapshots:
                    with self.cache_lock:
                        updated = self.latest.copy()
                        for name, value in snapshots.items():
                            self.raw_sequence[name] += 1
                            updated[name] = (stamp, value)
                        previous = self.latest
                        self.latest = updated
                    del previous
                    self.process_event.set()

                if self.node.debug_timing and snapshots:
                    with self.stats_lock:
                        self.snapshot_durations.append(
                            time.monotonic() - snapshot_t0
                        )

        except Exception as error:
            if self.stop.is_set() or not self.node.context.ok():
                return
            self.failed = True
            self.phase = "failed"
            self.last_error = str(error)
            self.node.get_logger().error(
                f"ViTai {self.side}/{self.serial}: {error}; "
                "retry after hardware reactivation or sensor reconnection"
            )
        finally:
            if session is not None:
                try:
                    # Keep release serialized; normal startup is intentionally
                    # concurrent and is not blocked by this close-only gate.
                    with SDK_CLOSE_LOCK:
                        session.close()
                except Exception as error:
                    self.node.get_logger().error(
                        f"ViTai release failed: {error}"
                    )
            if not self.failed:
                self.phase = "stopped"

    def _publication_streams(self):
        """Return ROS publication streams derived from enabled SDK products."""
        streams = [
            name for name in self.products
            if name not in self.MARKER2D_PRODUCTS
        ]
        if self.marker2d_enabled:
            streams.append(self.MARKERS2D_STREAM)
        return tuple(streams)

    def _stream_rate(self, stream):
        """Return the configured ROS publication rate for one output stream."""
        if stream == self.MARKERS2D_STREAM:
            return self.product_rates[self.marker2d_enabled[0]]
        return self.product_rates[stream]

    def _record_publish_stat(self, stream, stamp, started, done):
        if not self.node.debug_timing:
            return
        stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
        age = (self.system_clock.now().nanoseconds - stamp_ns) / 1e9
        with self.stats_lock:
            last = self._last_publish[stream]
            if last is not None:
                self.publish_periods[stream].append(done - last)
            self._last_publish[stream] = done
            self.publish_durations[stream].append(done - started)
            if age >= 0:
                self.publish_ages[stream].append(age)

    def _process_run(self):
        """Convert changed SDK samples into complete ROS messages off the publish path."""
        while not self.stop.is_set():
            self.process_event.wait(timeout=0.05)
            self.process_event.clear()
            if self.stop.is_set():
                break

            with self.cache_lock:
                latest = dict(self.latest)
                sequences = dict(self.raw_sequence)

            # Prepare cheap streams first so force/slip become publishable promptly.
            ordered = [
                name for name in ("FORCE6D_VECTOR", "SLIP_STATE", "XYZ_VECTOR",
                                  "DEPTH_MAP", "RAW_IMG")
                if name in self.products
            ]
            try:
                for name in ordered:
                    sample = latest.get(name)
                    if sample is None:
                        continue
                    seq = sequences.get(name, 0)
                    if self.processed_sequence.get(name) == seq:
                        continue
                    stamp, value = sample
                    message = self._build_single_message(PRODUCTS[name][2], value, stamp)
                    with self.message_lock:
                        self.latest_messages[name] = message
                        self.latest_message_stamps[name] = stamp
                    self.processed_sequence[name] = seq

                if self.marker2d_enabled:
                    marker_samples = {name: latest.get(name) for name in self.marker2d_enabled}
                    if not any(sample is None for sample in marker_samples.values()):
                        marker_seq = tuple(sequences[name] for name in self.marker2d_enabled)
                        if self.processed_sequence.get(self.MARKERS2D_STREAM) != marker_seq:
                            stamps = {
                                (sample[0].sec, sample[0].nanosec)
                                for sample in marker_samples.values()
                            }
                            if len(stamps) == 1:
                                stamp = next(iter(marker_samples.values()))[0]
                                data = {name: sample[1] for name, sample in marker_samples.items()}
                                message = self._build_markers2d_message(data, stamp)
                                if message is not None:
                                    with self.message_lock:
                                        self.latest_messages[self.MARKERS2D_STREAM] = message
                                        self.latest_message_stamps[self.MARKERS2D_STREAM] = stamp
                                    self.processed_sequence[self.MARKERS2D_STREAM] = marker_seq
            except Exception as error:
                if not self.stop.is_set():
                    self.node.get_logger().error(
                        f"ViTai {self.side}/{self.serial}: message preparation failed: {error}"
                    )

    def _publish_run(self, stream):
        """Publish one prebuilt stream on an absolute monotonic schedule."""
        period = 1.0 / self._stream_rate(stream)
        deadline = time.monotonic() + period
        publisher = self.publishers[stream]

        while not self.stop.is_set():
            if self.stop.wait(max(0.0, deadline - time.monotonic())):
                break

            started = time.monotonic()
            with self.message_lock:
                message = self.latest_messages.get(stream)
                stamp = self.latest_message_stamps.get(stream)

            if message is not None:
                try:
                    publisher.publish(message)
                except Exception as error:
                    if not self.stop.is_set():
                        self.node.get_logger().error(
                            f"ViTai {self.side}/{self.serial}/{stream}: publish failed: {error}"
                        )
                else:
                    done = time.monotonic()
                    if self.node.debug_timing and stamp is not None:
                        self._record_publish_stat(stream, stamp, started, done)
            else:
                done = time.monotonic()

            # Keep the configured clock phase and skip missed slots instead of bursting.
            deadline = self._advance_deadline(deadline, period, done)

    @staticmethod
    def _summarize(samples, target_period):
        """Rate statistics over a window of inter-sample periods."""
        if not samples:
            return None
        array = np.asarray(samples)
        return {
            "hz": 1.0 / float(np.mean(array)),
            "max_gap_ms": float(np.max(array)) * 1000.0,
            "p95_gap_ms": float(np.percentile(array, 95)) * 1000.0,
            "missed": int(np.sum(array > MISSED_PERIOD_FACTOR * target_period)),
            "count": int(len(array)),
        }

    def stats_summary(self):
        """Copy bounded samples under lock; compute percentiles outside it."""
        with self.stats_lock:
            durations = list(self.collect_durations)
            snapshot = list(self.snapshot_durations)
            collect_periods = list(self.collect_periods)
            publish_periods = {k: list(v) for k, v in self.publish_periods.items()}
            publish_cost = {k: list(v) for k, v in self.publish_durations.items()}
            publish_age = {k: list(v) for k, v in self.publish_ages.items()}
        def p95_ms(values):
            return float(np.percentile(values, 95) * 1000) if values else 0.0
        return {
            "collect": self._summarize(
                collect_periods,
                min(period for _name, _products, period in self.acquisition_groups),
            ),
            "collect_duration_p95_ms": p95_ms(durations),
            "publish": {k: self._summarize(v, 1.0 / self._stream_rate(k)) for k, v in publish_periods.items()},
            "snapshot_p95_ms": p95_ms(snapshot),
            "publish_p95_ms": {k: p95_ms(v) for k, v in publish_cost.items()},
            "age_p95_ms": {k: p95_ms(v) for k, v in publish_age.items()},
        }

    @staticmethod
    def _point_field(name, offset):
        return PointField(
            name=name,
            offset=offset,
            datatype=PointField.FLOAT32,
            count=1,
        )

    def _pointcloud2(self, array, field_names, stamp):
        """Build an organized PointCloud2 from HxWxC float32 data."""
        data = np.asarray(array, dtype="<f4")
        if data.ndim != 3 or data.shape[2] != len(field_names):
            raise ValueError(
                f"Expected (H,W,{len(field_names)}), got {data.shape}"
            )

        data = np.ascontiguousarray(data, dtype="<f4")
        height, width, channels = data.shape
        point_step = channels * 4

        message = PointCloud2()
        message.header.stamp = stamp
        message.header.frame_id = self.frame_id
        message.height = int(height)
        message.width = int(width)
        message.fields = [
            self._point_field(name, i * 4)
            for i, name in enumerate(field_names)
        ]
        message.is_bigendian = False
        message.point_step = point_step
        message.row_step = int(width * point_step)
        message.data = data.tobytes(order="C")
        message.is_dense = False
        return message

    def _build_markers2d_message(self, data, stamp):
        """Build one combined marker PointCloud2 from a single SDK acquisition."""
        arrays = {}
        shape = None

        # Every enabled marker component must come from this same collect() result.
        # If the SDK omits one component, skip this combined frame rather than mixing
        # data from different acquisition times.
        for name in self.marker2d_enabled:
            value = data.get(name)
            if value is None:
                return None
            array = np.asarray(value, dtype=np.float32)
            if array.ndim != 3 or array.shape[-1] != 2:
                raise ValueError(
                    f"{name}: expected (H,W,2), got {array.shape}"
                )
            if shape is None:
                shape = array.shape[:2]
            elif array.shape[:2] != shape:
                raise ValueError(
                    f"Marker grid shape mismatch: expected {shape}, "
                    f"{name} has {array.shape[:2]}"
                )
            arrays[name] = array

        if shape is None:
            return None

        height, width = shape
        merged = np.full((height, width, 6), np.nan, dtype=np.float32)

        origin = arrays.get("MARKER_ORIGIN_VECTOR")
        current = arrays.get("MARKER_CURRENT_VECTOR")
        offset = arrays.get("MARKER_OFFSET_VECTOR")
        if origin is not None:
            merged[..., 0:2] = origin
        if current is not None:
            merged[..., 2:4] = current
        if offset is not None:
            merged[..., 4:6] = offset

        message = self._pointcloud2(
            merged,
            (
                "origin_x",
                "origin_y",
                "current_x",
                "current_y",
                "offset_x",
                "offset_y",
            ),
            stamp,
        )
        return message

    def _build_single_message(self, kind, value, stamp):
        """Convert one SDK product into a complete ROS message without publishing."""
        if kind == "pointcloud2_xyz":
            array = np.asarray(value, dtype=np.float32)
            message = self._pointcloud2(
                array,
                ("x", "y", "z"),
                stamp,
            )
            return message

        if kind == "wrench":
            values = np.asarray(value)
            if values.shape != (6,):
                raise ValueError(
                    "FORCE6D_VECTOR must have shape (6,)"
                )

            message = WrenchStamped()
            (
                message.wrench.force.x,
                message.wrench.force.y,
                message.wrench.force.z,
            ) = (float(v) for v in values[:3])
            (
                message.wrench.torque.x,
                message.wrench.torque.y,
                message.wrench.torque.z,
            ) = (float(v) for v in values[3:])

        elif kind == "slip":
            message = DiagnosticArray()
            message.status = [
                DiagnosticStatus(
                    level=DiagnosticStatus.OK,
                    name="slip_state",
                    hardware_id=self.serial,
                    message=getattr(value, "name", str(value)),
                )
            ]

        elif kind == "compressed_jpeg":
            image = np.asarray(value)
            if (
                image.ndim != 3
                or image.shape[2] != 3
                or image.dtype != np.uint8
            ):
                raise ValueError(
                    "Expected uint8 BGR image (H,W,3), "
                    f"got {image.shape}/{image.dtype}"
                )

            ok, encoded = cv2.imencode(
                ".jpg",
                image,
                [cv2.IMWRITE_JPEG_QUALITY, 90],
            )
            if not ok:
                raise ValueError("JPEG compression failed")

            message = CompressedImage(
                format="bgr8; jpeg compressed bgr8",
                data=encoded.tobytes(),
            )

        elif kind == "image_32fc1":
            # ViTai produces a tactile displacement/depth field, including very
            # small and potentially signed values. Keep the float samples intact;
            # camera-style compressedDepth quantization saturates values below
            # about 0.152 with its usual parameters and cannot represent negatives.
            depth = np.ascontiguousarray(value, dtype="<f4")
            if depth.ndim != 2 or not depth.size:
                raise ValueError(
                    f"Expected float32 depth image (H,W), got {depth.shape}"
                )
            message = Image(
                height=int(depth.shape[0]),
                width=int(depth.shape[1]),
                encoding="32FC1",
                is_bigendian=0,
                step=int(depth.shape[1] * depth.dtype.itemsize),
                data=depth.tobytes(order="C"),
            )

        else:
            raise ValueError(
                f"Unsupported publication kind: {kind}"
            )

        message.header.stamp = stamp
        message.header.frame_id = self.frame_id
        return message

    def destroy(self):
        self.stop.set()
        self.process_event.set()

        # Join SDK, preparation, and publication workers before destroying ROS entities.
        threads = [self.thread, self.process_thread, *self.publish_threads]
        deadline = time.monotonic() + 5.0
        for thread in threads:
            if thread.ident is not None and thread.is_alive():
                thread.join(timeout=max(0.0, deadline - time.monotonic()))

        for publisher in self.publishers.values():
            self.node.destroy_publisher(publisher)
        self.node.destroy_service(self.service)


class ViTaiSensorNode(Node):
    def __init__(self, backend=None, parameter_overrides=None):
        super().__init__("vitai_sensor", parameter_overrides=parameter_overrides)
        readonly = ParameterDescriptor(read_only=True)
        self.declare_parameter("collect_rate_hz", 0.0, readonly)
        self.declare_parameter("debug_timing", False, readonly)
        self.collect_rate_hz = float(self.get_parameter("collect_rate_hz").value)
        self.debug_timing = bool(self.get_parameter("debug_timing").value)
        if not math.isfinite(self.collect_rate_hz) or self.collect_rate_hz < 0:
            raise ValueError("collect_rate_hz must be finite and nonnegative (0 = continuous)")
        self.get_logger().info(
            f"ViTai acquisition-rate cap: {self.collect_rate_hz:g} Hz "
            "(0 = use each configured product rate)"
        )
        self.declare_parameter("image_rate_hz", 10.0, readonly)
        self.declare_parameter("force_rate_hz", 10.0, readonly)
        self.declare_parameter("marker_rate_hz", 20.0, readonly)
        self.declare_parameter("slip_rate_hz", 20.0, readonly)
        self.declare_parameter("discovery_interval_s", 2.0, readonly)
        self.declare_parameter("stats_report_period_s", 5.0, readonly)
        self.mapping = {}
        self.models = {}
        self.fingers = {}
        for side in ("left", "right"):
            self.mapping[side] = []
            for finger in FINGERS:
                prefix = f"{side}.{finger}"
                self.declare_parameter(f"{prefix}.serial_number", "", readonly)
                self.declare_parameter(f"{prefix}.force_model_path", "", readonly)
                serial = self.get_parameter(f"{prefix}.serial_number").value.strip()
                if not serial:
                    continue
                if any(sn == serial for _, sn in self.fingers):
                    raise ValueError(f"Duplicate sensor SN in finger configuration: {serial}")
                self.fingers[(side, serial)] = finger
                self.mapping[side].append(serial)
                self.models[(side, serial)] = self.get_parameter(
                    f"{prefix}.force_model_path").value
        # 每类一个开关；全部关闭时 _update 不打开 SDK。
        self.products = []
        for name, (parameter, _, _) in PRODUCTS.items():
            if not self.has_parameter(parameter):
                self.declare_parameter(parameter, True, readonly)
            if self.get_parameter(parameter).value:
                self.products.append(name)
        self.product_rates = {
            name: float(self.get_parameter(PRODUCT_RATE_PARAMETERS[name]).value)
            for name in self.products
        }
        self.discovery_period = float(self.get_parameter("discovery_interval_s").value)
        stats_period = float(self.get_parameter("stats_report_period_s").value)
        if not all(math.isfinite(v) and v > 0 for v in (
                *self.product_rates.values(), self.discovery_period, stats_period)):
            raise ValueError("Sampling, discovery and stats rates must be finite and positive")
        configured_rates = ", ".join(
            f"{name}={self.product_rates[name]:g} Hz" for name in self.products)
        self.get_logger().info(
            f"ViTai configured product rates: {configured_rates}")
        self.backend = backend
        self.hands = {}
        self.workers = {}
        self.blocked = set()
        self.worker_errors = {}
        self.assignment_errors = {}
        self.discovery_error = ""
        self.initialization_expected = frozenset()
        self.initialization_reported = False
        self.next_discovery = 0.0
        self.last_error = ""
        self.subscriptions_by_side = {}
        self.status_publishers = {}
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        for side in ("left", "right"):
            self.subscriptions_by_side[side] = self.create_subscription(
                HandVisionState, f"/revo3_{side}/vision_touch_state",
                lambda message, side=side: self._state(side, message), qos)
            self.status_publishers[side] = self.create_publisher(
                DiagnosticArray, f"/revo3_{side}/vitai/status", status_qos)
        # Discovery and hotplug must progress even if ROS simulated time is paused.
        self.timer = self.create_timer(
            0.2, self._update, clock=Clock(clock_type=ClockType.STEADY_TIME))
        # Achieved-rate report for SDK acquisition and ROS publication targets.
        self.stats_timer = self.create_timer(
            stats_period, self._report_worker_stats,
            clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.status_timer = self.create_timer(
            STATUS_PUBLISH_PERIOD_S, self._publish_status,
            clock=Clock(clock_type=ClockType.STEADY_TIME))

    @staticmethod
    def _status_value(key, value):
        return KeyValue(key=str(key), value=str(value))

    def _sensor_status(self, side, serial, now):
        key = (side, serial)
        finger = self.fingers.get(key, "unknown")
        worker = self.workers.get(key)
        level = DiagnosticStatus.WARN
        state = "not_discovered"
        detail = "Configured sensor has not been discovered"
        error = self.worker_errors.get(key, "")
        age = None

        if worker is not None:
            if worker.last_collect_monotonic is not None:
                age = max(0.0, now - worker.last_collect_monotonic)
            if worker.failed:
                level = DiagnosticStatus.ERROR
                state = "failed"
                detail = worker.last_error or "Sensor worker failed"
                error = worker.last_error or error
            elif worker.stop.is_set():
                level = DiagnosticStatus.WARN
                state = "stopping"
                detail = "Sensor worker is stopping"
            elif not worker.thread.is_alive():
                level = DiagnosticStatus.ERROR
                state = "stopped"
                detail = "Sensor worker stopped unexpectedly"
            elif worker.phase == "calibrating":
                level = DiagnosticStatus.WARN
                state = "calibrating"
                detail = "Sensor calibration is in progress"
            elif (worker.initialized.is_set() and age is not None and
                  age > max(3.0, 3.0 / min(self.product_rates.values()))):
                level = DiagnosticStatus.ERROR
                state = "data_stale"
                detail = f"No new SDK sample for {age:.1f}s"
            elif worker.initialized.is_set() and age is not None:
                level = DiagnosticStatus.OK
                state = "running"
                detail = "Sensor is collecting and publishing"
            elif worker.initialized.is_set():
                level = DiagnosticStatus.WARN
                state = "waiting_for_data"
                detail = "Sensor is initialized but no sample has been collected"
            else:
                level = DiagnosticStatus.WARN
                state = worker.phase
                detail = f"Sensor is {worker.phase}"
        elif key in self.blocked:
            level = DiagnosticStatus.ERROR
            state = "failed_waiting_reconnect"
            detail = error or "Sensor failed; reconnect the device to retry"
        elif not self._active(side):
            level = DiagnosticStatus.STALE
            state = "hand_inactive"
            detail = "Hand is inactive or does not advertise vision touch"
        elif not self.products:
            level = DiagnosticStatus.WARN
            state = "products_disabled"
            detail = "All ViTai products are disabled"

        values = [
            self._status_value("state", state),
            self._status_value("side", side),
            self._status_value("finger", finger),
            self._status_value("serial_number", serial),
            self._status_value("initialized",
                               worker.initialized.is_set() if worker else False),
            self._status_value("thread_alive",
                               worker.thread.is_alive() if worker else False),
            self._status_value("data_age_s",
                               f"{age:.3f}" if age is not None else "unknown"),
            self._status_value("last_error", error),
        ]
        return DiagnosticStatus(
            level=level,
            name=f"revo3_{side}/vitai/{finger}",
            message=detail,
            hardware_id=serial,
            values=values,
        )

    def _publish_status(self):
        now = time.monotonic()
        stamp = self.get_clock().now().to_msg()
        for side, publisher in self.status_publishers.items():
            sensor_statuses = [
                self._sensor_status(side, serial, now)
                for serial in self.mapping[side]
            ]
            active = self._active(side)
            running = sum(
                status.level == DiagnosticStatus.OK for status in sensor_statuses
            )
            assignment_error = self.assignment_errors.get(side, "")
            if not active:
                status_code = VITAI_STATUS_HAND_INACTIVE
                overall_level = DiagnosticStatus.STALE
                overall_message = "Hand inactive or vision-touch capability unavailable"
            elif not self.products:
                status_code = VITAI_STATUS_PRODUCTS_DISABLED
                overall_level = DiagnosticStatus.WARN
                overall_message = "All ViTai products are disabled"
            elif not sensor_statuses:
                status_code = VITAI_STATUS_NOT_CONFIGURED
                overall_level = DiagnosticStatus.WARN
                overall_message = "No fingertip sensors configured"
            elif self.discovery_error:
                status_code = VITAI_STATUS_DISCOVERY_ERROR
                overall_level = DiagnosticStatus.ERROR
                overall_message = f"Discovery failed: {self.discovery_error}"
            elif assignment_error:
                status_code = VITAI_STATUS_ASSIGNMENT_ERROR
                overall_level = DiagnosticStatus.ERROR
                overall_message = f"Device assignment failed: {assignment_error}"
            elif any(status.level == DiagnosticStatus.ERROR for status in sensor_statuses):
                status_code = VITAI_STATUS_SENSOR_ERROR
                overall_level = DiagnosticStatus.ERROR
                failed = [
                    f"{status.name.rsplit('/', 1)[-1]}: {status.message}"
                    for status in sensor_statuses
                    if status.level == DiagnosticStatus.ERROR
                ]
                overall_message = "; ".join(failed)
            elif any(status.level != DiagnosticStatus.OK for status in sensor_statuses):
                status_code = VITAI_STATUS_INITIALIZING
                overall_level = DiagnosticStatus.WARN
                overall_message = f"{running}/{len(sensor_statuses)} sensors running"
            else:
                status_code = VITAI_STATUS_OK
                overall_level = DiagnosticStatus.OK
                overall_message = f"All {running} configured sensors running"

            hand_state = self.hands.get(side)
            overall = DiagnosticStatus(
                level=overall_level,
                name=f"revo3_{side}/vitai",
                message=overall_message,
                hardware_id=f"revo3_{side}",
                values=[
                    self._status_value("status_code", status_code),
                    self._status_value("active", active),
                    self._status_value(
                        "vision_touch",
                        hand_state.vision_touch if hand_state is not None else False),
                    self._status_value("configured_count", len(sensor_statuses)),
                    self._status_value("running_count", running),
                    self._status_value("discovery_error", self.discovery_error),
                    self._status_value("assignment_error", assignment_error),
                ],
            )
            message = DiagnosticArray()
            message.header.stamp = stamp
            message.status = [overall, *sensor_statuses]
            publisher.publish(message)

    def _report_worker_stats(self):
        """Log achieved collect/publish rates per sensor and stream.

        Every stream is ROS-timer driven at its configured rate. age_p95 reports
        how old the latest cached SDK sample was when that timer published it.
        """
        if not self.debug_timing:
            return
        for key, worker in sorted(self.workers.items()):
            if worker.stop.is_set():
                continue
            summary = worker.stats_summary()
            if summary is None:
                continue
            collect = summary["collect"]
            if collect is None:
                self.get_logger().info(
                    f"stats {worker.prefix}: warming up (no samples yet)")
                continue
            duration = summary["collect_duration_p95_ms"]
            parts = [
                f"collect={collect['hz']:.1f}Hz "
                f"(collect_p95={duration:.1f}ms, snapshot_p95={summary['snapshot_p95_ms']:.1f}ms, max_gap={collect['max_gap_ms']:.0f}ms, "
                f"missed={collect['missed']}/{collect['count']})"
            ]
            for stream in worker.publish_periods:
                stats = summary["publish"][stream]
                if stats is None:
                    continue
                name = "markers2d" if stream == SensorWorker.MARKERS2D_STREAM else stream
                parts.append(
                    f"{name}={stats['hz']:.1f}Hz "
                    f"(publish_p95={summary['publish_p95_ms'][stream]:.1f}ms, age_p95={summary['age_p95_ms'][stream]:.1f}ms, max_gap={stats['max_gap_ms']:.0f}ms, "
                    f"missed={stats['missed']}/{stats['count']})"
                )
            self.get_logger().info(f"stats {worker.prefix}: " + " ".join(parts))

    def _state(self, side, message):
        expected = 0 if side == "left" else 1
        if message.hand_side != expected:
            self.get_logger().error(f"Rejected inconsistent {side} hand identity")
            return
        old = self.hands.get(side)
        self.hands[side] = message
        if old != message:
            for key, worker in self.workers.items():
                if key[0] == side:
                    worker.stop.set()
            self.blocked = {key for key in self.blocked if key[0] != side}
            self.worker_errors = {
                key: error for key, error in self.worker_errors.items()
                if key[0] != side
            }
            self.assignment_errors.pop(side, None)
            self.next_discovery = 0.0

    def _active(self, side):
        state = self.hands.get(side)
        return state is not None and state.active and state.vision_touch

    def _report_initialization_complete(self):
        expected = frozenset(
            (side, serial)
            for side in self.mapping
            if self._active(side)
            for serial in self.mapping[side]
        )
        if expected != self.initialization_expected:
            self.initialization_expected = expected
            self.initialization_reported = False

        if not expected or self.initialization_reported:
            return
        if all(
            key in self.workers
            and self.workers[key].initialized.is_set()
            and self.workers[key].thread.is_alive()
            and not self.workers[key].stop.is_set()
            for key in expected
        ):
            self.initialization_reported = True
            ready_workers = [self.workers[key] for key in expected]
            wall_s = time.monotonic() - min(
                worker.startup_started for worker in ready_workers
            )
            open_sum_s = sum(
                worker.open_duration_s or 0.0 for worker in ready_workers
            )
            calibration_max_s = max(
                worker.calibration_duration_s or 0.0 for worker in ready_workers
            )
            self.get_logger().info(
                f"ViTai SDK initialization complete: "
                f"all {len(expected)} active sensors ready in {wall_s:.2f}s "
                f"(open total {open_sum_s:.2f}s, longest calibration "
                f"{calibration_max_s:.2f}s)"
            )

    def _update(self):
        for side in self.subscriptions_by_side:
            if self.count_publishers(f"/revo3_{side}/vision_touch_state") == 0:
                self.hands.pop(side, None)
            if not self._active(side):
                for key, worker in self.workers.items():
                    if key[0] == side:
                        worker.stop.set()
                self.blocked = {key for key in self.blocked if key[0] != side}
        for key, worker in list(self.workers.items()):
            if not worker.thread.is_alive():
                if worker.failed and not worker.stop.is_set():
                    self.blocked.add(key)
                    self.worker_errors[key] = (
                        worker.last_error or "Sensor worker failed")
                worker.destroy()
                del self.workers[key]

        self._report_initialization_complete()
        if time.monotonic() < self.next_discovery:
            return
        self.next_discovery = time.monotonic() + self.discovery_period
        active = {side: state.touch_serial_numbers for side, state in self.hands.items()
                  if self._active(side)}
        if not active or not self.products:
            return
        try:
            if self.backend is None:
                self.backend = ViTaiBackend()
            devices = self.backend.discover()
            self.discovery_error = ""
            # Keep known inactive vision hands in ownership resolution: a stopped
            # right hand's device must not become the left hand's fallback.
            known = {side: state.touch_serial_numbers
                     for side, state in self.hands.items() if state.vision_touch}
            assignments, errors = resolve_devices(known, devices, self.mapping)
            # 即使固件能识别归属，没有 finger→SN 配置也不能猜测拇指/食指。
            for side, serials in assignments.items():
                assignments[side] = [sn for sn in serials if (side, sn) in self.fingers]
                if side in active and not self.mapping[side]:
                    errors[side] = "Configure this hand's finger serial_number entries in YAML"
            self.assignment_errors = dict(errors)
            self.blocked = {key for key in self.blocked if key[1] in devices}
            self.worker_errors = {
                key: error for key, error in self.worker_errors.items()
                if key in self.blocked
            }
            desired = {(side, sn) for side, sns in assignments.items()
                       if side in active for sn in sns}
            # Stop obsolete owners first; never reopen a sensor until release completes.
            for key, worker in self.workers.items():
                if key not in desired:
                    worker.stop.set()
            for side, serial in sorted(desired):
                key = (side, serial)
                if key in self.workers or key in self.blocked:
                    continue
                if any(worker.serial == serial for worker in self.workers.values()):
                    continue
                # create a new worker and start its thread; the SDK session is opened in that thread.
                worker = SensorWorker(
                    self, self.backend, side, serial, devices[serial],
                    self.products, self.product_rates, self.models[(side, serial)])
                self.worker_errors.pop(key, None)
                self.workers[key] = worker
                worker.start()
                self.get_logger().info(f"{side} sensor {serial}: {worker.prefix}")
            # Assignment problems remain visible in logs and in the per-hand
            # diagnostic heartbeat until discovery resolves them.
            error_text = str(errors) if errors else ""
            if error_text and error_text != self.last_error:
                self.get_logger().error(error_text)
            self.last_error = error_text
        except Exception as error:
            text = str(error)
            if text != self.last_error:
                self.get_logger().error(f"ViTai discovery failed: {text}")
            self.discovery_error = text
            self.last_error = text

    def handle_key(self, key):
        """只排队标定，不在 ROS/键盘线程并发调用 SDK。返回 True 表示退出。"""
        if key == "escape":
            return True
        if key == "r":
            count = 0
            for worker in self.workers.values():
                if worker.thread.is_alive() and not worker.stop.is_set():
                    worker.recalibrate.set()
                    count += 1
            self.get_logger().info(
                f"Recalibration queued for {count} sensors; keep all fingertips contact-free")
        return False

    def close(self):
        self.timer.cancel()
        self.stats_timer.cancel()
        self.status_timer.cancel()
        for worker in self.workers.values():
            worker.stop.set()
        deadline = time.monotonic() + 5.0
        for worker in self.workers.values():
            worker.thread.join(timeout=max(0.0, deadline - time.monotonic()))
            if not worker.thread.is_alive():
                worker.destroy()
            else:
                # Never race SDK release or ROS interface destruction against a live worker.
                self.get_logger().error(f"Worker shutdown timeout: {worker.serial}")


def main(args=None):
    # Own SIGINT/SIGTERM so SDK workers are stopped before the ROS context and
    # their publishers are invalidated by rclpy shutdown.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    shutdown_requested = threading.Event()

    def request_shutdown(_signum, _frame):
        shutdown_requested.set()

    signal.signal(signal.SIGINT, request_shutdown)
    signal.signal(signal.SIGTERM, request_shutdown)
    node = None
    keyboard = None
    executor = None
    try:
        node = ViTaiSensorNode()
        # SDK collection, message preparation and fixed-rate publication run in
        # dedicated worker threads; the executor services node-level ROS callbacks.
        executor = MultiThreadedExecutor(num_threads=8)
        executor.add_node(node)
        keyboard = TerminalKeyboard(node.get_logger())
        while rclpy.ok() and not shutdown_requested.is_set():
            executor.spin_once(timeout_sec=0.05)
            if node.handle_key(keyboard.read_key()):
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Let bounded worker cleanup finish even if launch escalates its signal.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        if keyboard is not None:
            keyboard.close()
        # Stop executor callbacks before destroying worker timers/publishers.
        if executor is not None:
            if node is not None:
                executor.remove_node(node)
            executor.shutdown(timeout_sec=2.0)
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()