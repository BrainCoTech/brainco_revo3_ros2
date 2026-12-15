"""Bounded, thread-safe viewer cache; timestamps measure local ROS reception only."""
from collections import deque
from dataclasses import dataclass, field
import threading
import time

FINGERS = ("thumb", "index", "middle", "ring", "little")
RATE_WINDOW_S = 5.0

# SDK vitai_slip/profile.pyi: preserve names, translate only the presentation.
SLIP_MEANINGS = {
    "CONTACT": "初始接触", "INCIPIENT_SLIP": "初始滑移",
    "PARTIAL_SLIP": "局部滑移", "COMPLETE_SLIP": "完全滑移",
    "NO_OBJ": "未接触物体", "STEADY_HOLD": "稳定保持",
}


def describe_slip(name):
    return f"{name}（{SLIP_MEANINGS.get(name, '未知状态')}）"


PRODUCTS = ("raw_image", "depth_image", "force6d", "origin_markers", "markers", "marker_offsets", "vector", "slip_state")


@dataclass
class Sample:
    value: object = None
    received: float = None
    stamp: tuple = None
    frame_id: str = ""
    times: deque = field(default_factory=lambda: deque(maxlen=512))
    error: str = ""

    header_times: deque = field(default_factory=lambda: deque(maxlen=512))

    def health(self, now, stale_after):
        if self.received is None:
            return "NO DATA", None, 0.0
        age = max(0.0, now - self.received)
        if age > stale_after:
            return "STALE", age, 0.0
        recent = [t for t in self.times if now - t <= RATE_WINDOW_S]
        rate = ((len(recent) - 1) / (recent[-1] - recent[0])
                if len(recent) > 1 and recent[-1] > recent[0] else 0.0)
        return "LIVE", age, rate

    def header_intervals_ms(self, now):
        """Observed header gaps, not exposure timing or proof of every publication."""
        recent = [stamp for received, stamp in self.header_times
                  if now - received <= RATE_WINDOW_S]
        return [(b - a) / 1e6 for a, b in zip(recent, recent[1:]) if b > a]


class ViewerCache:
    def __init__(self):
        self.lock = threading.Lock()
        self.samples = {finger: {key: Sample() for key in PRODUCTS} for finger in FINGERS}
        # A second limit bounds memory even when ROS delivers unexpectedly high rates.
        self.force_history = {finger: deque(maxlen=2000) for finger in FINGERS}
        self.calibration = {finger: "" for finger in FINGERS}

    def put(self, finger, product, value, header, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            sample = self.samples[finger][product]
            sample.value, sample.received = value, now
            sample.stamp = (header.stamp.sec, header.stamp.nanosec)
            sample.frame_id = header.frame_id
            sample.times.append(now)
            stamp_ns = header.stamp.sec * 1_000_000_000 + header.stamp.nanosec
            # A backwards ROS clock starts a new interval history; never report
            # a rate spanning clock resets. Zero stamps are not timing evidence.
            if sample.header_times and stamp_ns <= sample.header_times[-1][1]:
                sample.header_times.clear()
            if stamp_ns > 0:
                sample.header_times.append((now, stamp_ns))
            sample.error = ""
            if product == "force6d":
                history = self.force_history[finger]
                history.append((now, value))
                while history and now - history[0][0] > 20.0:
                    history.popleft()

    def clear(self, finger, product):
        """Clear a product explicitly absent from the newest combined frame."""
        with self.lock:
            self.samples[finger][product] = Sample()

    def reject(self, finger, product, error):
        with self.lock:
            self.samples[finger][product].error = str(error)

    def set_calibration(self, finger, message):
        with self.lock:
            self.calibration[finger] = message

    def snapshot(self, finger, include_history=True):
        with self.lock:
            # Arrays are replaced, never mutated; copies of timestamps/deques
            # keep GUI iteration independent of ROS callbacks.
            samples = {key: Sample(s.value, s.received, s.stamp, s.frame_id,
                                   deque(s.times), s.error, deque(s.header_times))
                       for key, s in self.samples[finger].items()}
            return samples, (list(self.force_history[finger]) if include_history else []), self.calibration[finger]


def matched_markers(origin, offsets):
    """Only combine reference/offset arrays from the same ROS acquisition stamp."""
    return (origin.value is not None and offsets.value is not None
            and origin.stamp == offsets.stamp and origin.frame_id == offsets.frame_id
            and len(origin.value) == len(offsets.value))
