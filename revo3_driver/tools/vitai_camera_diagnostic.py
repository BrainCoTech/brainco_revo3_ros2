#!/usr/bin/env python3
"""Capture one image from every ViTai module and isolate startup failures.

Stop vitai_sensor_node and other ViTai programs before running this tool.

Modes:
  sequential  Open, capture, and close one module at a time.
  staggered   Open all modules one by one, then capture from all concurrently.
  parallel    Open and capture all modules concurrently, like the ROS workers.
  all         Run the three modes in the order above.
"""

import argparse
from pathlib import Path
import re
import threading
import time

import cv2
import numpy as np
from pyvitaisdk import VTSDataType, VTSDeviceFinder, VTSensor


IMAGE_TYPES = {
    "raw": VTSDataType.RAW_IMG,
    "warped": VTSDataType.WARPED_IMG,
}


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--mode",
        choices=("sequential", "staggered", "parallel", "all"),
        default="sequential",
        help="Diagnostic mode; default: sequential.",
    )
    parser.add_argument(
        "--image-type",
        choices=tuple(IMAGE_TYPES),
        default="raw",
        help="SDK image product; raw isolates camera transport, warped also exercises preprocessing.",
    )
    parser.add_argument(
        "--frames",
        type=int,
        default=10,
        help="Frames collected per module; default: 10.",
    )
    parser.add_argument(
        "--settle-s",
        type=float,
        default=1.0,
        help="Delay between modes so SDK sessions can release; default: 1.0.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("/tmp/vitai_camera_diagnostic"),
        help="PNG output directory; default: /tmp/vitai_camera_diagnostic.",
    )
    args = parser.parse_args()
    if args.frames <= 0:
        parser.error("--frames must be positive")
    if args.settle_s < 0:
        parser.error("--settle-s must be nonnegative")
    return args


def safe_name(value):
    return re.sub(r"[^A-Za-z0-9_.-]+", "_", str(value))


def collect_frames(sensor, data_type, frames):
    started = time.perf_counter()
    last_image = None
    for _ in range(frames):
        data = sensor.collect_sensor_data(data_type)
        image = data.get(data_type)
        if image is None:
            raise RuntimeError("SDK returned no image")
        image = np.asarray(image)
        if image.size == 0 or image.ndim not in (2, 3):
            raise RuntimeError(
                f"invalid image shape={image.shape} dtype={image.dtype}"
            )
        last_image = image.copy()
    elapsed = time.perf_counter() - started
    return last_image, elapsed


def save_image(output_dir, mode, config, image):
    output_dir.mkdir(parents=True, exist_ok=True)
    path = output_dir / (
        f"{mode}_{safe_name(config.SN)}_video{config.index}.png"
    )
    encoded = image
    if image.ndim == 3 and image.shape[2] == 3:
        encoded = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    if not cv2.imwrite(str(path), encoded):
        raise RuntimeError(f"cv2.imwrite failed: {path}")
    return path


def make_result(config, image, elapsed, frames, output_dir, mode):
    path = save_image(output_dir, mode, config, image)
    return {
        "ok": True,
        "index": config.index,
        "shape": tuple(image.shape),
        "dtype": str(image.dtype),
        "elapsed": elapsed,
        "hz": frames / elapsed if elapsed > 0 else float("inf"),
        "path": path,
        "error": "",
    }


def failure(config, error):
    return {
        "ok": False,
        "index": config.index,
        "shape": (),
        "dtype": "",
        "elapsed": 0.0,
        "hz": 0.0,
        "path": None,
        "error": str(error),
    }


def release(sensor):
    if sensor is None:
        return
    try:
        sensor.release()
    except Exception as error:
        print(f"[WARN] release failed: {error}")


def run_sequential(devices, data_type, frames, output_dir):
    results = {}
    for config in devices:
        sensor = None
        print(f"[sequential] opening {config.SN} (/dev/video{config.index})")
        try:
            sensor = VTSensor(config=config)
            image, elapsed = collect_frames(sensor, data_type, frames)
            results[config.SN] = make_result(
                config, image, elapsed, frames, output_dir, "sequential"
            )
        except Exception as error:
            results[config.SN] = failure(config, error)
        finally:
            release(sensor)
    return results


def run_parallel(devices, data_type, frames, output_dir):
    results = {}
    results_lock = threading.Lock()
    barrier = threading.Barrier(len(devices))

    def worker(config):
        sensor = None
        try:
            barrier.wait()
            sensor = VTSensor(config=config)
            image, elapsed = collect_frames(sensor, data_type, frames)
            result = make_result(
                config, image, elapsed, frames, output_dir, "parallel"
            )
        except Exception as error:
            result = failure(config, error)
        finally:
            release(sensor)
        with results_lock:
            results[config.SN] = result

    threads = [
        threading.Thread(target=worker, args=(config,), name=f"vitai-{config.SN}")
        for config in devices
    ]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    return results


def run_staggered(devices, data_type, frames, output_dir):
    sessions = {}
    results = {}

    # Keep successful sessions open so concurrent capture exercises the shared
    # USB link without also racing SDK constructors.
    for config in devices:
        print(f"[staggered] opening {config.SN} (/dev/video{config.index})")
        try:
            sessions[config.SN] = (config, VTSensor(config=config))
        except Exception as error:
            results[config.SN] = failure(config, error)

    results_lock = threading.Lock()
    barrier = threading.Barrier(len(sessions)) if sessions else None

    def worker(config, sensor):
        try:
            barrier.wait()
            image, elapsed = collect_frames(sensor, data_type, frames)
            result = make_result(
                config, image, elapsed, frames, output_dir, "staggered"
            )
        except Exception as error:
            result = failure(config, error)
        with results_lock:
            results[config.SN] = result

    threads = [
        threading.Thread(
            target=worker,
            args=(config, sensor),
            name=f"vitai-{serial}",
        )
        for serial, (config, sensor) in sessions.items()
    ]
    try:
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join()
    finally:
        for _, sensor in sessions.values():
            release(sensor)
    return results


def print_results(mode, devices, results):
    print()
    print(f"{mode}:")
    print("SN                    video  result  shape/dtype          Hz      output/error")
    for config in devices:
        result = results.get(config.SN, failure(config, "worker produced no result"))
        if result["ok"]:
            image = f"{result['shape']}/{result['dtype']}"
            detail = str(result["path"])
            state = "PASS"
        else:
            image = "-"
            detail = result["error"]
            state = "FAIL"
        print(
            f"{config.SN:21s} {config.index:5d}  {state:6s}  "
            f"{image:20s} {result['hz']:6.1f}  {detail}"
        )


def explain(all_results):
    failed = {
        mode: [serial for serial, result in results.items() if not result["ok"]]
        for mode, results in all_results.items()
    }
    print()
    print("Interpretation:")
    if failed.get("sequential"):
        print(
            "  Sequential capture failed: inspect the listed module, cable, port, "
            "permissions, or camera firmware before blaming ROS."
        )
    elif failed.get("staggered"):
        print(
            "  Individual modules pass but staggered capture fails: suspect shared "
            "USB bandwidth, hub power, cable quality, or concurrent streaming."
        )
    elif failed.get("parallel"):
        print(
            "  Staggered capture passes but parallel startup fails: hardware streaming "
            "works; suspect concurrent SDK/VTSensor initialization."
        )
    elif all_results:
        print(
            "  All selected image tests pass. The camera path is healthy; investigate "
            "algorithm products, force-model initialization, or ROS-node scheduling."
        )


def main():
    args = parse_args()
    finder = VTSDeviceFinder()
    devices = list(finder.get_devices())
    print(f"Found {len(devices)} ViTai module(s).")
    for config in devices:
        print(f"  {config.SN}: /dev/video{config.index} ({config.name})")
    if not devices:
        return 1

    modes = (
        ("sequential", "staggered", "parallel")
        if args.mode == "all"
        else (args.mode,)
    )
    runners = {
        "sequential": run_sequential,
        "staggered": run_staggered,
        "parallel": run_parallel,
    }
    data_type = IMAGE_TYPES[args.image_type]
    all_results = {}

    for position, mode in enumerate(modes):
        if position:
            time.sleep(args.settle_s)
        print(f"\nRunning {mode} mode ({args.frames} {args.image_type} frames/module)...")
        results = runners[mode](
            devices, data_type, args.frames, args.output_dir.resolve()
        )
        all_results[mode] = results
        print_results(mode, devices, results)

    explain(all_results)
    print(f"\nImages: {args.output_dir.resolve()}")
    return 1 if any(
        not result["ok"]
        for results in all_results.values()
        for result in results.values()
    ) else 0


if __name__ == "__main__":
    raise SystemExit(main())
