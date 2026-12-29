#!/usr/bin/env python3
"""Minimal five-finger ViTai collect(all products) long benchmark.

This version intentionally removes almost all runtime work:
- no ROS
- no visualization
- no rolling-window reporting
- no shared statistics lock
- no per-frame product completeness checks
- no NumPy work inside the collect loop

Each finger thread only does:
    session.collect(PRODUCTS)
    record collect duration locally

All statistics are computed after the test finishes.

Example:
    python3 vitai_collect_benchmark_minimal.py \
        --side right \
        --duration 300 \
        --json /tmp/vitai_collect_minimal.json
"""

import argparse
import json
import math
from pathlib import Path
import sys
import threading
import time

import numpy as np
import yaml


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "vitai_node"))

from vitai_backend import ViTaiBackend


FINGERS = ("thumb", "index", "middle", "ring", "little")

PRODUCTS = (
    # "RAW_IMG",
    # "DEPTH_MAP",
    "MARKER_ORIGIN_VECTOR",
    "MARKER_CURRENT_VECTOR",
    "MARKER_OFFSET_VECTOR",
    # "XYZ_VECTOR",
    # "FORCE6D_VECTOR",
    "SLIP_STATE",
)


def summarize_ms(values):
    if not values:
        return None

    array = np.asarray(values, dtype=np.float64)

    return {
        "min": float(np.min(array)),
        "mean": float(np.mean(array)),
        "p50": float(np.percentile(array, 50)),
        "p95": float(np.percentile(array, 95)),
        "p99": float(np.percentile(array, 99)),
        "max": float(np.max(array)),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)

    parser.add_argument(
        "--config",
        type=Path,
        default=ROOT / "config/vitai_sensor.yaml",
    )
    parser.add_argument(
        "--side",
        choices=("left", "right"),
        default="right",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=300.0,
        help="Measured seconds; default: 300",
    )
    parser.add_argument(
        "--warmup",
        type=int,
        default=10,
        help="Unmeasured collect calls per finger",
    )
    parser.add_argument(
        "--rate",
        type=float,
        default=0.0,
        help="Optional per-finger rate cap; 0 = unpaced",
    )
    parser.add_argument(
        "--skip-calibration",
        action="store_true",
    )
    parser.add_argument(
        "--json",
        type=Path,
        help="Optional JSON result file",
    )

    args = parser.parse_args()

    if (
        not math.isfinite(args.duration)
        or args.duration <= 0
        or args.warmup < 0
        or not math.isfinite(args.rate)
        or args.rate < 0
    ):
        parser.error(
            "duration must be positive; "
            "warmup/rate must be nonnegative and finite"
        )

    # ---- Load configured serial numbers / models.
    with args.config.open() as stream:
        config = yaml.safe_load(stream)

    block = config.get(
        "/**/vitai_sensor",
        config.get("vitai_sensor", {}),
    )
    hand = block.get("ros__parameters", {}).get(args.side, {})

    bindings = {}

    for finger in FINGERS:
        entry = hand.get(finger, {})

        serial = str(
            entry.get("serial_number", "")
        ).strip()

        if not serial:
            raise ValueError(
                f"Missing {args.side}.{finger}.serial_number "
                f"in {args.config}"
            )

        model = str(
            entry.get("force_model_path", "")
        ).strip()

        if model:
            path = Path(model).expanduser()

            if not path.is_absolute():
                path = ROOT / path

            if not path.is_file():
                raise FileNotFoundError(path)

            model = str(path.resolve())

        bindings[finger] = (serial, model)

    if len({serial for serial, _ in bindings.values()}) != 5:
        raise ValueError(
            "Five unique finger serial numbers are required"
        )

    # ---- Discover devices.
    backend = ViTaiBackend()
    devices = backend.discover()

    missing = [
        serial
        for serial, _ in bindings.values()
        if serial not in devices
    ]

    if missing:
        raise RuntimeError(
            f"Sensors not discovered: {missing}; "
            f"discovered: {sorted(devices)}"
        )

    print(
        f"Side={args.side}, duration={args.duration:g}s, "
        f"warmup={args.warmup}, rate={args.rate:g}Hz "
        "(0=unpaced)"
    )
    print("Products: " + ", ".join(PRODUCTS))
    print(
        "Minimal mode: no rolling stats, no shared stats lock, "
        "no per-frame completeness checks.",
        flush=True,
    )

    stop = threading.Event()
    barrier = threading.Barrier(5, timeout=120)

    # Each worker writes only its own entry at shutdown.
    results = {}

    def worker(finger):
        serial, model = bindings[finger]

        session = None
        durations_ms = []
        started = None
        error_text = ""

        try:
            session = backend.open(
                devices[serial],
                PRODUCTS,
                model,
            )

            if not args.skip_calibration:
                session.calibrate()

            for _ in range(args.warmup):
                if stop.is_set():
                    return
                session.collect(PRODUCTS)

            print(
                f"{finger}: ready ({serial})",
                flush=True,
            )

            barrier.wait()

            started = time.perf_counter()
            deadline = started + args.duration

            period = (
                1.0 / args.rate
                if args.rate
                else 0.0
            )
            next_collect = started

            while (
                not stop.is_set()
                and time.perf_counter() < deadline
            ):
                if period:
                    wait_s = (
                        next_collect
                        - time.perf_counter()
                    )
                    if wait_s > 0:
                        if stop.wait(wait_s):
                            break

                if time.perf_counter() >= deadline:
                    break

                before_ns = time.perf_counter_ns()

                # Intentionally do nothing with returned data.
                session.collect(PRODUCTS)

                after_ns = time.perf_counter_ns()

                durations_ms.append(
                    (after_ns - before_ns) / 1e6
                )

                if period:
                    now = time.perf_counter()

                    next_collect += (
                        max(
                            1,
                            math.floor(
                                (now - next_collect) / period
                            ) + 1,
                        )
                        * period
                    )

        except threading.BrokenBarrierError:
            error_text = (
                "Startup synchronization failed "
                "or was interrupted"
            )
            stop.set()

        except Exception as error:
            error_text = (
                f"{type(error).__name__}: {error}"
            )
            stop.set()

            try:
                barrier.abort()
            except Exception:
                pass

        finally:
            elapsed = (
                time.perf_counter() - started
                if started is not None
                else 0.0
            )

            if session is not None:
                try:
                    session.close()
                except Exception as error:
                    if error_text:
                        error_text += "; "
                    error_text += (
                        f"close: {error}"
                    )

            stats = summarize_ms(durations_ms)

            results[finger] = {
                "serial": serial,
                "elapsed_s": elapsed,
                "successful_calls": len(durations_ms),
                "collect_hz": (
                    len(durations_ms) / elapsed
                    if elapsed
                    else 0.0
                ),
                "collect_ms": stats,
                "error": error_text,
            }

    threads = [
        threading.Thread(
            target=worker,
            args=(finger,),
            name=f"collect-{finger}",
        )
        for finger in FINGERS
    ]

    try:
        for thread in threads:
            thread.start()

        while any(
            thread.is_alive()
            for thread in threads
        ):
            for thread in threads:
                thread.join(timeout=0.2)

    except KeyboardInterrupt:
        print(
            "\nStopping; waiting for in-flight SDK calls...",
            flush=True,
        )

        stop.set()

        try:
            barrier.abort()
        except Exception:
            pass

    finally:
        for thread in threads:
            if thread.ident is not None:
                thread.join()

    print(
        "\n"
        "finger    calls    Hz"
        "      mean     P50     P95     P99     max (ms)"
    )

    for finger in FINGERS:
        result = results[finger]
        stats = result.get("collect_ms") or {}

        print(
            f"{finger:8} "
            f"{result['successful_calls']:6d} "
            f"{result['collect_hz']:6.1f} "
            f"{stats.get('mean', float('nan')):8.2f} "
            f"{stats.get('p50', float('nan')):8.2f} "
            f"{stats.get('p95', float('nan')):8.2f} "
            f"{stats.get('p99', float('nan')):8.2f} "
            f"{stats.get('max', float('nan')):8.2f}"
        )

        if result["error"]:
            print(
                f"  error: {result['error']}"
            )

    report = {
        "side": args.side,
        "duration_requested_s": args.duration,
        "warmup": args.warmup,
        "rate_hz": args.rate,
        "products": PRODUCTS,
        "interrupted_or_failed": stop.is_set(),
        "fingers": results,
    }

    if args.json:
        args.json.write_text(
            json.dumps(
                report,
                indent=2,
                ensure_ascii=False,
            ) + "\n"
        )
        print(f"Saved: {args.json}")

    failed = (
        stop.is_set()
        or any(
            result["error"]
            for result in results.values()
        )
    )

    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
