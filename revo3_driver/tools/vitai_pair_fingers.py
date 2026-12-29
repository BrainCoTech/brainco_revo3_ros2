#!/usr/bin/env python3

import argparse
import re
import shutil
import sys
from pathlib import Path

import cv2

from pyvitaisdk import (
    VTSDeviceFinder,
    VTSensor,
    VTSDataType,
)


FINGERS = [
    "thumb",
    "index",
    "middle",
    "ring",
    "little",
]

FINGER_KEYS = {
    ord("1"): "thumb",
    ord("2"): "index",
    ord("3"): "middle",
    ord("4"): "ring",
    ord("5"): "little",
}

FINGER_DISPLAY = {
    "thumb": "Thumb",
    "index": "Index",
    "middle": "Middle",
    "ring": "Ring",
    "little": "Little",
}


def parse_args():
    parser = argparse.ArgumentParser(
        description="Pair ViTai sensors with Revo3 fingers."
    )

    parser.add_argument(
        "--side",
        required=True,
        choices=["left", "right"],
        help="Hand side to configure.",
    )

    parser.add_argument(
        "--config",
        required=True,
        type=Path,
        help="Path to vitai_sensor.yaml.",
    )

    return parser.parse_args()


def select_finger(sn, sensor, assigned_fingers):
    """
    Display live image and let the user assign the sensor to a finger.

    Keys:
        1 -> thumb
        2 -> index
        3 -> middle
        4 -> ring
        5 -> little
        s -> skip
        q -> quit
    """

    window_name = f"ViTai Pairing - {sn}"

    print()
    print("=" * 70)
    print(f"Sensor SN: {sn}")
    print()
    print("Press:")
    print("  1 -> thumb")
    print("  2 -> index")
    print("  3 -> middle")
    print("  4 -> ring")
    print("  5 -> little")
    print("  s -> skip")
    print("  q -> quit")
    print()

    if assigned_fingers:
        print(
            "Already assigned: "
            + ", ".join(sorted(assigned_fingers))
        )

    print("=" * 70)

    cv2.namedWindow(window_name, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(window_name, 800, 600)

    try:
        while True:
            try:
                data = sensor.collect_sensor_data(
                    VTSDataType.WARPED_IMG
                )

                image = data.get(VTSDataType.WARPED_IMG)

                if image is None:
                    print(f"[WARN] No image received from {sn}")
                    continue

                display_image = image.copy()

                # If the SDK image uses RGB while OpenCV expects BGR,
                # convert it for display.
                if (
                    len(display_image.shape) == 3
                    and display_image.shape[2] == 3
                ):
                    display_image = cv2.cvtColor(
                        display_image,
                        cv2.COLOR_RGB2BGR,
                    )
                    display_image = cv2.resize(
                    display_image,
                    None,
                    fx=2.0,
                    fy=2.0,
                    interpolation=cv2.INTER_LINEAR,
                )
                cv2.putText(
                    display_image,
                    f"SN: {sn}",
                    (20, 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (255, 255, 255),
                    2,
                )

                cv2.putText(
                    display_image,
                    "1 Thumb | 2 Index | 3 Middle | 4 Ring | 5 Little",
                    (20, 60),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.50,
                    (255, 255, 255),
                    2,
                )

                cv2.putText(
                    display_image,
                    "S Skip | Q Quit",
                    (20, 90),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.50,
                    (255, 255, 255),
                    2,
                )

                cv2.imshow(window_name, display_image)

            except Exception as exc:
                print(f"[WARN] Failed to read image from {sn}: {exc}")

            key = cv2.waitKey(10) & 0xFF

            if key in FINGER_KEYS:
                finger = FINGER_KEYS[key]

                if finger in assigned_fingers:
                    print(
                        f"[WARN] {finger} has already been assigned. "
                        "Choose another finger."
                    )
                    continue

                return finger

            if key == ord("s"):
                return None

            if key == ord("q"):
                raise KeyboardInterrupt

    finally:
        cv2.destroyWindow(window_name)


def find_side_block(lines, side):
    """
    Find the line range belonging to:

        left:
          ...
    or:
        right:
          ...

    under ros__parameters.

    Returns:
        (start_index, end_index)
    """

    side_pattern = re.compile(
        rf"^(\s*){re.escape(side)}\s*:\s*(?:#.*)?$"
    )

    start = None
    side_indent = None

    for i, line in enumerate(lines):
        match = side_pattern.match(line)

        if match:
            start = i
            side_indent = len(match.group(1))
            break

    if start is None:
        raise RuntimeError(
            f"Cannot find '{side}:' section in YAML."
        )

    end = len(lines)

    for i in range(start + 1, len(lines)):
        line = lines[i]

        # Ignore empty lines and comments when finding the next
        # section at the same indentation level.
        stripped = line.strip()

        if not stripped or stripped.startswith("#"):
            continue

        indent = len(line) - len(line.lstrip())

        if indent <= side_indent:
            end = i
            break

    return start, end


def update_serial_numbers(config_path, side, pairings):
    """
    Update only serial_number fields inside the selected hand.

    Supports the current compact format:

        thumb: {serial_number: "", force_model_path: ""}

    Also supports expanded form:

        thumb:
          serial_number: ""
          force_model_path: ""

    Other YAML content is preserved as text.
    """

    text = config_path.read_text(encoding="utf-8")
    lines = text.splitlines(keepends=True)

    start, end = find_side_block(lines, side)

    for finger, sn in pairings.items():

        finger_pattern = re.compile(
            rf"^(\s*){re.escape(finger)}\s*:\s*(.*)$"
        )

        finger_line = None
        finger_indent = None

        for i in range(start + 1, end):
            match = finger_pattern.match(lines[i])

            if match:
                finger_line = i
                finger_indent = len(match.group(1))
                break

        if finger_line is None:
            raise RuntimeError(
                f"Cannot find '{side}.{finger}' in YAML."
            )

        line = lines[finger_line]

        # ----------------------------------------------------------
        # Case 1:
        #
        # thumb: {serial_number: "", force_model_path: ""}
        # ----------------------------------------------------------

        if "{" in line and "}" in line:

            serial_pattern = re.compile(
                r'(serial_number\s*:\s*)'
                r'(".*?"|\'.*?\'|[^,}\s]+)'
            )

            if not serial_pattern.search(line):
                raise RuntimeError(
                    f"Cannot find serial_number in "
                    f"'{side}.{finger}'."
                )

            lines[finger_line] = serial_pattern.sub(
                lambda m: f'{m.group(1)}"{sn}"',
                line,
                count=1,
            )

            continue

        # ----------------------------------------------------------
        # Case 2:
        #
        # thumb:
        #   serial_number: ""
        #   force_model_path: ""
        # ----------------------------------------------------------

        serial_found = False

        for i in range(finger_line + 1, end):
            child_line = lines[i]

            stripped = child_line.strip()

            if not stripped or stripped.startswith("#"):
                continue

            indent = len(child_line) - len(child_line.lstrip())

            # Reached the next finger / next YAML block.
            if indent <= finger_indent:
                break

            serial_match = re.match(
                r'^(\s*serial_number\s*:\s*)'
                r'(".*?"|\'.*?\'|[^\s#]+)'
                r'(\s*(?:#.*)?(?:\n)?)$',
                child_line,
            )

            if serial_match:
                newline = "\n" if child_line.endswith("\n") else ""

                # Preserve an optional trailing comment.
                comment = ""

                if "#" in serial_match.group(3):
                    comment_pos = serial_match.group(3).find("#")
                    comment = " " + serial_match.group(3)[comment_pos:].rstrip()

                lines[i] = (
                    f'{serial_match.group(1)}"{sn}"'
                    f'{comment}{newline}'
                )

                serial_found = True
                break

        if not serial_found:
            raise RuntimeError(
                f"Cannot find serial_number in "
                f"'{side}.{finger}'."
            )

    new_text = "".join(lines)

    return new_text


def read_serial_numbers(config_path, side):
    """Read the configured finger serial numbers for one hand."""

    text = config_path.read_text(encoding="utf-8")
    lines = text.splitlines(keepends=True)
    start, end = find_side_block(lines, side)
    serial_numbers = {}

    for finger in FINGERS:
        finger_pattern = re.compile(
            rf"^(\s*){re.escape(finger)}\s*:\s*(.*)$"
        )
        finger_line = None
        finger_indent = None

        for i in range(start + 1, end):
            match = finger_pattern.match(lines[i])
            if match:
                finger_line = i
                finger_indent = len(match.group(1))
                break

        if finger_line is None:
            continue

        line = lines[finger_line]

        # Compact form: finger: {serial_number: "...", ...}
        if "{" in line and "}" in line:
            match = re.search(
                r"serial_number\s*:\s*"
                r"(?:\"([^\"]*)\"|'([^']*)'|([^,}\s#]+))",
                line,
            )
            if match:
                serial_numbers[finger] = next(
                    (value for value in match.groups() if value is not None),
                    "",
                ).strip()
            continue

        # Expanded form:
        # finger:
        #   serial_number: "..."
        for i in range(finger_line + 1, end):
            child_line = lines[i]
            stripped = child_line.strip()
            if not stripped or stripped.startswith("#"):
                continue

            indent = len(child_line) - len(child_line.lstrip())
            if indent <= finger_indent:
                break

            match = re.match(
                r"^\s*serial_number\s*:\s*"
                r"(?:\"([^\"]*)\"|'([^']*)'|([^\s#]+))",
                child_line,
            )
            if match:
                serial_numbers[finger] = next(
                    (value for value in match.groups() if value is not None),
                    "",
                ).strip()
                break

    return serial_numbers


def filter_devices_for_side(devices, config_path, side):
    """Exclude sensors already owned by the other hand in the YAML config."""

    other_side = "right" if side == "left" else "left"
    selected_config = read_serial_numbers(config_path, side)
    other_config = read_serial_numbers(config_path, other_side)
    other_serials = {sn for sn in other_config.values() if sn}
    conflicts = sorted(
        {sn for sn in selected_config.values() if sn} & other_serials
    )

    selected = []
    excluded = []
    for device in devices:
        if str(device.SN) in other_serials:
            excluded.append(device)
        else:
            selected.append(device)

    return selected, excluded, other_side, conflicts


def check_duplicate_sns(pairings):
    sns = list(pairings.values())

    if len(sns) != len(set(sns)):
        raise RuntimeError(
            "Duplicate serial numbers detected in pairing result."
        )


def print_pairing_result(pairings):
    print()
    print("=" * 70)
    print("Pairing result")
    print("=" * 70)

    for finger in FINGERS:
        sn = pairings.get(finger)

        if sn:
            print(f"{finger:8s} -> {sn}")
        else:
            print(f"{finger:8s} -> NOT ASSIGNED")


def main():
    args = parse_args()

    config_path = args.config.resolve()
    side = args.side

    if not config_path.exists():
        print(f"[ERROR] Config file not found:")
        print(f"        {config_path}")
        return 1

    print(f"Config : {config_path}")
    print(f"Side   : {side}")
    print()
    print("Searching for ViTai sensors...")

    finder = VTSDeviceFinder()

    all_devices = list(finder.get_devices())

    print(f"Found {len(all_devices)} ViTai sensor(s).")
    print()

    if not all_devices:
        print("[ERROR] No ViTai sensor found.")
        return 1

    for device in all_devices:
        print(
            f"  SN={device.SN}, "
            f"index={device.index}, "
            f"name={device.name}"
        )

    try:
        devices, excluded, other_side, conflicts = filter_devices_for_side(
            all_devices,
            config_path,
            side,
        )
    except Exception as exc:
        print(f"[ERROR] Failed to read hand mappings from YAML: {exc}")
        return 1

    print()
    if excluded:
        print(
            f"Skipping {len(excluded)} sensor(s) configured under "
            f"'{other_side}':"
        )
        for device in excluded:
            print(f"  SN={device.SN}, index={device.index}")
    else:
        print(
            f"[WARN] No connected sensor is configured under '{other_side}'. "
            "The script cannot infer hand side from USB enumeration alone."
        )
        print(
            f"[WARN] If both hands are connected, configure '{other_side}' "
            "first or disconnect it while pairing."
        )

    if conflicts:
        print()
        print(
            "[WARN] These serial numbers are configured under both hands; "
            f"'{other_side}' is treated as authoritative during this run:"
        )
        for sn in conflicts:
            print(f"  {sn}")

    if not devices:
        print()
        print(
            f"[ERROR] No sensors remain for '{side}' after excluding "
            f"the '{other_side}' mappings."
        )
        return 1

    print()
    print("Starting finger pairing.")
    print(
        "Touch or cover a fingertip and identify it "
        "from the live image."
    )

    pairings = {}

    try:
        for device in devices:

            sn = device.SN

            print()
            print(
                f"[INFO] Opening sensor "
                f"SN={sn}, index={device.index}"
            )

            sensor = None

            try:
                sensor = VTSensor(
                    config=device,
                    marker_size=20,
                )

                finger = select_finger(
                    sn,
                    sensor,
                    set(pairings.keys()),
                )

                if finger is None:
                    print(f"[SKIP] {sn}")
                    continue

                pairings[finger] = sn

                print(
                    f"[OK] {FINGER_DISPLAY[finger]} "
                    f"<-> {sn}"
                )

            except KeyboardInterrupt:
                raise

            except Exception as exc:
                print(
                    f"[ERROR] Failed to process "
                    f"{sn}: {exc}"
                )

            finally:
                if sensor is not None:
                    try:
                        sensor.release()
                    except Exception:
                        pass

    except KeyboardInterrupt:
        print()
        print("[INFO] Pairing cancelled by user.")
        cv2.destroyAllWindows()
        return 1

    finally:
        cv2.destroyAllWindows()

    print_pairing_result(pairings)

    if not pairings:
        print()
        print("[ERROR] No sensors were paired.")
        return 1

    check_duplicate_sns(pairings)

    # For a normal five-finger hand, warn if pairing is incomplete.
    missing = [
        finger
        for finger in FINGERS
        if finger not in pairings
    ]

    if missing:
        print()
        print(
            "[WARN] The following fingers were not assigned:"
        )

        for finger in missing:
            print(f"       {finger}")

    print()
    answer = input(
        f"Write these SN mappings to "
        f"{side} in vitai_sensor.yaml? [y/N]: "
    ).strip().lower()

    if answer not in ("y", "yes"):
        print("[INFO] YAML was not modified.")
        return 0

    try:
        new_text = update_serial_numbers(
            config_path,
            side,
            pairings,
        )
    except Exception as exc:
        print(f"[ERROR] Failed to prepare YAML update: {exc}")
        return 1

    # Backup before modifying the original file.
    backup_path = config_path.with_suffix(
        config_path.suffix + ".bak"
    )

    try:
        shutil.copy2(config_path, backup_path)

        config_path.write_text(
            new_text,
            encoding="utf-8",
        )

    except Exception as exc:
        print(f"[ERROR] Failed to write YAML: {exc}")
        return 1

    print()
    print("[OK] Configuration updated:")
    print(f"     {config_path}")

    print()
    print("[OK] Backup created:")
    print(f"     {backup_path}")

    print()
    print(
        f"Only {side}.<finger>.serial_number "
        "was modified."
    )

    return 0


if __name__ == "__main__":
    sys.exit(main())