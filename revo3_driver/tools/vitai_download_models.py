#!/usr/bin/env python3

import argparse
import re
import shutil
import sys
import urllib.error
import urllib.request
from pathlib import Path


BASE_URL = (
    "https://app.brainco.cn/universal/"
    "bc-stark-sdk/libs/vts/checkpoints"
)

FINGERS = [
    "thumb",
    "index",
    "middle",
    "ring",
    "little",
]


def parse_args():
    parser = argparse.ArgumentParser(
        description=(
            "Download ViTai force models according to "
            "serial numbers in vitai_sensor.yaml."
        )
    )

    parser.add_argument(
        "--side",
        required=True,
        choices=["left", "right"],
        help="Hand side whose models should be downloaded.",
    )

    parser.add_argument(
        "--config",
        required=True,
        type=Path,
        help="Path to vitai_sensor.yaml.",
    )

    parser.add_argument(
        "--format",
        choices=["onnx", "trt", "rknn"],
        default="onnx",
        help="Force model format. Default: onnx",
    )

    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("vendor/vitai/models"),
        help=(
            "Model output directory relative to current working "
            "directory. Default: vendor/vitai/models"
        ),
    )

    parser.add_argument(
        "--force",
        action="store_true",
        help="Redownload files even if they already exist.",
    )

    parser.add_argument(
        "--dry-run",
        action="store_true",
        help="Show what would be downloaded without modifying anything.",
    )

    return parser.parse_args()


def find_side_block(lines, side):
    pattern = re.compile(
        rf"^(\s*){re.escape(side)}\s*:\s*(?:#.*)?$"
    )

    start = None
    side_indent = None

    for i, line in enumerate(lines):
        match = pattern.match(line)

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

        stripped = line.strip()

        if not stripped or stripped.startswith("#"):
            continue

        indent = len(line) - len(line.lstrip())

        if indent <= side_indent:
            end = i
            break

    return start, end


def parse_sensor_config(config_path, side):
    """
    Read finger -> serial_number from the selected hand.

    Supports:

        thumb: {serial_number: "...", force_model_path: "..."}

    and:

        thumb:
          serial_number: "..."
          force_model_path: "..."
    """

    text = config_path.read_text(encoding="utf-8")
    lines = text.splitlines(keepends=True)

    start, end = find_side_block(lines, side)

    result = {}

    for finger in FINGERS:
        finger_pattern = re.compile(
            rf"^(\s*){re.escape(finger)}\s*:\s*(.*)$"
        )

        finger_line = None
        finger_indent = None
        inline_content = None

        for i in range(start + 1, end):
            match = finger_pattern.match(lines[i])

            if match:
                finger_line = i
                finger_indent = len(match.group(1))
                inline_content = match.group(2)
                break

        if finger_line is None:
            continue

        # Compact YAML:
        #
        # thumb: {serial_number: "...", force_model_path: "..."}
        if "{" in inline_content and "}" in inline_content:
            match = re.search(
                r'serial_number\s*:\s*'
                r'(".*?"|\'.*?\'|[^,}\s]+)',
                inline_content,
            )

            if match:
                value = match.group(1).strip()
                result[finger] = strip_yaml_quotes(value)
            else:
                result[finger] = ""

            continue

        # Expanded YAML:
        #
        # thumb:
        #   serial_number: "..."
        for i in range(finger_line + 1, end):
            child = lines[i]

            stripped = child.strip()

            if not stripped or stripped.startswith("#"):
                continue

            indent = len(child) - len(child.lstrip())

            if indent <= finger_indent:
                break

            match = re.match(
                r'^\s*serial_number\s*:\s*'
                r'(".*?"|\'.*?\'|[^\s#]+)',
                child,
            )

            if match:
                result[finger] = strip_yaml_quotes(
                    match.group(1)
                )
                break

        result.setdefault(finger, "")

    return result


def strip_yaml_quotes(value):
    value = value.strip()

    if (
        len(value) >= 2
        and value[0] == value[-1]
        and value[0] in ("'", '"')
    ):
        return value[1:-1]

    return value


def update_force_model_path(
    config_path,
    side,
    finger,
    model_path,
):
    """
    Modify only:

        <side>.<finger>.force_model_path

    All other YAML text/comments remain unchanged.
    """

    text = config_path.read_text(encoding="utf-8")
    lines = text.splitlines(keepends=True)

    start, end = find_side_block(lines, side)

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

    # Compact form:
    #
    # thumb: {serial_number: "...", force_model_path: ""}
    if "{" in line and "}" in line:
        pattern = re.compile(
            r'(force_model_path\s*:\s*)'
            r'(".*?"|\'.*?\'|[^,}\s]+)'
        )

        if not pattern.search(line):
            raise RuntimeError(
                f"Cannot find force_model_path in "
                f"{side}.{finger}."
            )

        lines[finger_line] = pattern.sub(
            lambda m: (
                f'{m.group(1)}"{model_path}"'
            ),
            line,
            count=1,
        )

        config_path.write_text(
            "".join(lines),
            encoding="utf-8",
        )

        return

    # Expanded form:
    #
    # thumb:
    #   serial_number: "..."
    #   force_model_path: ""
    for i in range(finger_line + 1, end):
        child = lines[i]

        stripped = child.strip()

        if not stripped or stripped.startswith("#"):
            continue

        indent = len(child) - len(child.lstrip())

        if indent <= finger_indent:
            break

        match = re.match(
            r'^(\s*force_model_path\s*:\s*)'
            r'(".*?"|\'.*?\'|[^\s#]+)'
            r'(\s*(?:#.*)?(?:\n)?)$',
            child,
        )

        if match:
            newline = "\n" if child.endswith("\n") else ""

            comment = ""

            if "#" in match.group(3):
                pos = match.group(3).find("#")
                comment = (
                    " "
                    + match.group(3)[pos:].rstrip()
                )

            lines[i] = (
                f'{match.group(1)}"{model_path}"'
                f'{comment}{newline}'
            )

            config_path.write_text(
                "".join(lines),
                encoding="utf-8",
            )

            return

    raise RuntimeError(
        f"Cannot find force_model_path in "
        f"{side}.{finger}."
    )


def download_file(url, destination, force=False):
    """
    Download one file.

    Returns:
        True  -> downloaded
        False -> already existed
    """

    if destination.exists() and not force:
        print(
            f"  [EXISTS] {destination}"
        )
        return False

    destination.parent.mkdir(
        parents=True,
        exist_ok=True,
    )

    temp_path = destination.with_suffix(
        destination.suffix + ".part"
    )

    print(f"  [GET] {url}")

    try:
        request = urllib.request.Request(
            url,
            headers={
                "User-Agent": "Mozilla/5.0",
            },
        )

        with urllib.request.urlopen(
            request,
            timeout=60,
        ) as response:
            with temp_path.open("wb") as output:
                shutil.copyfileobj(
                    response,
                    output,
                )

        temp_path.replace(destination)

    except Exception:
        if temp_path.exists():
            temp_path.unlink()

        raise

    print(
        f"  [OK] {destination}"
    )

    return True


def make_relative_path(path, config_path):
    """
    Store a portable path in YAML.

    Prefer a path relative to the revo3_driver directory when
    possible.
    """

    try:
        cwd = Path.cwd().resolve()
        return path.resolve().relative_to(cwd).as_posix()

    except ValueError:
        return path.resolve().as_posix()


def main():
    args = parse_args()

    config_path = args.config.resolve()
    output_dir = args.output_dir.resolve()

    if not config_path.exists():
        print("[ERROR] Config file does not exist:")
        print(f"        {config_path}")
        return 1

    try:
        sensors = parse_sensor_config(
            config_path,
            args.side,
        )

    except Exception as exc:
        print(
            f"[ERROR] Failed to read configuration: "
            f"{exc}"
        )
        return 1

    print()
    print("=" * 72)
    print("ViTai Force Model Downloader")
    print("=" * 72)
    print(f"Side       : {args.side}")
    print(f"Format     : {args.format}")
    print(f"Config     : {config_path}")
    print(f"Output dir : {output_dir}")
    print()

    enabled = {
        finger: sn
        for finger, sn in sensors.items()
        if sn
    }

    if not enabled:
        print(
            f"[ERROR] No serial numbers configured "
            f"for '{args.side}'."
        )
        return 1

    print("Configured sensors:")

    for finger in FINGERS:
        sn = sensors.get(finger, "")

        if sn:
            print(
                f"  {finger:8s} -> {sn}"
            )
        else:
            print(
                f"  {finger:8s} -> DISABLED"
            )

    print()

    if args.dry_run:
        print("[DRY RUN] No files will be modified.")
        print()

    # Create one backup before changing YAML.
    backup_path = config_path.with_suffix(
        config_path.suffix + ".bak"
    )

    if not args.dry_run:
        if not backup_path.exists():
            shutil.copy2(
                config_path,
                backup_path,
            )

            print(
                f"[BACKUP] {backup_path}"
            )
            print()

    success_count = 0
    failure_count = 0

    for finger in FINGERS:
        sn = sensors.get(finger, "")

        if not sn:
            continue

        print("-" * 72)
        print(
            f"[{finger}] SN={sn}"
        )

        model_filename = (
            f"{sn}.{args.format}.enc"
        )

        sensor_dir = output_dir / sn

        model_path = (
            sensor_dir / model_filename
        )

        normalization_path = (
            sensor_dir
            / "normalization_params.json"
        )

        model_url = (
            f"{BASE_URL}/{sn}/"
            f"{model_filename}"
        )

        normalization_url = (
            f"{BASE_URL}/{sn}/"
            "normalization_params.json"
        )

        if args.dry_run:
            print(
                f"  MODEL URL : {model_url}"
            )
            print(
                f"  MODEL PATH: {model_path}"
            )
            print(
                f"  NORM URL  : {normalization_url}"
            )
            print(
                f"  NORM PATH : {normalization_path}"
            )
            continue

        try:
            # Model file is mandatory.
            download_file(
                model_url,
                model_path,
                force=args.force,
            )

            if (
                not model_path.exists()
                or model_path.stat().st_size == 0
            ):
                raise RuntimeError(
                    "Downloaded model file is empty."
                )

            # normalization_params.json
            download_file(
                normalization_url,
                normalization_path,
                force=args.force,
            )

            if (
                not normalization_path.exists()
                or normalization_path.stat().st_size == 0
            ):
                raise RuntimeError(
                    "Downloaded normalization file is empty."
                )

            yaml_model_path = make_relative_path(
                model_path,
                config_path,
            )

            # Immediately persist this finger.
            update_force_model_path(
                config_path,
                args.side,
                finger,
                yaml_model_path,
            )

            print(
                f"  [SAVE] "
                f"{args.side}.{finger}.force_model_path"
            )
            print(
                f"         = {yaml_model_path}"
            )

            success_count += 1

        except urllib.error.HTTPError as exc:
            print(
                f"  [ERROR] HTTP {exc.code}: "
                f"{exc.reason}"
            )

            failure_count += 1

        except urllib.error.URLError as exc:
            print(
                f"  [ERROR] Network error: "
                f"{exc.reason}"
            )

            failure_count += 1

        except Exception as exc:
            print(
                f"  [ERROR] {exc}"
            )

            failure_count += 1

    print()
    print("=" * 72)
    print("Result")
    print("=" * 72)

    if args.dry_run:
        print("Dry run completed.")
        return 0

    print(
        f"Successful sensors : {success_count}"
    )
    print(
        f"Failed sensors     : {failure_count}"
    )
    print(
        f"Config             : {config_path}"
    )
    print(
        f"Backup             : {backup_path}"
    )

    if failure_count:
        return 1

    return 0


if __name__ == "__main__":
    sys.exit(main())