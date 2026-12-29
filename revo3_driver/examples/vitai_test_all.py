#!/usr/bin/env python3
"""只读汇总手指、SDK SN/index 与系统视频节点，不采集、不标定、不修改配置。"""

import argparse
from collections import defaultdict
import os
from pathlib import Path
import re
import subprocess
import sys

import yaml

FINGERS = ("thumb", "index", "middle", "ring", "little")
DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / "config" / "vitai_sensor.yaml"


def load_bindings(path):
    with path.open(encoding="utf-8") as stream:
        document = yaml.safe_load(stream) or {}
    block = document.get("/**/vitai_sensor", document.get("vitai_sensor", {}))
    params = block.get("ros__parameters", {})
    if not params:
        raise ValueError("未找到 vitai_sensor 的 ros__parameters")
    bindings = defaultdict(list)
    for side in ("left", "right"):
        for finger in FINGERS:
            serial = str(params.get(side, {}).get(finger, {}).get("serial_number", "")).strip()
            if serial:
                # 保留重复绑定，不能悄悄覆盖配置错误。
                bindings[serial].append(f"{side}.{finger}")
    return bindings


def read_text(path):
    try:
        return path.read_text(encoding="utf-8").strip()
    except OSError:
        return ""


def query(command):
    try:
        result = subprocess.run(
            command, capture_output=True, text=True, timeout=3, check=False,
            env={**os.environ, "LC_ALL": "C"})
        return result.stdout if result.returncode == 0 else ""
    except (OSError, subprocess.TimeoutExpired):
        return ""


def interface_type(info):
    # 必须解析当前节点的 Device Caps，而不是整个物理设备的 Capabilities。
    match = re.search(r"Device Caps\s*:[^\n]*\n((?:\t\t[^\n]*\n)*)", info)
    if not match:
        return "未知（能力查询失败）"
    capabilities = match.group(1)
    types = []
    if "Video Capture" in capabilities:
        types.append("图像接口")
    if "Metadata Capture" in capabilities:
        types.append("元数据接口")
    return " + ".join(types) or "其他接口"


def video_devices(root=Path("/sys/class/video4linux")):
    devices = []
    entries = [p for p in root.glob("video*") if p.name[5:].isdigit()]
    for entry in sorted(entries, key=lambda p: int(p.name[5:])):
        path = "/dev/" + entry.name
        properties = query(["udevadm", "info", "--query=property", "--name", path])
        fields = dict(line.split("=", 1) for line in properties.splitlines() if "=" in line)
        serial = fields.get("ID_SERIAL_SHORT", "")
        if not serial:
            device = (entry / "device").resolve()
            for parent in (device, *device.parents):
                if (parent / "idVendor").exists():
                    # 只取最近 USB 设备的 SN，不取上游 hub 的 SN。
                    serial = read_text(parent / "serial")
                    break
        devices.append({
            "path": path, "serial": serial, "name": read_text(entry / "name"),
            "type": interface_type(query(["v4l2-ctl", "--device", path, "--info"]))})
    return devices


def owner_label(bindings, serial):
    owners = bindings.get(serial, [])
    if len(owners) > 1:
        return "重复绑定:" + ",".join(owners)
    return owners[0] if owners else "未绑定"


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG,
                        help="默认读取包内 config/vitai_sensor.yaml")
    parser.add_argument("--system-only", action="store_true",
                        help="只核对 YAML 与系统节点，不导入 ViTai SDK")
    args = parser.parse_args(argv)
    try:
        bindings = load_bindings(args.config)
    except (OSError, ValueError, TypeError, AttributeError, yaml.YAMLError) as error:
        print(f"[ERROR] 配置读取失败: {error}", file=sys.stderr)
        return 1

    print(f"配置：{args.config.resolve()}")
    videos = video_devices()
    sdk_devices = None
    failed = False
    if not args.system_only:
        try:
            from pyvitaisdk import VTSDeviceFinder
            finder = VTSDeviceFinder()
            sdk_devices = finder.get_devices()
            print(f"SDK SN：{finder.get_sns()}")
            print(f"SDK index：{finder.indexes()}")
            print(f"SDK设备数量：{finder.count()}")
        except Exception as error:
            failed = True
            print(f"[WARN] SDK发现失败：{error}；仍列出系统节点。")

    if sdk_devices is not None:
        print("\n手指 | SDK SN | SDK index | 图像节点 | 同SN的其他节点 | 核对")
        seen = set()
        for device in sdk_devices:
            serial = str(device.SN)
            seen.add(serial)
            path = f"/dev/video{device.index}"
            node = next((v for v in videos if v["path"] == path), None)
            peers = [v["path"] for v in videos
                     if v["serial"] == serial and v["path"] != path]
            if not node:
                status = "系统未发现此节点"
            elif not node["serial"]:
                status = "USB SN未提供，无法核对"
            elif node["serial"] != serial:
                status = "警告：USB SN不一致"
            else:
                status = "SN一致；" + node["type"]
            print(f"{owner_label(bindings, serial)} | {serial} | {device.index} | "
                  f"{path} | {', '.join(peers) or '-'} | {status}")
            print(f"  SDK name: {device.name}")
            for owner in bindings.get(serial, []):
                side, finger = owner.split(".")
                print(f"  话题前缀: /revo3_{side}/vitai/{finger}/")
        for serial in bindings.keys() - seen:
            print(f"[WARN] {owner_label(bindings, serial)} | {serial} | SDK未发现")
        if not sdk_devices:
            print("未发现 ViTai 模组。")

    print("\n系统视频节点（含非 ViTai 设备，用于核对）：")
    for video in videos:
        print(f"  {video['path']} | USB SN={video['serial'] or '未提供'} | "
              f"{video['name']} | {video['type']} | "
              f"{owner_label(bindings, video['serial'])}")
    if not videos:
        print("  未发现系统视频节点。")
    print("\n手指来自 YAML 安装绑定；同SN的图像/元数据节点不是两个模组。")
    print("不要按节点编号奇偶判断接口类型；/dev/video编号可能随插拔改变。")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
