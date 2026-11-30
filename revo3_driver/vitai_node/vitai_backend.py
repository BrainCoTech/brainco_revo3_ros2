"""ViTai-specific SDK boundary; ROS publishers do not depend on SDK enums."""

import importlib
from pathlib import Path
import sys


def _load_sdk():
    # Support both source scripts and a relocatable colcon install. Append so
    # vendored NumPy/OpenCV do not override the ROS Python environment.
    script_dir = Path(__file__).resolve().parent
    for site_dir in (
        script_dir / "vendor" / "site-packages",
        script_dir.parent / "vendor" / "dist" / "py" / "site-packages",
    ):
        if site_dir.is_dir() and str(site_dir) not in sys.path:
            sys.path.append(str(site_dir))
    try:
        return importlib.import_module("pyvitaisdk")
    except ModuleNotFoundError as error:
        if error.name != "pyvitaisdk":
            raise  # Preserve errors for missing dependencies inside the SDK.
        raise ModuleNotFoundError(
            "pyvitaisdk is unavailable. From the ROS workspace, run "
            "bash src/brainco_drivers/revo3_driver/scripts/download_vitai_sdk.sh, "
            "then colcon build --packages-select revo3_driver and "
            "source install/setup.bash.", name="pyvitaisdk"
        ) from error


def _resolve_model_path(model):
    """Resolve YAML model paths against package resources, independent of cwd."""
    path = Path(model).expanduser()
    if not path.is_absolute():
        # ROS installs resources under share/revo3_driver. Resolve through the
        # ament index so overlays and relocated workspaces select their own model.
        from ament_index_python.packages import get_package_share_directory
        path = Path(get_package_share_directory("revo3_driver")) / path
    path = path.resolve()
    if not path.is_file():
        # Fail before opening the SDK sensor and show the actual resolved path.
        raise FileNotFoundError(
            f"ViTai force model not found: {path} (configured: {model!r}). "
            "Check force_model_path; after adding package models, rebuild "
            "revo3_driver to install them."
        )
    return str(path)


def _discover_linux_devices(config_type, video_root=Path("/sys/class/video4linux")):
    """Read USB identity without opening/probing an in-use V4L2 capture stream."""
    devices = {}
    for video in sorted(video_root.glob("video*")):
        if not video.name[5:].isdigit():
            continue
        try:
            # UVC exports an image endpoint (index 0) and often a metadata
            # endpoint (index 1). Only the image endpoint can be a sensor owner.
            if (video / "index").read_text().strip() != "0":
                continue
            for usb in video.resolve().parents:
                if (usb / "idVendor").is_file():
                    name = (usb / "product").read_text().strip()
                    if "vitai" not in name.lower():
                        break
                    serial = (usb / "serial").read_text().strip()
                    if not serial:
                        break
                    if serial in devices:
                        raise ValueError(f"Duplicate ViTai USB serial number: {serial}")
                    devices[serial] = config_type(
                        name=name, SN=serial, index=int(video.name[5:]))
                    break
        except FileNotFoundError:
            # A device may disappear between reading its sysfs attributes.
            # Never retain cached devices: a real unplug must stop its worker.
            continue
    return devices


class ViTaiBackend:
    def __init__(self):
        # Lazy import: motor-only deployments do not need ViTai or its models.
        sdk = _load_sdk()
        self._finder_type = sdk.VTSDeviceFinder
        self._config_type = sdk.VTSDeviceConfig
        self._sensor_type = sdk.VTSensor
        self._types = sdk.VTSDataType

    def discover(self):
        if sys.platform.startswith("linux"):
            # Repeated SDK camera probing can omit busy cameras. sysfs remains
            # readable during capture and tracks hotplug without touching I/O.
            return _discover_linux_devices(self._config_type)
        finder = self._finder_type()
        return {str(sn): finder.get_device_by_sn(sn) for sn in finder.get_sns()}

    def open(self, config, products, model):
        enums = {name: getattr(self._types, name) for name in products}
        options = {"config": config}
        # 显式模型优先；未配置时交给 SDK 的默认模型解析机制。
        # 模型加载/推理错误向上传递，不能伪造六维力数据。
        if "FORCE6D_VECTOR" in products and model:
            options["force_model_path"] = _resolve_model_path(model)
        return ViTaiSession(self._sensor_type(**options), enums)


class ViTaiSession:
    def __init__(self, sensor, enums):
        self._sensor = sensor
        self._enums = enums

    def calibrate(self):
        self._sensor.calibrate()

    def collect(self, products=None):
        # 每轮请求 worker 选定的全部产品；ROS 发布限频由 worker 独立处理。
        names = self._enums if products is None else products
        enums = {name: self._enums[name] for name in names}
        data = self._sensor.collect_sensor_data(*enums.values())
        return {name: data.get(value) for name, value in enums.items()}

    def close(self):
        self._sensor.release()
