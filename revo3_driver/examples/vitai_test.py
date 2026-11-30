#!/usr/bin/env python3

import sys
from pathlib import Path
from pyvitaisdk import VTSDeviceFinder


# ----------------------------------------------------------
# 1. Add vendored ViTai SDK to Python search path
# ----------------------------------------------------------

# PROJECT_ROOT = Path(__file__).resolve().parent.parent

# VITAI_SITE_PACKAGES = (
#     PROJECT_ROOT
#     / "vendor"
#     / "dist"
#     / "py"
#     / "site-packages"
# )

# sys.path.insert(0, str(VITAI_SITE_PACKAGES))


# # ----------------------------------------------------------
# # 2. Import ViTai SDK
# # ----------------------------------------------------------

# try:
#     import pyvitaisdk

# except ImportError as e:
#     print("[ViTai Demo] Failed to import pyvitaisdk")
#     print(e)
#     sys.exit(1)


# print("[ViTai Demo] pyvitaisdk imported successfully")
# print("[ViTai Demo] module:", pyvitaisdk)


# # ----------------------------------------------------------
# # 3. Print SDK public API
# #
# # First smoke test:
# # verify exactly what SDK 1.0.16 exposes.
# # ----------------------------------------------------------

# print()
# print("========== pyvitaisdk API ==========")

# for name in dir(pyvitaisdk):
#     if not name.startswith("_"):
#         print(name)

# print("====================================")

if __name__ == "__main__":

    finder = VTSDeviceFinder()
    # 获取所有的序列号
    print('finder.get_sns()', finder.get_sns())

    # 打印目前链接的所有传感器信息
    print('finder.get_devices()', finder.get_devices())
    
    # 打印目前链接的传感器数量
    print('finder.count()', finder.count())

    # 打印目前链接的传感器index
    print('finder.indexes()', finder.indexes())  # Linux 下，每个 index 对应 /dev/video<index> 的设备编号。

    # 打印指定序列号的传感器信息
    print('finder.get_device_by_sn', finder.get_device_by_sn(finder.get_sns()[0]))
