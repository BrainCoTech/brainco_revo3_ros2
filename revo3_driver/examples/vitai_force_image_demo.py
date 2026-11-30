#!/usr/bin/env python3

import sys
import time
from pathlib import Path

import cv2


# ----------------------------------------------------------
# 1. Add vendored ViTai SDK
# ----------------------------------------------------------

PROJECT_ROOT = Path(__file__).resolve().parent.parent

SITE_PACKAGES = (
    PROJECT_ROOT
    / "vendor"
    / "dist"
    / "py"
    / "site-packages"
)

sys.path.insert(0, str(SITE_PACKAGES))


# ----------------------------------------------------------
# 2. Import ViTai SDK
# ----------------------------------------------------------

from pyvitaisdk import (
    VTSensor,
    VTSDeviceFinder,
    VTSDataType,
    VTSError,
)


# ----------------------------------------------------------
# 3. Force model
#
# 修改成你实际模型路径
# ----------------------------------------------------------

FORCE_MODEL_PATH = (
    PROJECT_ROOT
    / "vendor"
    / "models"
    / "force_model.onnx"
)


def main():

    sensor = None

    try:
        # --------------------------------------------------
        # Find device
        # --------------------------------------------------

        print("[ViTai] Searching devices...")

        finder = VTSDeviceFinder()

        sns = finder.get_sns()

        if len(sns) == 0:
            print("[ViTai] No device found.")
            return

        print(f"[ViTai] Found {len(sns)} device(s):")

        for sn in sns:
            print(f"  {sn}")

        # Use first device
        sn = sns[0]

        print()
        print(f"[ViTai] Using device:")
        print(f"  SN = {sn}")


        # --------------------------------------------------
        # Get device config
        # --------------------------------------------------

        config = finder.get_device_by_sn(sn)

        print("[ViTai] Device config:")
        print(f"  {config}")


        # --------------------------------------------------
        # Check force model
        # --------------------------------------------------

        if not FORCE_MODEL_PATH.exists():
            print()
            print("[ViTai] Force model not found:")
            print(f"  {FORCE_MODEL_PATH}")
            print()
            print("Please change FORCE_MODEL_PATH to the real model path.")
            return


        # --------------------------------------------------
        # Create sensor
        # --------------------------------------------------

        print()
        print("[ViTai] Creating sensor...")

        sensor = VTSensor(
            config=config,

            # Official example uses marker_size=20
            marker_size=20,

            # ONNX / RKNN / TensorRT force model
            force_model_path=str(FORCE_MODEL_PATH),
        )


        # --------------------------------------------------
        # Calibrate
        # --------------------------------------------------

        print("[ViTai] Calibrating sensor...")

        sensor.calibrate()

        print("[ViTai] Calibration complete.")
        print()
        print("Press 'q' to quit.")
        print("Press 'c' to recalibrate.")
        print()


        # --------------------------------------------------
        # Read loop
        # --------------------------------------------------

        frame_count = 0
        t0 = time.monotonic()

        while True:

            try:
                data = sensor.collect_sensor_data(
                    VTSDataType.WARPED_IMG,
                    VTSDataType.FORCE6D_VECTOR,
                )

            except VTSError as e:
                print()
                print("[ViTai] Failed to collect sensor data:")
                print(f"  error      = {e}")
                print(f"  suggestion = {e.suggestion}")
                break


            # ----------------------------------------------
            # Image
            # ----------------------------------------------

            image = data[VTSDataType.WARPED_IMG]


            # ----------------------------------------------
            # 6D Force
            #
            # [Fx, Fy, Fz, Mx, My, Mz]
            # ----------------------------------------------

            force6d = data[VTSDataType.FORCE6D_VECTOR]

            fx = float(force6d[0])
            fy = float(force6d[1])
            fz = float(force6d[2])

            mx = float(force6d[3])
            my = float(force6d[4])
            mz = float(force6d[5])


            # ----------------------------------------------
            # Print force
            # ----------------------------------------------

            frame_count += 1

            if frame_count % 10 == 0:

                now = time.monotonic()

                fps = frame_count / (now - t0)

                print(
                    f"Fx={fx:+8.3f} N  "
                    f"Fy={fy:+8.3f} N  "
                    f"Fz={fz:+8.3f} N  |  "
                    f"Mx={mx:+8.4f} Nm  "
                    f"My={my:+8.4f} Nm  "
                    f"Mz={mz:+8.4f} Nm  |  "
                    f"FPS={fps:.1f}"
                )


            # ----------------------------------------------
            # Show image
            # ----------------------------------------------

            cv2.imshow(
                "ViTai Warped Image",
                image
            )


            # ----------------------------------------------
            # Keyboard
            # ----------------------------------------------

            key = cv2.waitKey(1) & 0xFF

            if key == ord("q"):
                print("[ViTai] Quit.")
                break

            elif key == ord("c"):
                print("[ViTai] Recalibrating...")
                sensor.calibrate()
                print("[ViTai] Calibration complete.")


    except VTSError as e:

        print()
        print("[ViTai] SDK error:")
        print(f"  error      = {e}")

        if hasattr(e, "suggestion"):
            print(f"  suggestion = {e.suggestion}")


    except KeyboardInterrupt:

        print()
        print("[ViTai] Ctrl+C")


    except Exception as e:

        print()
        print("[ViTai] Unexpected error:")
        print(f"  {type(e).__name__}: {e}")


    finally:

        # --------------------------------------------------
        # Release resources
        # --------------------------------------------------

        if sensor is not None:

            print("[ViTai] Releasing sensor...")

            try:
                sensor.release()
            except Exception:
                pass

        cv2.destroyAllWindows()

        print("[ViTai] Done.")


if __name__ == "__main__":
    main()