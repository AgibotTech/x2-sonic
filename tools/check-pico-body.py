"""Read Pico body-stream status from the local XRoboToolkit PC Service."""

import time

import numpy as np
import xrobotoolkit_sdk as sdk


def main():
    sdk.init()
    try:
        for _ in range(5):
            time.sleep(1)
            available = bool(sdk.is_body_data_available())
            pose = np.asarray(sdk.get_body_joints_pose()) if available else None
            shape = None if pose is None else pose.shape
            valid = shape == (24, 7) and bool(np.isfinite(pose).all())
            stamp = sdk.get_time_stamp_ns()
            print(f"body_available={available} shape={shape} body_valid={valid} stamp={stamp}", flush=True)
    finally:
        sdk.close()


if __name__ == "__main__":
    main()
