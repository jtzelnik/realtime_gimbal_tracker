import depthai as dai
import numpy as np

np.set_printoptions(precision=9, suppress=True)

with dai.Device() as device:
    calib = device.readCalibration()

    rgb = dai.CameraBoardSocket.CAM_A
    left = dai.CameraBoardSocket.CAM_B
    right = dai.CameraBoardSocket.CAM_C

    calib.eepromToJsonFile("/app/oak_calibration.json")

    for name, camera in [("LEFT", left), ("RIGHT", right)]:

        T = np.array(
            calib.getCameraExtrinsics(camera, rgb, False)
        )

        T[:3, 3] /= 100.0

        print(f"\n{name} to RGB transform (meters):")
        print(T)

        K = np.array(
            calib.getCameraIntrinsics(camera, 1280, 800)
        )

        print(f"\n{name} camera intrinsics:")
        print(K)

    print("\nLeft rectification rotation:")
    print(np.array(calib.getStereoLeftRectificationRotation()))

    print("\nRight rectification rotation:")
    print(np.array(calib.getStereoRightRectificationRotation()))