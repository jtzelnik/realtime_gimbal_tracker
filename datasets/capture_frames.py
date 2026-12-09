#!/usr/bin/env python3
# capture_frames.py - save colour frames from the OAK (via perception_node) for YOLO fine-tuning.
# Run:  python3 capture_frames.py [output_folder]      (Ctrl+C to stop)

import os                                   # makedirs, path.join
import sys                                  # sys.argv: optional output folder from the command line
import time                                 # time.monotonic for the save rate, time.time for file names
import numpy as np                          # turn the raw message bytes into an image array
import cv2                                  # cv2.imwrite saves the JPEG
import rclpy                                # ROS 2 Python client library
from rclpy.node import Node                 # base class for our node
from rclpy.qos import qos_profile_sensor_data          # best-effort QoS, same as perception_node publishes with
from rclpy.executors import ExternalShutdownException  # raised by spin() on shutdown in Jazzy
from sensor_msgs.msg import Image           # the message type of /perception/image_rect

OUT_DIR = sys.argv[1] if len(sys.argv) > 1 else "/app/datasets/remote/raw"   # where the JPEGs go
PERIOD = 0.5                                # seconds between saved frames = 2 frames per second


class Capture(Node):
    def __init__(self):
        super().__init__("capture_frames")                  # node name as seen in `ros2 node list`
        os.makedirs(OUT_DIR, exist_ok=True)                 # create the folder; no error if it exists
        self.saved = 0                                      # frames saved in this run
        self.last = 0.0                                     # monotonic time of the last saved frame
        self.create_subscription(Image, "/perception/image_rect",
                                 self.on_image, qos_profile_sensor_data)   # call on_image per frame
        self.get_logger().info(f"Saving 1 frame every {PERIOD} s to {OUT_DIR}")

    def on_image(self, msg):
        now = time.monotonic()                              # clock that never jumps backwards
        if now - self.last < PERIOD:                        # too soon since the last save: skip
            return
        if msg.encoding != "bgr8":                          # colour camera frames are bgr8
            self.get_logger().warn(f"Expected bgr8, got {msg.encoding}", throttle_duration_sec=5.0)
            return
        self.last = now                                     # remember when we saved
        rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)  # one row per image row
        img = rows[:, : msg.width * 3].reshape(msg.height, msg.width, 3)            # drop row padding, split B,G,R
        name = f"remote_{int(time.time() * 1000)}.jpg"      # millisecond timestamp: unique, never overwrites
        cv2.imwrite(os.path.join(OUT_DIR, name), img, [cv2.IMWRITE_JPEG_QUALITY, 95])  # save at quality 95
        self.saved += 1                                     # count it
        if self.saved % 10 == 0:                            # progress line every 10 frames
            self.get_logger().info(f"{self.saved} frames saved")


def main():
    rclpy.init()                                            # start ROS 2 in this process
    node = Capture()                                        # build the node (subscribes immediately)
    try:
        rclpy.spin(node)                                    # run callbacks until Ctrl+C
    except (KeyboardInterrupt, ExternalShutdownException):  # Ctrl+C or external shutdown: normal exit
        pass
    finally:
        print(f"Done: {node.saved} frames saved in {OUT_DIR}")  # print, not the logger: ROS may be down
        node.destroy_node()                                 # release the subscription
        rclpy.try_shutdown()                                # shut ROS down if it is still up


if __name__ == "__main__":                                  # run main() only when executed as a script
    main()
