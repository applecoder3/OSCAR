#!/usr/bin/env python3

import sys
import math
import os

import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge


class CameraPublisher(Node):

    def __init__(self):
        super().__init__("oscar_camera")

        self.bridge = CvBridge()

        self.imagePub = self.create_publisher(
            Image,
            "/camera/image_raw",
            qos_profile_sensor_data
        )

        self.infoPub = self.create_publisher(
            CameraInfo,
            "/camera/camera_info",
            qos_profile_sensor_data
        )

        self.hfov = float(
            os.environ.get("CAMERA_HFOV", "66")
        )

        self.get_logger().info(
            f"Camera publisher ready; HFOV={self.hfov}"
        )

    def publishFrame(self, frame):

        height, width = frame.shape[:2]

        focal = width / (
            2 * math.tan(math.radians(self.hfov / 2))
        )

        cx = (width - 1) / 2.0
        cy = (height - 1) / 2.0

        stamp = self.get_clock().now().to_msg()

        image = self.bridge.cv2_to_imgmsg(
            frame, encoding="bgr8"
        )

        image.header.stamp = stamp
        image.header.frame_id = "camera_optical_frame"

        info = CameraInfo()

        info.header = image.header
        info.width = width
        info.height = height

        info.distortion_model = "plumb_bob"
        info.d = [0.0] * 5

        info.k = [
            focal, 0.0, cx,
            0.0, focal, cy,
            0.0, 0.0, 1.0
        ]

        info.r = [
            1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0
        ]

        info.p = [
            focal, 0.0, cx, 0.0,
            0.0, focal, cy, 0.0,
            0.0, 0.0, 1.0, 0.0
        ]

        self.infoPub.publish(info)
        self.imagePub.publish(image)


def main():

    rclpy.init()
    node = CameraPublisher()

    buffer = bytearray()

    try:

        while rclpy.ok():

            chunk = os.read(0, 65536)

            if not chunk:
                break

            buffer.extend(chunk)

            while True:

                start = buffer.find(b"\xff\xd8")

                if start < 0:
                    buffer = buffer[-1:]
                    break

                end = buffer.find(
                    b"\xff\xd9", start + 2
                )

                if end < 0:
                    buffer = buffer[start:]
                    break

                jpeg = bytes(buffer[start:end + 2])

                del buffer[:end + 2]

                frame = cv2.imdecode(
                    np.frombuffer(jpeg, dtype=np.uint8),
                    cv2.IMREAD_COLOR
                )

                if frame is not None:
                    node.publishFrame(frame)

            if len(buffer) > 4000000:
                buffer.clear()

            rclpy.spin_once(node, timeout_sec=0.0)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
