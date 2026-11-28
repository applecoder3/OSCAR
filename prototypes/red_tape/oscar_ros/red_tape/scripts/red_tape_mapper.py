#!/usr/bin/env python3

import math
import time
import os
from pathlib import Path

import cv2
import numpy as np
import rclpy

from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import (
    QoSProfile,
    DurabilityPolicy,
    qos_profile_sensor_data
)

from sensor_msgs.msg import Image, LaserScan, CameraInfo
from nav_msgs.msg import OccupancyGrid, Odometry
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import PointStamped
from tf2_ros import Buffer, TransformListener
from cv_bridge import CvBridge

from red_tape_detector import detectRedTape, annotateFrame
from map_export import exportMap


class RedTapeMapper(Node):

    def __init__(self):
        super().__init__("red_tape_mapper")

        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("camera_info_topic", "/camera/camera_info")
        self.declare_parameter("max_range", 2.0)
        self.declare_parameter("duplicate_radius", 0.20)

        self.directory = Path(
            os.environ.get("OSCAR_RESULTS", "results/latest")
        )

        self.directory.mkdir(parents=True, exist_ok=True)
        (self.directory / "detections").mkdir(exist_ok=True)

        self.bridge = CvBridge()
        self.tfBuffer = Buffer()
        self.tfListener = TransformListener(self.tfBuffer, self)

        self.scan = None
        self.grid = None
        self.odom = None
        self.cameraInfo = None
        self.frame = None

        self.scanTime = 0.0
        self.frameTime = 0.0
        self.odomTime = 0.0

        self.locations = []
        self.frameNumber = 0

        self.visualCount = 0
        self.lastEvidence = 0.0
        self.lastDiagnostic = 0.0
        self.stationarySince = None

        (self.directory / "visual_detections").mkdir(
            exist_ok=True
        )


        mapQos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.create_subscription(
            OccupancyGrid, "/map",
            self.mapCallback, mapQos
        )

        self.create_subscription(
            LaserScan, "/scan",
            self.scanCallback, qos_profile_sensor_data
        )

        self.create_subscription(
            Odometry, "/odom",
            self.odomCallback, 10
        )

        self.create_subscription(
            CameraInfo,
            self.get_parameter("camera_info_topic").value,
            self.infoCallback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            Image,
            self.get_parameter("image_topic").value,
            self.imageCallback,
            qos_profile_sensor_data
        )

        self.markerPub = self.create_publisher(
            MarkerArray, "/red_tape/markers", mapQos
        )

        self.create_timer(0.5, self.process)
        self.create_timer(5.0, self.save)

        self.get_logger().info("Red tape mapper started")

    def mapCallback(self, msg):
        self.grid = msg

    def scanCallback(self, msg):
        self.scan = msg
        self.scanTime = time.monotonic()

    def odomCallback(self, msg):
        now = time.monotonic()
        previousTime = self.odomTime

        self.odom = msg
        self.odomTime = now

        twist = msg.twist.twist

        moving = (
            abs(twist.linear.x) > 0.005
            or abs(twist.linear.y) > 0.005
            or abs(twist.angular.z) > 0.02
        )

        if moving or now - previousTime > 0.25:
            self.stationarySince = None

        elif self.stationarySince is None:
            self.stationarySince = now

    def infoCallback(self, msg):
        self.cameraInfo = msg

    def imageCallback(self, msg):
        self.frame = msg
        self.frameTime = time.monotonic()

    def transformPoint(self, transform, point):
        q = transform.transform.rotation
        t = transform.transform.translation

        v = np.array(point, dtype=float)
        u = np.array([q.x, q.y, q.z])

        rotated = v + 2 * np.cross(
            u, np.cross(u, v) + q.w * v
        )

        return rotated + np.array([t.x, t.y, t.z])

    def record(self, x, y):

        radius = self.get_parameter("duplicate_radius").value

        for item in self.locations:

            distance = math.hypot(
                x - item["x"],
                y - item["y"]
            )

            if distance < radius:
                n = item["observations"]

                item["x"] = (item["x"] * n + x) / (n + 1)
                item["y"] = (item["y"] * n + y) / (n + 1)
                item["observations"] += 1

                return False

        self.locations.append({
            "x": float(x),
            "y": float(y),
            "observations": 1
        })

        self.get_logger().info(
            f"RED TAPE: x={x:.3f}, y={y:.3f}"
        )

        return True

    def diagnostic(self, message):
        now = time.monotonic()

        if now - self.lastDiagnostic >= 2.0:
            self.get_logger().info(message)
            self.lastDiagnostic = now

    def process(self):

        if any(item is None for item in [
            self.scan, self.grid, self.odom,
            self.cameraInfo, self.frame
        ]):
            return

        now = time.monotonic()

        if max(
            now - self.scanTime,
            now - self.frameTime,
            now - self.odomTime
        ) > 0.75:
            return

        if self.stationarySince is None:
            return

        if now - self.stationarySince < 1.5:
            return

        if self.frameTime < self.stationarySince + 1.5:
            return

        imageMsg = self.frame
        self.frame = None

        image = self.bridge.imgmsg_to_cv2(
            imageMsg, desired_encoding="bgr8"
        )

        #Reject blurry frames before inference
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        sharpness = cv2.Laplacian(gray, cv2.CV_64F).var()

        if sharpness < 30.0:
            self.diagnostic(
                f"Blurry frame rejected: {sharpness:.1f}"
            )
            return

        detections, mask = detectRedTape(image)

        if not detections:
            self.diagnostic("Camera active: no red target")
            return

        self.diagnostic(
            f"Visual detection: {len(detections)} red targets"
        )

        if now - self.lastEvidence >= 2.0:
            self.visualCount += 1
            self.lastEvidence = now

            cv2.imwrite(
                str(
                    self.directory / "visual_detections"
                    / f"visual_{self.visualCount:04d}.jpg"
                ),
                annotateFrame(image, detections)
            )

        #Localize only while sufficiently stationary
        twist = self.odom.twist.twist

        if (
            abs(twist.linear.x) > 0.025
            or abs(twist.angular.z) > 0.05
        ):
            self.diagnostic(
                "Red target detected; waiting for stationary pose"
            )
            return

        info = self.cameraInfo

        if not info.k[0] or not info.k[4]:
            return

        if (
            info.width != image.shape[1]
            or info.height != image.shape[0]
        ):
            return

        try:
            cameraTransform = self.tfBuffer.lookup_transform(
                self.scan.header.frame_id,
                info.header.frame_id,
                Time.from_msg(imageMsg.header.stamp)
            )

            mapTransform = self.tfBuffer.lookup_transform(
                "map",
                self.scan.header.frame_id,
                Time.from_msg(self.scan.header.stamp)
            )

        except Exception as exc:
            self.diagnostic(f"Localization TF unavailable: {exc}")
            return

        scan = self.scan

        angles = (
            scan.angle_min
            + np.arange(len(scan.ranges))
            * scan.angle_increment
        )

        ranges = np.asarray(scan.ranges, dtype=float)

        valid = (
            np.isfinite(ranges)
            & (ranges >= scan.range_min)
            & (ranges <= scan.range_max)
            & (ranges <= self.get_parameter("max_range").value)
        )

        if not np.any(valid):
            return

        angles = angles[valid]
        ranges = ranges[valid]

        points = np.column_stack((
            ranges * np.cos(angles),
            ranges * np.sin(angles),
            np.zeros(len(ranges))
        ))

        origin = self.transformPoint(
            cameraTransform, [0, 0, 0]
        )

        newDetection = False

        for detection in detections:

            pixel = np.array([[
                [detection["centerX"], detection["centerY"]]
            ]], dtype=np.float64)

            normalized = cv2.undistortPoints(
                pixel,
                np.asarray(info.k).reshape(3, 3),
                np.asarray(info.d)
            )[0, 0]

            endpoint = self.transformPoint(
                cameraTransform,
                [normalized[0], normalized[1], 1.0]
            )

            direction = endpoint - origin
            direction = direction[:2]

            norm = np.linalg.norm(direction)

            if norm < 0.001:
                continue

            direction /= norm

            vectors = points[:, :2] - origin[:2]

            forward = vectors @ direction

            lateral = np.abs(
                vectors[:, 0] * direction[1]
                - vectors[:, 1] * direction[0]
            )

            matches = (
                (forward > 0.15)
                & (lateral < 0.04 + 0.035 * forward)
            )

            if not np.any(matches):
                self.diagnostic(
                    "Visual detection has no matching LiDAR surface"
                )
                continue

            candidates = points[matches]

            index = np.argmin(forward[matches])

            surfacePoint = candidates[index]

            world = self.transformPoint(
                mapTransform, surfacePoint
            )

            if self.record(world[0], world[1]):
                newDetection = True

        if newDetection:

            self.frameNumber += 1

            output = annotateFrame(image, detections)

            cv2.imwrite(
                str(
                    self.directory / "detections"
                    / f"tape_{self.frameNumber:04d}.jpg"
                ),
                output
            )

            self.publishMarkers()
            self.save()

    def publishMarkers(self):

        markers = MarkerArray()

        for index, item in enumerate(self.locations):

            marker = Marker()

            marker.header.frame_id = "map"
            marker.header.stamp = self.get_clock().now().to_msg()

            marker.ns = "red_tape"
            marker.id = index

            marker.type = Marker.SPHERE
            marker.action = Marker.ADD

            marker.pose.position.x = item["x"]
            marker.pose.position.y = item["y"]
            marker.pose.position.z = 0.10
            marker.pose.orientation.w = 1.0

            marker.scale.x = 0.15
            marker.scale.y = 0.15
            marker.scale.z = 0.15

            marker.color.r = 1.0
            marker.color.a = 1.0

            markers.markers.append(marker)

        self.markerPub.publish(markers)

    def save(self):

        if self.grid is not None:
            exportMap(
                self.grid,
                self.locations,
                self.directory
            )


def main():

    rclpy.init()
    node = RedTapeMapper()

    try:
        rclpy.spin(node)

    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass

    finally:
        node.save()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
