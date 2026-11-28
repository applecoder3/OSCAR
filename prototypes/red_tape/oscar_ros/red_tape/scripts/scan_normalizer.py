import math
import rclpy

from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import LaserScan


class ScanNormalizer(Node):

    def __init__(self):
        super().__init__("oscar_scan_normalizer")

        self.count = 504
        self.angleMin = None
        self.angleIncrement = None
        self.processed = 0

        self.publisher = self.create_publisher(
            LaserScan,
            "/scan_normalized",
            qos_profile_sensor_data
        )

        self.subscription = self.create_subscription(
            LaserScan,
            "/scan",
            self.normalize,
            qos_profile_sensor_data
        )

    def normalize(self, msg):

        count = len(msg.ranges)

        if count < 2:
            return

        if not math.isfinite(msg.angle_increment):
            return

        if msg.angle_increment <= 0:
            return

        if not math.isfinite(msg.angle_min):
            return

        if self.angleMin is None:
            self.angleMin = float(msg.angle_min)

            span = msg.angle_increment * (count - 1)

            self.angleIncrement = span / (self.count - 1)

        result = LaserScan()

        result.header = msg.header

        result.angle_min = self.angleMin
        result.angle_increment = self.angleIncrement

        result.angle_max = (
            self.angleMin +
            self.angleIncrement * (self.count - 1)
        )

        result.scan_time = msg.scan_time

        result.time_increment = (
            msg.time_increment *
            self.angleIncrement / msg.angle_increment
        )

        result.range_min = msg.range_min
        result.range_max = msg.range_max

        ranges = []

        for i in range(self.count):

            angle = (
                self.angleMin +
                i * self.angleIncrement
            )

            index = round(
                (angle - msg.angle_min) /
                msg.angle_increment
            )

            if 0 <= index < count:
                ranges.append(float(msg.ranges[index]))
            else:
                ranges.append(float("nan"))

        result.ranges = ranges

        self.publisher.publish(result)

        self.processed += 1

        if self.processed % 100 == 0:
            self.get_logger().info(
                f"Normalized {self.processed} scans; "
                f"latest input={count}, "
                f"output={len(result.ranges)}"
            )


def main():

    rclpy.init()
    node = ScanNormalizer()

    try:
        rclpy.spin(node)

    except (KeyboardInterrupt, ExternalShutdownException):
        pass

    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
