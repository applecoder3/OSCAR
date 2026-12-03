import math
import rclpy

from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan


class VirtualEnvironment(Node):
    def __init__(self):
        super().__init__("oscar_virtual_environment")

        mapQos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE
        )

        self.mapPublisher = self.create_publisher(
            OccupancyGrid, "/map", mapQos
        )

        self.scanPublisher = self.create_publisher(
            LaserScan, "/scan", 10
        )

        self.mapTimer = self.create_timer(1.0, self.publishMap)
        self.scanTimer = self.create_timer(0.1, self.publishScan)

        self.publishMap()
        self.get_logger().info("Virtual map and LiDAR started")

    def publishMap(self):
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"

        msg.info.resolution = 0.05
        msg.info.width = 200
        msg.info.height = 200
        msg.info.origin.position.x = -5.0
        msg.info.origin.position.y = -5.0
        msg.info.origin.orientation.w = 1.0

        #All cells are known and free
        msg.data = [0] * (200 * 200)

        self.mapPublisher.publish(msg)

    def publishScan(self):
        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_laser"

        msg.angle_min = -math.pi
        msg.angle_increment = 2.0 * math.pi / 360.0
        msg.angle_max = msg.angle_min + 359 * msg.angle_increment

        msg.range_min = 0.1
        msg.range_max = 6.0
        msg.scan_time = 0.1
        msg.time_increment = 0.0

        #No detected obstacles in the virtual environment
        msg.ranges = [float("inf")] * 360

        self.scanPublisher.publish(msg)


def main():
    rclpy.init()
    node = VirtualEnvironment()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
