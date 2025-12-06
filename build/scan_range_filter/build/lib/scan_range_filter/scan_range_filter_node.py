#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import math

class ScanRangeFilter(Node):
    def __init__(self):
        super().__init__('scan_range_filter')

        # Thresholds in meters
        self.lower_threshold = 0.05
        self.upper_threshold = 1.0

        # Subscribe to the original scan
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        # Publish filtered scan
        self.publisher = self.create_publisher(LaserScan, '/scan_in_range', 10)
        self.get_logger().info("Scan Range Filter node started")

    def scan_callback(self, msg: LaserScan):
        filtered_scan = LaserScan()
        filtered_scan.header = msg.header
        filtered_scan.angle_min = msg.angle_min
        filtered_scan.angle_max = msg.angle_max
        filtered_scan.angle_increment = msg.angle_increment
        filtered_scan.time_increment = msg.time_increment
        filtered_scan.scan_time = msg.scan_time
        filtered_scan.range_min = msg.range_min
        filtered_scan.range_max = msg.range_max

        # Filter the ranges
        filtered_scan.ranges = [
            r if self.lower_threshold <= r <= self.upper_threshold else float('inf')
            for r in msg.ranges
        ]

        self.publisher.publish(filtered_scan)

def main(args=None):
    rclpy.init(args=args)
    node = ScanRangeFilter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

