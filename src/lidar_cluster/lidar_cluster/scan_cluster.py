#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import numpy as np


class ClusterNode(Node):
    def __init__(self):
        super().__init__("cluster_node")

        self.sub = self.create_subscription(
            LaserScan,
            "/scan",
            self.callback,
            10
        )

        self.get_logger().info("Cluster node started")

    def callback(self, msg):

        ranges = np.array(msg.ranges)
        finite = np.isfinite(ranges)
        points = ranges[finite]

        if len(points) == 0:
            return

        min_d = np.min(points)
        self.get_logger().info(f"Closest Object: {min_d:.3f} m")


def main(args=None):
    rclpy.init(args=args)
    node = ClusterNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

