#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray
import geometry_msgs.msg
import math
import numpy as np
from sklearn.cluster import DBSCAN


class ScanRangeAngleCluster(Node):
    def __init__(self):
        super().__init__('scan_range_angle_cluster')

        # Distance thresholds (meters)
        self.lower_threshold = 0.05
        self.upper_threshold = 1.30

        # Angular thresholds (radians)
        self.lower_angle = -math.radians(60)  # -60°
        self.upper_angle = math.radians(60)   # +60°

        # Subscribe to original scan
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )

        # Publisher: filtered scan
        self.publisher = self.create_publisher(LaserScan, '/scan_filtered', 10)

        # Publisher: clusters for RViz
        self.cluster_pub = self.create_publisher(MarkerArray, '/scan_clusters', 10)

        self.get_logger().info("Scan Range + Angle Filter + Cluster node started")

    def scan_callback(self, msg: LaserScan):
        # --- Filtering step (same as before) ---
        filtered_scan = LaserScan()
        filtered_scan.header = msg.header
        filtered_scan.angle_min = msg.angle_min
        filtered_scan.angle_max = msg.angle_max
        filtered_scan.angle_increment = msg.angle_increment
        filtered_scan.time_increment = msg.time_increment
        filtered_scan.scan_time = msg.scan_time
        filtered_scan.range_min = msg.range_min
        filtered_scan.range_max = msg.range_max

        filtered_ranges = []
        valid_points = []

        angle = msg.angle_min
        for r in msg.ranges:
            if (self.lower_threshold <= r <= self.upper_threshold) and \
               (self.lower_angle <= angle <= self.upper_angle):
                filtered_ranges.append(r)
                # Convert to Cartesian coordinates
                x = r * math.cos(angle)
                y = r * math.sin(angle)
                valid_points.append([x, y])
            else:
                filtered_ranges.append(float('inf'))
            angle += msg.angle_increment

        filtered_scan.ranges = filtered_ranges
        self.publisher.publish(filtered_scan)

        # --- Clustering step ---
        if not valid_points:
            return

        points = np.array(valid_points)

        # DBSCAN clustering
        clustering = DBSCAN(eps=0.2, min_samples=3).fit(points)
        labels = clustering.labels_

        # Create MarkerArray for visualization
        marker_array = MarkerArray()
        unique_labels = set(labels)
        marker_id = 0

        for cluster_id in unique_labels:
            if cluster_id == -1:
                continue  # skip noise

            cluster_points = points[labels == cluster_id]

            marker = Marker()
            marker.header.frame_id = msg.header.frame_id
            marker.header.stamp = msg.header.stamp
            marker.ns = "clusters"
            marker.id = marker_id
            marker.type = Marker.SPHERE_LIST
            marker.action = Marker.ADD
            marker.scale.x = 0.05
            marker.scale.y = 0.05
            marker.scale.z = 0.05

            # Random color per cluster
            rng = np.random.default_rng(seed=cluster_id)
            marker.color.a = 1.0
            marker.color.r = float(rng.random())
            marker.color.g = float(rng.random())
            marker.color.b = float(rng.random())

            for (x, y) in cluster_points:
                pt = geometry_msgs.msg.Point()
                pt.x, pt.y, pt.z = float(x), float(y), 0.0
                marker.points.append(pt)

            marker_array.markers.append(marker)
            marker_id += 1

        self.cluster_pub.publish(marker_array)


def main(args=None):
    rclpy.init(args=args)
    node = ScanRangeAngleCluster()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()

