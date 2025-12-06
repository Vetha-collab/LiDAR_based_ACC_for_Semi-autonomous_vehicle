{"id":"58011","variant":"standard"}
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

        # Distance limits
        self.lower_threshold = 0.15     # Ignore garbage below 15 cm
        self.upper_threshold = 1.30     # Use valid obstacle range

        # Front arc limits
        self.lower_angle = -math.radians(60)  # -60°
        self.upper_angle =  math.radians(60)  # +60°

        # Sub + Pub
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan',
            self.scan_callback,
            10
        )
        self.publisher = self.create_publisher(LaserScan, '/scan_filtered', 10)
        self.cluster_pub = self.create_publisher(MarkerArray, '/scan_clusters', 10)

        self.get_logger().info("Front Filter + Clustering Node Started")

    def scan_callback(self, msg: LaserScan):
        filtered = LaserScan()
        filtered.header = msg.header
        filtered.angle_min = msg.angle_min
        filtered.angle_max = msg.angle_max
        filtered.angle_increment = msg.angle_increment
        filtered.range_min = msg.range_min
        filtered.range_max = msg.range_max

        # Filter logic
        angle = msg.angle_min
        filtered_ranges = []
        valid_points = []

        for r in msg.ranges:
            if (self.lower_threshold <= r <= self.upper_threshold) and \
               (self.lower_angle <= angle <= self.upper_angle):
                filtered_ranges.append(r)
                x = r * math.cos(angle)
                y = r * math.sin(angle)
                valid_points.append([x, y])
            else:
                filtered_ranges.append(float('inf'))
            angle += msg.angle_increment

        filtered.ranges = filtered_ranges
        self.publisher.publish(filtered)

        # No points → no clusters
        if not valid_points:
            return

        points = np.array(valid_points)
        clustering = DBSCAN(eps=0.18, min_samples=3).fit(points)
        labels = clustering.labels_

        marker_array = MarkerArray()
        unique = set(labels)
        marker_id = 0

        for cid in unique:
            if cid == -1:
                continue

            cluster_points = points[labels == cid]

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
            marker.color.a = 1.0

            rng = np.random.default_rng(seed=cid)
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

