#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import MarkerArray
import smbus2
import math

class PWMFromClusters(Node):
    def __init__(self):
        super().__init__('pwm_from_clusters')

        # distance thresholds (meters)
        self.safe_distance = 0.20   # <= this -> stop
        self.max_distance = 0.40    # >= this -> full speed

        # smoothing factor for PWM stability (alpha)
        self.smoothing = 0.3

        # front sector: consider clusters whose angle is within +/- front_angle_deg
        self.front_angle_deg = 15.0

        # I2C setup (change bus/address if needed)
        self.bus = smbus2.SMBus(1)
        self.address = 0x08

        # last PWM for smoothing
        self.last_pwm = 0

        # subscribe to MarkerArray published on /scan_clusters
        self.sub = self.create_subscription(
            MarkerArray,
            '/scan_clusters',
            self.cluster_callback,
            10
        )

        self.get_logger().info('PWMFromClusters node started — listening to /scan_clusters')

    def cluster_callback(self, msg: MarkerArray):
        front_clusters = []

        for m in msg.markers:
            # First, obtain centroid (x,y)
            cx, cy = None, None

            # If points exist in the marker, compute centroid from points
            if m.points and len(m.points) > 0:
                sx = 0.0
                sy = 0.0
                count = 0
                for p in m.points:
                    # p.x, p.y are float64 per Marker spec
                    sx += p.x
                    sy += p.y
                    count += 1
                if count > 0:
                    cx = sx / count
                    cy = sy / count

            # Otherwise, fall back to pose.position
            if cx is None:
                cx = m.pose.position.x
                cy = m.pose.position.y

            # compute polar coordinates
            dist = math.hypot(cx, cy)            # sqrt(x^2 + y^2)
            angle = math.degrees(math.atan2(cy, cx))  # degrees: -180 .. +180

            # keep clusters within front sector
            if abs(angle) <= self.front_angle_deg:
                front_clusters.append((dist, angle, cx, cy, m.id))

        # choose the nearest front cluster (if any)
        if not front_clusters:
            # No cluster directly in front
            # Decision: treat as "no obstacle" => full speed
            # (alternatively, set pwm=0 to stop if you prefer conservative behavior)
            nearest_dist = float('inf')
            pwm = 255
        else:
            nearest = min(front_clusters, key=lambda x: x[0])
            nearest_dist = nearest[0]
            pwm = self.compute_pwm(nearest_dist)

        # smooth the pwm
        pwm = int(self.smoothing * pwm + (1.0 - self.smoothing) * self.last_pwm)
        self.last_pwm = pwm

        # send over I2C
        try:
            self.bus.write_byte(self.address, pwm)
            if nearest_dist == float('inf'):
                self.get_logger().info(f"PWM {pwm} | no front cluster (full speed)")
            else:
                self.get_logger().info(f"PWM {pwm} | nearest front cluster {nearest_dist:.3f} m")
        except Exception as e:
            self.get_logger().error(f"I2C Error: {e}")

    def compute_pwm(self, d: float) -> int:
        """Map distance (m) to 0-255 PWM."""
        if d <= self.safe_distance:
            return 0
        if d >= self.max_distance:
            return 255
        val = int(255.0 * (d - self.safe_distance) / (self.max_distance - self.safe_distance))
        return max(0, min(255, val))

def main(args=None):
    rclpy.init(args=args)
    node = PWMFromClusters()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

