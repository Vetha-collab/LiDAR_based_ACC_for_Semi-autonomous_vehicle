#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import math

class ACCNode(Node):
    def __init__(self):
        super().__init__('acc_node')

        # Parameters
        self.safe_time_headway = 1.5   # seconds
        self.base_distance = 0.5       # meters (minimum stopping distance)
        self.max_speed = 0.5           # m/s
        self.min_speed = 0.0           # m/s
        self.current_speed = 0.2       # start at low cruising speed

        # Subscribers
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)

        # Publishers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Timer for control loop
        self.timer = self.create_timer(0.1, self.control_loop)

        self.closest_distance = float('inf')

    def scan_callback(self, msg: LaserScan):
        """Process Lidar scan and find closest obstacle in ±30° front sector."""
        angle_min = msg.angle_min
        angle_increment = msg.angle_increment
        ranges = msg.ranges

        # Convert ±30° to radians
        sector_angle = math.radians(30)

        # Index range for ±30°
        center_index = int((0.0 - angle_min) / angle_increment)
        sector_size = int(sector_angle / angle_increment)

        start_index = max(0, center_index - sector_size)
        end_index = min(len(ranges) - 1, center_index + sector_size)

        # Filter valid distances
        front_distances = [
            r for r in ranges[start_index:end_index]
            if not math.isinf(r) and not math.isnan(r)
        ]

        if front_distances:
            self.closest_distance = min(front_distances)
        else:
            self.closest_distance = float('inf')

    def control_loop(self):
        """Compute safe speed based on closest obstacle."""
        # Safe distance rule
        safe_distance = self.base_distance + self.safe_time_headway * self.current_speed

        if self.closest_distance < safe_distance:
            # Too close → slow down
            self.current_speed -= 0.05
        else:
            # Safe → can speed up
            self.current_speed += 0.02

        # Clamp speeds
        self.current_speed = max(self.min_speed, min(self.current_speed, self.max_speed))

        # Publish command
        cmd = Twist()
        cmd.linear.x = self.current_speed
        cmd.angular.z = 0.0
        self.cmd_pub.publish(cmd)

        self.get_logger().info(
            f"Closest Obstacle: {self.closest_distance:.2f} m | Speed: {self.current_speed:.2f} m/s"
        )


def main(args=None):
    rclpy.init(args=args)
    node = ACCNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
