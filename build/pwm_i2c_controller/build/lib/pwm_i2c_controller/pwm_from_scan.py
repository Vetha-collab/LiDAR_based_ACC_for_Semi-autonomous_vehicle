#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import smbus2
import math

class PWMFromScan(Node):
    def __init__(self):
        super().__init__('pwm_from_scan')

        # Parameters
        self.safe_distance = 0.2
        self.max_distance = 0.4
        self.pwm_smoothing = 0.3

        # I2C setup
        self.bus = smbus2.SMBus(1)
        self.i2c_address = 0x08
        self.prev_pwm = 0

        # Subscribe to filtered scan
        self.subscription = self.create_subscription(
            LaserScan,
            '/scan_filtered',
            self.scan_callback,
            10
        )

        self.get_logger().info("PWMFromScan node started!")

    def scan_callback(self, msg: LaserScan):
        # Extract valid ranges (ignore 'inf')
        valid_ranges = [r for r in msg.ranges if math.isfinite(r)]
        
        if not valid_ranges:
            pwm_value = 0
        else:
            min_distance = min(valid_ranges)
            pwm_value = self.compute_pwm(min_distance)

        # Smooth PWM
        pwm_value = int(self.pwm_smoothing * pwm_value + (1 - self.pwm_smoothing) * self.prev_pwm)
        self.prev_pwm = pwm_value

        # Send PWM over I2C
        try:
            self.bus.write_byte(self.i2c_address, pwm_value)
            self.get_logger().info(f"Sent PWM: {pwm_value} for distance: {min_distance:.2f} m")
        except Exception as e:
            self.get_logger().error(f"I2C Error: {e}")

    def compute_pwm(self, distance):
        if distance <= self.safe_distance:
            return 0
        elif distance >= self.max_distance:
            return 255
        else:
            pwm = int(255 * (distance - self.safe_distance) / (self.max_distance - self.safe_distance))
            return max(0, min(255, pwm))

def main(args=None):
    rclpy.init(args=args)
    node = PWMFromScan()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

