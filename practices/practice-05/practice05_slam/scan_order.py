"""Normalize LaserScan ordering for older Webots ROS 2 drivers."""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanOrder(Node):
    def __init__(self):
        super().__init__('practice05_scan_order')
        self.scan = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.source = self.create_subscription(
            LaserScan, '/scan_webots', self.forward, qos_profile_sensor_data,
        )

    def forward(self, message):
        if message.angle_increment < 0:
            message.angle_min, message.angle_max = message.angle_max, message.angle_min
            message.angle_increment = -message.angle_increment
            message.ranges = message.ranges[::-1]
            message.intensities = message.intensities[::-1]
        self.scan.publish(message)


def main():
    rclpy.init()
    node = ScanOrder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
