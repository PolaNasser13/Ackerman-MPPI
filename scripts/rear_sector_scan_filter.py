#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class RearSectorScanFilter(Node):


    def __init__(self):
        super().__init__('rear_sector_scan_filter')

        self.declare_parameter('rear_sector_deg', 60.0)
        self.declare_parameter('input_topic', 'scan')
        self.declare_parameter('output_topic', 'scan_filtered')

        rear_deg = self.get_parameter('rear_sector_deg').value
        input_topic = self.get_parameter('input_topic').value
        output_topic = self.get_parameter('output_topic').value

        half_rear_rad = math.radians(rear_deg / 2.0)
        self.lower_bound = math.pi - half_rear_rad
        self.upper_bound = -math.pi + half_rear_rad

        self.sub = self.create_subscription(
            LaserScan, input_topic, self.scan_callback, qos_profile_sensor_data)
        self.pub = self.create_publisher(
            LaserScan, output_topic, qos_profile_sensor_data)

        self.get_logger().info(
            f'Rear sector filter: removing {rear_deg} deg behind robot '
            f'({input_topic} -> {output_topic})')

    def scan_callback(self, msg: LaserScan):
        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max

        ranges = list(msg.ranges)
        intensities = list(msg.intensities) if msg.intensities else []

        for i in range(len(ranges)):
            angle = msg.angle_min + i * msg.angle_increment
            # طبّع الزاوية داخل [-pi, pi]
            a = math.atan2(math.sin(angle), math.cos(angle))
            if a >= self.lower_bound or a <= self.upper_bound:
                ranges[i] = float('nan')
                if intensities:
                    intensities[i] = 0.0

        out.ranges = ranges
        out.intensities = intensities

        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = RearSectorScanFilter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
