#!/usr/bin/env python3
import math
import rclpy
import rclpy.time
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

REAR_AXLE_OFFSET = 0.34672


class OdomToTF(Node):

    def __init__(self):
        super().__init__('odom_to_tf')
        self._br        = TransformBroadcaster(self)
        self._static_br = StaticTransformBroadcaster(self)
        self._got_odom  = False
        self._publish_static_tfs()
        self._seed_timer = self.create_timer(0.1, self._seed_odom_tf)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 10)
        self.get_logger().info('odom_to_tf ready')

    def _publish_static_tfs(self):
        stamp = rclpy.time.Time().to_msg()
        map_odom = TransformStamped()
        map_odom.header.stamp    = stamp
        map_odom.header.frame_id = 'map'
        map_odom.child_frame_id  = 'odom'
        map_odom.transform.rotation.w = 1.0
        self._static_br.sendTransform([map_odom])

    def _seed_odom_tf(self):
        if self._got_odom:
            self._seed_timer.cancel()
            return
        t = TransformStamped()
        t.header.stamp    = self.get_clock().now().to_msg()
        t.header.frame_id = 'odom'
        t.child_frame_id  = 'base_footprint'
        t.transform.rotation.w = 1.0
        self._br.sendTransform(t)

    def _odom_cb(self, msg: Odometry):
        self._got_odom = True

        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w
        theta = 2.0 * math.atan2(qz, qw)

        rear_x = msg.pose.pose.position.x - REAR_AXLE_OFFSET * math.cos(theta)
        rear_y = msg.pose.pose.position.y - REAR_AXLE_OFFSET * math.sin(theta)

        t = TransformStamped()
        t.header.stamp    = msg.header.stamp
        t.header.frame_id = 'odom'
        t.child_frame_id  = 'base_footprint'
        t.transform.translation.x = rear_x
        t.transform.translation.y = rear_y
        t.transform.translation.z = msg.pose.pose.position.z
        t.transform.rotation      = msg.pose.pose.orientation
        self._br.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = OdomToTF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()