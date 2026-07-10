#!/usr/bin/env python3
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from sensor_msgs.msg import Image, PointCloud2, PointField
from cv_bridge import CvBridge
from tf2_ros import Buffer, TransformListener
import struct


class BevCostmapNode(Node):

    def __init__(self):
        super().__init__("bev_costmap_node")

        self.declare_parameter("input_topic", "/merged_lane_mask")
        self.declare_parameter("output_topic", "/bev_points")
        self.declare_parameter("map_size", 100)
        self.declare_parameter("resolution", 0.05)
        self.declare_parameter("lane_is_black", True)
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("robot_frame", "base_footprint")

        self.map_size = self.get_parameter("map_size").value
        self.resolution = self.get_parameter("resolution").value
        self.lane_is_black = self.get_parameter("lane_is_black").value
        self.odom_frame = self.get_parameter("odom_frame").value
        self.robot_frame = self.get_parameter("robot_frame").value
        self.center = self.map_size // 2

        self.bridge = CvBridge()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        sub_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        pub_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        input_topic = self.get_parameter("input_topic").value
        output_topic = self.get_parameter("output_topic").value

        self.sub = self.create_subscription(
            Image, input_topic, self._image_cb, sub_qos)
        self.pub = self.create_publisher(PointCloud2, output_topic, pub_qos)

        self.get_logger().info(
            "BEV: %s (Image) -> %s (PointCloud2) %dx%d res=%.3f" % (
                input_topic, output_topic,
                self.map_size, self.map_size, self.resolution))

    def _image_cb(self, msg):
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, "passthrough")
        except Exception as e:
            self.get_logger().error("cv_bridge: %s" % e)
            return

        if cv_img.ndim == 3:
            code = (
                cv2.COLOR_BGRA2GRAY if cv_img.shape[2] == 4
                else cv2.COLOR_BGR2GRAY)
            cv_img = cv2.cvtColor(cv_img, code)

        cv_img = cv2.resize(
            cv_img, (self.map_size, self.map_size),
            interpolation=cv2.INTER_NEAREST)

        if cv_img.dtype != np.uint8:
            fimg = cv_img.astype(np.float32)
            if fimg.max() <= 1.0:
                cv_img = (fimg * 255).astype(np.uint8)
            elif fimg.max() > 255.0:
                cv_img = (fimg * 255.0 / 65535.0).astype(np.uint8)
            else:
                cv_img = fimg.astype(np.uint8)

        if self.lane_is_black:
            mask = cv_img < 128
        else:
            mask = cv_img > 127

        self._publish_cloud(mask)

    def _publish_cloud(self, mask):
        try:
            t = self.tf_buffer.lookup_transform(
                self.odom_frame, self.robot_frame, rclpy.time.Time())
            rx = t.transform.translation.x
            ry = t.transform.translation.y
        except Exception as e:
            self.get_logger().warn("TF: %s" % e, throttle_duration_sec=2.0)
            return

        origin_x = rx - self.center * self.resolution
        origin_y = ry - self.center * self.resolution

        rows, cols = np.where(mask)
        if len(rows) == 0:
            return

        xs = (origin_x + (cols + 0.5) * self.resolution).astype(np.float32)
        ys = (origin_y + (rows + 0.5) * self.resolution).astype(np.float32)
        zs = np.zeros(len(rows), dtype=np.float32)

        header = self.get_clock().now().to_msg()
        frame_id = self.odom_frame

        fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]

        cloud = PointCloud2()
        cloud.header.stamp = header
        cloud.header.frame_id = frame_id
        cloud.height = 1
        cloud.width = len(rows)
        cloud.fields = fields
        cloud.is_bigendian = False
        cloud.point_step = 12
        cloud.row_step = 12 * len(rows)
        cloud.is_dense = True

        points = np.column_stack((xs, ys, zs))
        cloud.data = points.tobytes()

        self.pub.publish(cloud)


def main(args=None):
    rclpy.init(args=args)
    node = BevCostmapNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
