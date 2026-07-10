#!/usr/bin/env python3
"""Merge front, left, and right segmented images into one BEV segmentation."""
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

FRONT_SIZE = (640, 480)
LEFT_SIZE = (640, 480)
RIGHT_SIZE = (640, 480)
BEV_SIZE = (2586, 1439)

H_FRONT_TO_BEV = np.array([
    [-4.054167795278296, -8.189696685466263, 2572.443045048428],
    [-0.5090167010826132, -16.33189113568835, 5129.648530564948],
    [-0.00018678981454734876, -0.005993184329619077, 1.0],
], dtype=np.float64)

H_LEFT_TO_BEV = np.array([
    [10.166273232772207, 34.10568871233772, -7037.6044163948045],
    [-24.68586450343976, 66.35328657319052, 1492.4343565399242],
    [-0.00030771139824435525, 0.02103769829415334, 1.0],
], dtype=np.float64)

H_RIGHT_TO_BEV = np.array([
    [-5.096122472620028, -23.99338624951356, 955.1968689610442],
    [-13.909464142810538, -52.8230407482137, 13838.573493545022],
    [0.0022646808576568967, -0.018331283655088352, 1.0],
], dtype=np.float64)


class BevSegmentationMerger(Node):

    def __init__(self):
        super().__init__("bev_segmentation_merger")
        self.declare_parameter("front_topic", "/front_segmented")
        self.declare_parameter("left_topic", "/left_segmented")
        self.declare_parameter("right_topic", "/right_segmented")
        self.declare_parameter("output_topic", "/merged_lane_mask")
        self.declare_parameter("lane_is_black", True)

        self.lane_is_black = self.get_parameter("lane_is_black").value
        self.bridge = CvBridge()
        self.latest_images = {}

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )

        out_topic = self.get_parameter("output_topic").value
        self.publisher = self.create_publisher(Image, out_topic, qos)

        for cam, param in [
            ("front", "front_topic"), ("left", "left_topic"), ("right", "right_topic")
        ]:
            topic = self.get_parameter(param).value
            self.create_subscription(
                Image, topic,
                lambda msg, c=cam: self._on_image(c, msg), qos)

        self.get_logger().info(
            "BEV merger: %s, %s, %s -> %s" % (
                self.get_parameter("front_topic").value,
                self.get_parameter("left_topic").value,
                self.get_parameter("right_topic").value,
                out_topic))

    def _on_image(self, camera, msg):
        self.latest_images[camera] = msg
        if len(self.latest_images) == 3:
            self._merge_and_publish()

    def _to_lane_mask(self, msg, size):
        img = self.bridge.imgmsg_to_cv2(msg, "passthrough")
        if img.ndim == 3:
            code = cv2.COLOR_BGRA2GRAY if img.shape[2] == 4 else cv2.COLOR_BGR2GRAY
            img = cv2.cvtColor(img, code)
        if (img.shape[1], img.shape[0]) != size:
            img = cv2.resize(img, size, interpolation=cv2.INTER_NEAREST)
        img = img.astype(np.float32)
        if img.max() <= 1.0:
            img *= 255.0
        elif img.max() > 255.0:
            img *= 255.0 / 65535.0
        img = img.astype(np.uint8)
        if self.lane_is_black:
            img = 255 - img
        return (img > 127).astype(np.uint8) * 255

    def _merge_and_publish(self):
        try:
            front_msg = self.latest_images["front"]
            front = self._to_lane_mask(front_msg, FRONT_SIZE)
            left = self._to_lane_mask(self.latest_images["left"], LEFT_SIZE)
            right = self._to_lane_mask(self.latest_images["right"], RIGHT_SIZE)

            front_bev = cv2.warpPerspective(
                front, H_FRONT_TO_BEV, BEV_SIZE, flags=cv2.INTER_NEAREST)
            left_bev = cv2.warpPerspective(
                left, H_LEFT_TO_BEV, BEV_SIZE, flags=cv2.INTER_NEAREST)
            right_bev = cv2.warpPerspective(
                right, H_RIGHT_TO_BEV, BEV_SIZE, flags=cv2.INTER_NEAREST)

            merged = np.maximum(np.maximum(front_bev, left_bev), right_bev)
            output = 255 - merged if self.lane_is_black else merged

            out_msg = self.bridge.cv2_to_imgmsg(output, encoding="mono8")
            out_msg.header = front_msg.header
            out_msg.header.frame_id = "bev"
            self.publisher.publish(out_msg)
        except Exception as e:
            self.get_logger().error("Merge failed: %s" % e)


def main(args=None):
    rclpy.init(args=args)
    node = BevSegmentationMerger()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
