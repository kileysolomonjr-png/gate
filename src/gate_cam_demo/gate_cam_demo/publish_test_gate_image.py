#!/usr/bin/env python3
"""Publish a synthetic gate image to a ROS2 image topic for testing."""
import argparse
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import Image


class TestImagePub(Node):
    def __init__(self, topic: str, rate: float = 5.0):
        super().__init__('test_image_publisher')
        self.pub = self.create_publisher(Image, topic, 10)
        self.bridge = CvBridge()
        self.rate = rate
        self.w = 640
        self.h = 480
        self.t0 = time.time()
        self.create_timer(1.0 / max(0.1, float(self.rate)), self._timer_cb)

    def _timer_cb(self) -> None:
        t = time.time() - self.t0
        img = np.full((self.h, self.w, 3), 60, dtype=np.uint8)
        cy = int(self.h * 0.45 + 30.0 * np.sin(t * 1.5))
        cx = self.w // 2
        cv2.circle(img, (cx - 120, cy), 48, (0, 255, 0), -1)
        cv2.circle(img, (cx + 120, cy), 48, (0, 0, 255), -1)
        cv2.line(img, (cx - 120, cy - 40), (cx + 120, cy - 40), (255, 255, 255), 4)
        try:
            msg = self.bridge.cv2_to_imgmsg(img, encoding='bgr8')
            self.pub.publish(msg)
        except Exception as e:
            self.get_logger().error(f'failed to publish image: {e}')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--topic', default='/color/image_raw')
    parser.add_argument('--rate', type=float, default=5.0)
    args = parser.parse_args()

    rclpy.init()
    node = TestImagePub(args.topic, args.rate)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
