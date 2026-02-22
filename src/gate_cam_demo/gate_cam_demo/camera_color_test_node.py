#!/usr/bin/env python3

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String


class CameraColorTestNode(Node):
    def __init__(self):
        super().__init__('camera_color_test_node')
        self.declare_parameter('image_topic', '/color/image_raw')
        self.declare_parameter('min_area', 400)
        self.declare_parameter('log_period_sec', 1.0)
        self.declare_parameter('frame_timeout_sec', 2.0)

        # Green HSV range
        self.declare_parameter('green_h_low', 40)
        self.declare_parameter('green_h_high', 90)
        self.declare_parameter('green_s_low', 60)
        self.declare_parameter('green_s_high', 255)
        self.declare_parameter('green_v_low', 60)
        self.declare_parameter('green_v_high', 255)

        # Red HSV ranges (split)
        self.declare_parameter('red1_h_low', 0)
        self.declare_parameter('red1_h_high', 10)
        self.declare_parameter('red2_h_low', 160)
        self.declare_parameter('red2_h_high', 179)
        self.declare_parameter('red_s_low', 80)
        self.declare_parameter('red_s_high', 255)
        self.declare_parameter('red_v_low', 60)
        self.declare_parameter('red_v_high', 255)

        self._image_topic = str(self.get_parameter('image_topic').value)
        self._min_area = int(self.get_parameter('min_area').value)
        self._log_period_sec = float(self.get_parameter('log_period_sec').value)
        self._frame_timeout_sec = float(self.get_parameter('frame_timeout_sec').value)

        self._green_h_low = int(self.get_parameter('green_h_low').value)
        self._green_h_high = int(self.get_parameter('green_h_high').value)
        self._green_s_low = int(self.get_parameter('green_s_low').value)
        self._green_s_high = int(self.get_parameter('green_s_high').value)
        self._green_v_low = int(self.get_parameter('green_v_low').value)
        self._green_v_high = int(self.get_parameter('green_v_high').value)

        self._red1_h_low = int(self.get_parameter('red1_h_low').value)
        self._red1_h_high = int(self.get_parameter('red1_h_high').value)
        self._red2_h_low = int(self.get_parameter('red2_h_low').value)
        self._red2_h_high = int(self.get_parameter('red2_h_high').value)
        self._red_s_low = int(self.get_parameter('red_s_low').value)
        self._red_s_high = int(self.get_parameter('red_s_high').value)
        self._red_v_low = int(self.get_parameter('red_v_low').value)
        self._red_v_high = int(self.get_parameter('red_v_high').value)

        self._bridge = CvBridge()
        self._label_pub = self.create_publisher(String, '/gate_mission/detected_color', 10)
        self.create_subscription(Image, self._image_topic, self._image_cb, 3)
        self.create_timer(1.0, self._health_cb)
        self._last_label = 'NONE'
        self._last_log_time = 0.0
        self._last_frame_time = 0.0
        self._warned_no_frames = False

        self.get_logger().info(f'Color test listening on {self._image_topic}')

    def _largest_area(self, contours) -> float:
        best = 0.0
        for contour in contours:
            area = float(cv2.contourArea(contour))
            if area > best:
                best = area
        return best

    def _image_cb(self, msg: Image) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        self._last_frame_time = now
        self._warned_no_frames = False

        try:
            img = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'cv_bridge error: {e}')
            return

        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)

        lower_g = np.array([self._green_h_low, self._green_s_low, self._green_v_low])
        upper_g = np.array([self._green_h_high, self._green_s_high, self._green_v_high])
        mask_g = cv2.inRange(hsv, lower_g, upper_g)

        lower_r1 = np.array([self._red1_h_low, self._red_s_low, self._red_v_low])
        upper_r1 = np.array([self._red1_h_high, self._red_s_high, self._red_v_high])
        lower_r2 = np.array([self._red2_h_low, self._red_s_low, self._red_v_low])
        upper_r2 = np.array([self._red2_h_high, self._red_s_high, self._red_v_high])
        mask_r = cv2.bitwise_or(cv2.inRange(hsv, lower_r1, upper_r1), cv2.inRange(hsv, lower_r2, upper_r2))

        kernel = np.ones((5, 5), np.uint8)
        mask_g = cv2.morphologyEx(mask_g, cv2.MORPH_OPEN, kernel)
        mask_g = cv2.morphologyEx(mask_g, cv2.MORPH_CLOSE, kernel)
        mask_r = cv2.morphologyEx(mask_r, cv2.MORPH_OPEN, kernel)
        mask_r = cv2.morphologyEx(mask_r, cv2.MORPH_CLOSE, kernel)

        contours_g, _ = cv2.findContours(mask_g, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        contours_r, _ = cv2.findContours(mask_r, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        green_area = self._largest_area(contours_g)
        red_area = self._largest_area(contours_r)

        label = 'NONE'
        if green_area >= self._min_area or red_area >= self._min_area:
            label = 'GREEN' if green_area >= red_area else 'RED'

        self._label_pub.publish(String(data=label))

        should_log = (
            label != self._last_label
            or (self._log_period_sec > 0.0 and (now - self._last_log_time) >= self._log_period_sec)
        )
        if should_log:
            self.get_logger().info(f'Color: {label}')
            self._last_log_time = now
        self._last_label = label

    def _health_cb(self) -> None:
        if self._frame_timeout_sec <= 0.0:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self._last_frame_time <= 0.0:
            if not self._warned_no_frames:
                self.get_logger().warn(f'No images received yet on {self._image_topic}')
                self._warned_no_frames = True
            return
        if (now - self._last_frame_time) > self._frame_timeout_sec and not self._warned_no_frames:
            self.get_logger().warn(f'Image stream timeout on {self._image_topic}')
            self._warned_no_frames = True


def main():
    rclpy.init()
    node = CameraColorTestNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
