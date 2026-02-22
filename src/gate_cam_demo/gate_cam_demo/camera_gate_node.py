#!/usr/bin/env python3

import math
import time
from typing import Optional

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, Float64, Int32, String

INCH_TO_M = 0.0254


class CameraGateNode(Node):
    def __init__(self):
        super().__init__('camera_gate_node')
        self.declare_parameter('image_topic', '/color/image_raw')
        self.declare_parameter('min_area', 400)

        # HSV ranges
        self.declare_parameter('green_h_low', 40)
        self.declare_parameter('green_h_high', 90)
        self.declare_parameter('green_s_low', 60)
        self.declare_parameter('green_s_high', 255)
        self.declare_parameter('green_v_low', 60)
        self.declare_parameter('green_v_high', 255)
        self.declare_parameter('red1_h_low', 0)
        self.declare_parameter('red1_h_high', 10)
        self.declare_parameter('red2_h_low', 160)
        self.declare_parameter('red2_h_high', 179)
        self.declare_parameter('red_s_low', 80)
        self.declare_parameter('red_s_high', 255)
        self.declare_parameter('red_v_low', 60)
        self.declare_parameter('red_v_high', 255)

        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('debug_image_topic', '/gate_mission/debug_image')
        self.declare_parameter('command_topic', '/roboboat/autonomy_cmd')
        self.declare_parameter('control_rate_hz', 10.0)
        self.declare_parameter('sway_speed', 0.30)
        self.declare_parameter('sway_right_sign', 1.0)
        self.declare_parameter('forward_speed', 0.35)
        self.declare_parameter('turn_yaw_speed', 0.35)
        self.declare_parameter('go_measurement_threshold', 100.0)
        self.declare_parameter('dock_width_inches', 60.0)
        self.declare_parameter('target_color_total', 3)
        self.declare_parameter('measurement_timeout_sec', 3.0)
        self.declare_parameter('forward_timeout_scale', 2.0)
        self.declare_parameter('pi_request_topic', '/pi/lidar/request')
        self.declare_parameter('pi_measurement_topic', '/pi/lidar/distance_inches')

        self._image_topic = self.get_parameter('image_topic').value
        self._min_area = int(self.get_parameter('min_area').value)
        self._publish_debug = bool(self.get_parameter('publish_debug_image').value)
        self._debug_topic = self.get_parameter('debug_image_topic').value
        self._command_topic = self.get_parameter('command_topic').value
        self._control_rate_hz = float(self.get_parameter('control_rate_hz').value)
        self._sway_speed = float(self.get_parameter('sway_speed').value)
        self._sway_right_sign = float(self.get_parameter('sway_right_sign').value)
        self._forward_speed = float(self.get_parameter('forward_speed').value)
        self._turn_yaw_speed = float(self.get_parameter('turn_yaw_speed').value)
        self._go_measurement_threshold = float(self.get_parameter('go_measurement_threshold').value)
        self._dock_width_inches = float(self.get_parameter('dock_width_inches').value)
        self._target_color_total = int(self.get_parameter('target_color_total').value)
        self._measurement_timeout_sec = float(self.get_parameter('measurement_timeout_sec').value)
        self._forward_timeout_scale = float(self.get_parameter('forward_timeout_scale').value)
        self._pi_request_topic = str(self.get_parameter('pi_request_topic').value)
        self._pi_measurement_topic = str(self.get_parameter('pi_measurement_topic').value)

        # load HSV params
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

        self._state = 'SWAY_RIGHT_SEARCH'
        self._turn_start: Optional[float] = None
        self._measure_request_time: Optional[float] = None
        self._forward_start_time: Optional[float] = None
        self._forward_start_measurement: Optional[float] = None
        self._forward_target_measurement: Optional[float] = None
        self._completed_color_total = 0
        self._has_red = False
        self._has_green = False

        self._last_measurement: Optional[float] = None
        self._last_measurement_time: Optional[float] = None

        self.bridge = CvBridge()

        self._det_pub = self.create_publisher(Bool, '/oakd/gate_detected', 10)
        self._err_pub = self.create_publisher(Float64, '/gate_mission/camera_center_error', 10)

        # per-color/side counts
        self._green_left_pub = self.create_publisher(Int32, '/gate_mission/green_count_left', 10)
        self._green_right_pub = self.create_publisher(Int32, '/gate_mission/green_count_right', 10)
        self._red_left_pub = self.create_publisher(Int32, '/gate_mission/red_count_left', 10)
        self._red_right_pub = self.create_publisher(Int32, '/gate_mission/red_count_right', 10)

        # request Pi to take a measurement when green is observed
        self._measure_req_pub = self.create_publisher(Bool, self._pi_request_topic, 10)
        # publish when green is confirmed by Pi measurement
        self._green_confirmed_pub = self.create_publisher(Bool, '/gate_mission/green_confirmed', 10)

        self._cmd_pub = self.create_publisher(Twist, self._command_topic, 10)
        self._state_pub = self.create_publisher(String, '/gate_mission/camera_logic_state', 10)

        if self._publish_debug:
            self._dbg_pub = self.create_publisher(Image, self._debug_topic, 1)

        self.create_subscription(Image, self._image_topic, self._image_cb, 3)
        self.create_subscription(Float64, self._pi_measurement_topic, self._pi_measure_cb, 10)

        period = 1.0 / max(0.1, self._control_rate_hz)
        self.create_timer(period, self._control_loop)

        self.get_logger().info(
            f'Camera gate node listening on {self._image_topic}, '
            f'pi_request={self._pi_request_topic}, '
            f'pi_measurement={self._pi_measurement_topic}'
        )

    def _image_cb(self, msg: Image) -> None:
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'cv_bridge error: {e}')
            return

        h, w = img.shape[:2]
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

        def count_contours(contours):
            left = 0
            right = 0
            for contour in contours:
                area = cv2.contourArea(contour)
                if area < self._min_area:
                    continue
                moments = cv2.moments(contour)
                if moments.get('m00', 0.0) == 0.0:
                    continue
                cx = int(moments['m10'] / moments['m00'])
                if cx < (w / 2.0):
                    left += 1
                else:
                    right += 1
            return left, right

        green_left, green_right = count_contours(contours_g)
        red_left, red_right = count_contours(contours_r)

        self._has_green = (green_left + green_right) > 0
        self._has_red = (red_left + red_right) > 0

        self._det_pub.publish(Bool(data=bool(self._has_green or self._has_red)))
        self._green_left_pub.publish(Int32(data=int(green_left)))
        self._green_right_pub.publish(Int32(data=int(green_right)))
        self._red_left_pub.publish(Int32(data=int(red_left)))
        self._red_right_pub.publish(Int32(data=int(red_right)))

        chosen_contour = None
        large_green = [c for c in contours_g if cv2.contourArea(c) >= self._min_area]
        if large_green:
            chosen_contour = max(large_green, key=cv2.contourArea)
        if chosen_contour is None:
            large_red = [c for c in contours_r if cv2.contourArea(c) >= self._min_area]
            if large_red:
                chosen_contour = max(large_red, key=cv2.contourArea)

        center_error = None
        if chosen_contour is None:
            self._err_pub.publish(Float64(data=0.0))
        else:
            moments = cv2.moments(chosen_contour)
            if moments.get('m00', 0.0) != 0.0:
                cx = int(moments['m10'] / moments['m00'])
                center_error = (float(cx) - (w / 2.0)) / (w / 2.0)
                self._err_pub.publish(Float64(data=float(center_error)))
            else:
                self._err_pub.publish(Float64(data=0.0))

        green_confirmed = bool(
            self._has_green
            and self._last_measurement is not None
            and self._last_measurement >= self._go_measurement_threshold
        )
        self._green_confirmed_pub.publish(Bool(data=green_confirmed))

        if self._publish_debug:
            vis = img.copy()
            if contours_g:
                cv2.drawContours(vis, contours_g, -1, (0, 255, 0), 2)
            if contours_r:
                cv2.drawContours(vis, contours_r, -1, (0, 0, 255), 2)

            cv2.line(vis, (w // 2, 0), (w // 2, h), (255, 255, 0), 1)
            if center_error is not None:
                cx_draw = int((center_error * (w / 2.0)) + (w / 2.0))
                cv2.circle(vis, (cx_draw, int(h * 0.9)), 6, (255, 0, 0), -1)

            err_text = '' if center_error is None else f' err={center_error:.2f}'
            measure_text = 'n/a' if self._last_measurement is None else f'{self._last_measurement:.1f}'
            cv2.putText(
                vis,
                f'G L{green_left} R{green_right} | R L{red_left} R{red_right}{err_text}',
                (10, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 255, 255),
                2,
            )
            cv2.putText(
                vis,
                f'state={self._state} measure={measure_text} count={self._completed_color_total}/{self._target_color_total}',
                (10, 58),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.5,
                (255, 220, 120),
                2,
            )
            try:
                img_msg = self.bridge.cv2_to_imgmsg(vis, encoding='bgr8')
                self._dbg_pub.publish(img_msg)
            except Exception as e:
                self.get_logger().error(f'failed to publish debug image: {e}')

    def _pi_measure_cb(self, msg: Float64) -> None:
        try:
            self._last_measurement = float(msg.data)
            self._last_measurement_time = time.monotonic()
        except Exception:
            self.get_logger().warn('received invalid pi measurement')

    def _publish_cmd(self, linear_x: float, linear_y: float, angular_z: float) -> None:
        cmd = Twist()
        cmd.linear.x = float(linear_x)
        cmd.linear.y = float(linear_y)
        cmd.angular.z = float(angular_z)
        self._cmd_pub.publish(cmd)

    def _set_state(self, new_state: str) -> None:
        if new_state != self._state:
            self.get_logger().info(f'State change: {self._state} -> {new_state}')
            self._state = new_state

    def _has_fresh_measurement(self, now: float, since: Optional[float] = None) -> bool:
        if self._last_measurement is None or self._last_measurement_time is None:
            return False
        if (now - self._last_measurement_time) > self._measurement_timeout_sec:
            return False
        if since is not None and self._last_measurement_time < since:
            return False
        return True

    def _forward_timeout_sec(self) -> float:
        distance_m = max(0.0, self._dock_width_inches) * INCH_TO_M
        nominal_sec = distance_m / max(0.05, abs(self._forward_speed))
        return max(1.0, nominal_sec * max(1.0, self._forward_timeout_scale))

    def _clear_forward_goal(self) -> None:
        self._forward_start_time = None
        self._forward_start_measurement = None
        self._forward_target_measurement = None

    def _control_loop(self) -> None:
        now = time.monotonic()
        self._state_pub.publish(String(data=self._state))

        if self._state == 'SWAY_RIGHT_SEARCH':
            # Keep heading while swaying right.
            if self._has_green:
                self._publish_cmd(0.0, 0.0, 0.0)
                self._measure_request_time = now
                self._set_state('WAIT_MEASURE')
                return

            # If red is seen, continue swaying right.
            self._publish_cmd(0.0, self._sway_speed * self._sway_right_sign, 0.0)
            return

        if self._state == 'WAIT_MEASURE':
            self._publish_cmd(0.0, 0.0, 0.0)
            self._measure_req_pub.publish(Bool(data=True))

            if not self._has_fresh_measurement(now, since=self._measure_request_time):
                return

            if self._last_measurement >= self._go_measurement_threshold:
                self._forward_start_time = now
                self._forward_start_measurement = self._last_measurement
                self._forward_target_measurement = self._forward_start_measurement - self._dock_width_inches
                self._set_state('FORWARD_PASS')
                return

            self._set_state('SWAY_RIGHT_SEARCH')
            return

        if self._state == 'FORWARD_PASS':
            self._measure_req_pub.publish(Bool(data=True))
            if self._forward_start_time is None:
                self._forward_start_time = now

            self._publish_cmd(self._forward_speed, 0.0, 0.0)

            reached_by_lidar = False
            if (
                self._forward_target_measurement is not None
                and self._has_fresh_measurement(now)
                and self._last_measurement is not None
            ):
                reached_by_lidar = self._last_measurement <= self._forward_target_measurement

            reached_by_timeout = (now - self._forward_start_time) >= self._forward_timeout_sec()
            if not reached_by_lidar and not reached_by_timeout:
                return

            self._publish_cmd(0.0, 0.0, 0.0)
            self._clear_forward_goal()
            self._completed_color_total += 1

            if self._completed_color_total >= self._target_color_total:
                self._completed_color_total = 0
                self._turn_start = now
                self._set_state('TURN_180')
            else:
                self._set_state('SWAY_RIGHT_SEARCH')
            return

        if self._state == 'TURN_180':
            turn_speed = abs(self._turn_yaw_speed)
            if turn_speed < 1e-6:
                self._publish_cmd(0.0, 0.0, 0.0)
                self._set_state('SWAY_RIGHT_SEARCH')
                return

            turn_duration = math.pi / turn_speed
            if self._turn_start is None:
                self._turn_start = now

            if (now - self._turn_start) >= turn_duration:
                self._turn_start = None
                self._publish_cmd(0.0, 0.0, 0.0)
                self._set_state('SWAY_RIGHT_SEARCH')
                return

            self._publish_cmd(0.0, 0.0, self._turn_yaw_speed)
            return

        self._publish_cmd(0.0, 0.0, 0.0)
        self._set_state('SWAY_RIGHT_SEARCH')


def main():
    rclpy.init()
    node = CameraGateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
