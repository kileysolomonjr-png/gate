#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64


class PiLidarNode(Node):
    """Template node for Raspberry Pi LiDAR integration.

    Topic contract:
      - subscribe: /pi/lidar/request (std_msgs/Bool)
      - publish:   /pi/lidar/distance_inches (std_msgs/Float64)

    Set `test_mode:=false` and implement `_read_lidar_inches()` for real hardware.
    """

    def __init__(self):
        super().__init__('pi_lidar_node')
        self.declare_parameter('request_topic', '/pi/lidar/request')
        self.declare_parameter('distance_topic', '/pi/lidar/distance_inches')
        self.declare_parameter('test_mode', True)
        self.declare_parameter('test_measurement_inches', 120.0)

        self._request_topic = str(self.get_parameter('request_topic').value)
        self._distance_topic = str(self.get_parameter('distance_topic').value)
        self._test_mode = bool(self.get_parameter('test_mode').value)
        self._test_measurement_inches = float(self.get_parameter('test_measurement_inches').value)

        self._distance_pub = self.create_publisher(Float64, self._distance_topic, 10)
        self.create_subscription(Bool, self._request_topic, self._request_cb, 10)

        self.get_logger().info(
            f'Pi LiDAR node ready. request={self._request_topic}, '
            f'distance={self._distance_topic}, test_mode={self._test_mode}'
        )

    def _request_cb(self, msg: Bool) -> None:
        if not msg.data:
            return

        distance_inches = self._read_lidar_inches()
        if distance_inches is None:
            self.get_logger().warn('LiDAR read failed, no measurement published')
            return

        out = Float64()
        out.data = float(distance_inches)
        self._distance_pub.publish(out)

    def _read_lidar_inches(self):
        if self._test_mode:
            return self._test_measurement_inches

        # TODO: Replace this with your real LiDAR read code on the Pi.
        # Return a float in inches, or None if the read fails.
        return None


def main():
    rclpy.init()
    node = PiLidarNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
