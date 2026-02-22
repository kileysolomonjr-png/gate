#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float64


class PiMeasureSim(Node):
    def __init__(self):
        super().__init__('pi_measure_sim')
        self.declare_parameter('measurement_inches', 120.0)
        self.declare_parameter('request_topic', '/pi/lidar/request')
        self.declare_parameter('measurement_topic', '/pi/lidar/distance_inches')

        self._measurement_inches = float(self.get_parameter('measurement_inches').value)
        self._request_topic = str(self.get_parameter('request_topic').value)
        self._measurement_topic = str(self.get_parameter('measurement_topic').value)

        self._pub = self.create_publisher(Float64, self._measurement_topic, 10)
        self.create_subscription(Bool, self._request_topic, self._request_cb, 10)

        self.get_logger().info(
            f'Pi measurement simulator ready. request={self._request_topic}, output={self._measurement_topic}, value={self._measurement_inches:.1f}in'
        )

    def _request_cb(self, msg: Bool) -> None:
        if not msg.data:
            return
        out = Float64()
        out.data = self._measurement_inches
        self._pub.publish(out)


def main():
    rclpy.init()
    node = PiMeasureSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
