"""Exits 0 once the simulated robot sends /odom and a usable /scan, so the launch file
starts Nav2 on a robot that is there (instead of after a fixed number of seconds)."""

import math
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


def usable(ranges):
    return sum(1 for r in ranges if math.isfinite(r) and r > 0.0) >= 10


class WaitReady(Node):

    def __init__(self):
        super().__init__('wait_ready')
        self.odom = self.scan = False
        self.create_subscription(Odometry, 'odom', self._on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos_profile_sensor_data)

    def _on_odom(self, _):
        self.odom = True

    def _on_scan(self, msg):
        self.scan = self.scan or usable(msg.ranges)


def main(args=None):
    rclpy.init(args=args)
    node = WaitReady()
    timeout_s = node.declare_parameter('timeout_s', 180.0).value
    end = time.monotonic() + timeout_s
    while rclpy.ok() and not (node.odom and node.scan) and time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.5)
    ok = node.odom and node.scan
    if ok:
        node.get_logger().info('Robot trong Gazebo đã sẵn sàng (/odom, /scan có số)')
    else:
        node.get_logger().error(f'Sau {timeout_s:.0f} giây vẫn thiếu: '
                                + ', '.join(n for n, v in (('/odom', node.odom),
                                                           ('/scan', node.scan)) if not v))
    node.destroy_node()
    rclpy.try_shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
