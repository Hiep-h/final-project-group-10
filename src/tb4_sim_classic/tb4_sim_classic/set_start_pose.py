"""Sends /initialpose (where the launch file put the robot) until AMCL answers on
/amcl_pose. AMCL drops a pose that arrives before it is active, hence the repeats."""

import math
import sys

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile


class SetStartPose(Node):

    def __init__(self):
        super().__init__('set_start_pose')
        for name in ('x', 'y', 'yaw'):
            self.declare_parameter(name, 0.0)
        self.done = False
        self._pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 1)
        self.create_subscription(
            PoseWithCovarianceStamped, 'amcl_pose', self._on_pose,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(2.0, self._send)

    def _send(self):
        if self._pub.get_subscription_count() == 0:
            return
        x, y, yaw = (float(self.get_parameter(n).value) for n in ('x', 'y', 'yaw'))
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'                 # stamp 0 = use the latest transform
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.04
        msg.pose.covariance[35] = 0.02
        self._pub.publish(msg)

    def _on_pose(self, msg):
        p = msg.pose.pose.position
        self.get_logger().info(f'AMCL đã định vị robot tại ({p.x:.2f}, {p.y:.2f})')
        self.done = True


def main(args=None):
    rclpy.init(args=args)
    node = SetStartPose()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=1.0)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
