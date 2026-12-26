"""Apply a common distance calibration error to planar encoder odometry."""

import os
import signal
import threading

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class WheelMeasurement(Node):
    def __init__(self):
        super().__init__('wheel_measurement')
        self.scale = 1.0 + self.declare_parameter('bias', 0.0).value
        self.tf = (TransformBroadcaster(self)
                   if self.declare_parameter('publish_tf', True).value else None)
        self.output = self.create_publisher(Odometry, '/odom', 10)
        self.create_subscription(Odometry, '/encoder/odom', self.measure, 10)

    def measure(self, msg):
        # Both translation and linear speed use the same fractional bias.
        # Heading is measured independently and remains unchanged.
        pose = msg.pose.pose
        pose.position.x *= self.scale
        pose.position.y *= self.scale
        msg.twist.twist.linear.x *= self.scale
        msg.twist.twist.linear.y *= self.scale
        for data in (msg.pose, msg.twist):
            for i in range(36):
                data.covariance[i] *= self.scale ** (int(i//6 < 2) + int(i%6 < 2))
        self.output.publish(msg)
        if self.tf:
            tf = TransformStamped()
            tf.header, tf.child_frame_id = msg.header, msg.child_frame_id
            tf.transform.translation.x = pose.position.x
            tf.transform.translation.y = pose.position.y
            tf.transform.translation.z = pose.position.z
            tf.transform.rotation = pose.orientation
            self.tf.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    node = WheelMeasurement()
    stopping = []
    for name in ('SIGINT', 'SIGTERM'):
        signal.signal(getattr(signal, name), lambda *_: stopping.append(True))
    try:
        # A bounded wait lets Python handle signals even after /clock and
        # /encoder/odom stop because Gazebo exited first (Foxy rclpy.spin hangs).
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=.5)
    finally:
        # Launch escalates to SIGTERM after 5 s; never hang in cleanup.
        killer = threading.Timer(3., os._exit, args=(0,))
        killer.daemon = True
        killer.start()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        killer.cancel()
