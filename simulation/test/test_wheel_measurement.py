"""Check the common distance-scale error applied to encoder odometry."""

import unittest
from unittest.mock import Mock

from nav_msgs.msg import Odometry

from gnss_denied_simulation.wheel_measurement import WheelMeasurement


class WheelMeasurementTest(unittest.TestCase):
    def test_scale_is_applied_once(self):
        node = object.__new__(WheelMeasurement)
        node.scale, node.tf, node.output = 1.02, None, Mock()
        msg = Odometry()
        msg.pose.pose.position.x, msg.pose.pose.position.y = 10., -5.
        msg.pose.pose.orientation.w = 1.
        msg.twist.twist.linear.x = .2
        msg.twist.twist.angular.z = .3
        msg.pose.covariance[0] = msg.pose.covariance[35] = 1.
        node.measure(msg)
        out = node.output.publish.call_args[0][0]
        self.assertAlmostEqual(out.pose.pose.position.x, 10.2)
        self.assertAlmostEqual(out.pose.pose.position.y, -5.1)
        self.assertAlmostEqual(out.twist.twist.linear.x, .204)
        self.assertEqual(out.twist.twist.angular.z, .3)
        self.assertEqual(out.pose.pose.orientation.w, 1.)
        self.assertAlmostEqual(out.pose.covariance[0], 1.02**2)
        self.assertEqual(out.pose.covariance[35], 1.)


if __name__ == '__main__':
    unittest.main()
