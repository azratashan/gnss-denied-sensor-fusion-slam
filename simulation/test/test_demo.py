"""Exercise stop conditions without connecting to Gazebo."""

import math
import time
import unittest
from unittest.mock import patch

from sensor_msgs.msg import LaserScan

from gnss_denied_simulation.demo import Demo, wrap


class DemoSafetyTest(unittest.TestCase):
    def setUp(self):
        self.node = object.__new__(Demo)
        self.node.active = True
        self.node.now = lambda: 10.
        self.node.count_publishers = lambda topic: 1
        self.node.last_clock = (10., time.monotonic())
        self.node.samples = {'odom': (10., time.monotonic())}
        self.scan = LaserScan()
        self.scan.angle_increment = math.pi/180
        self.scan.header.stamp.sec = 10
        self.scan.range_min = .12
        self.scan.ranges = [math.inf]*360
        self.node.scan(self.scan)

    def check(self):
        with patch('rclpy.spin_once'):
            return self.node.step()

    def test_forward_sector_wraps(self):
        self.assertEqual(self.check(), 10.)
        self.scan.ranges[355] = .5
        self.node.scan(self.scan)
        with self.assertRaisesRegex(RuntimeError, 'Ön engel'):
            self.check()

    def test_near_side(self):
        self.scan.ranges[90] = .30
        self.node.scan(self.scan)
        with self.assertRaisesRegex(RuntimeError, 'Çevre'):
            self.check()

    def test_missing_data(self):
        for topic in ('odom', 'scan'):
            self.node.samples[topic] = (10., time.monotonic()-1)
            with self.assertRaisesRegex(RuntimeError, topic):
                self.check()
            self.node.samples[topic] = (10., time.monotonic())

    def test_clock_stall(self):
        self.node.last_clock = (10., time.monotonic()-1)
        with self.assertRaisesRegex(RuntimeError, 'saat'):
            self.check()

    def test_competing_publisher(self):
        self.node.count_publishers = lambda topic: 2
        with self.assertRaisesRegex(RuntimeError, 'cmd_vel'):
            self.check()

    def test_wrap(self):
        self.assertAlmostEqual(wrap(-2*math.pi+.1), .1)
