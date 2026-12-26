"""Compare visual mesh coordinates with the corresponding SDF collision volumes."""

import math
import unittest
from pathlib import Path
from xml.etree import ElementTree as ET

MODEL = Path(__file__).resolve().parents[1] / 'models/waffle_pi'


def points(name):
    dae = ET.parse(MODEL / (name + '.dae'))
    values = iter(map(float, dae.find(".//{*}float_array[@id='xyz']").text.split()))
    return zip(values, values, values)


class VisualBoundsTest(unittest.TestCase):
    def test_body(self):
        for x, y, z in points('chassis'):
            self.assertLessEqual(abs(x+.064), .1325)
            self.assertLessEqual(abs(y), .1325)
            self.assertTrue(.0035 <= z <= .0925)

    def test_lidar(self):
        for x, y, z in points('scanner'):
            self.assertLessEqual(math.hypot(x+.052, y), .0508)
            self.assertTrue(.0835 <= z <= .1385)
            self.assertGreater(abs(z-.121), .006)

    def test_wheels(self):
        for x, y, z in points('wheel'):
            self.assertLessEqual(math.hypot(x, y), .03301)
            self.assertLessEqual(abs(z), .009)
