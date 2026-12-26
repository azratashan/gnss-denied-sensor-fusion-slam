import math

import pytest

from gnss_denied_fusion.closure_report import closure, relative


def test_relative_removes_start_offset_and_heading():
    x, y, yaw = relative((-13, 0, math.pi/2), (-13, 2, math.pi))
    assert (x, y, yaw) == pytest.approx((2, 0, math.pi/2))


def test_perfect_estimate_has_zero_error_even_if_loop_is_open():
    truth = [(-13, 0, 0), (-13, .2, .1)]
    back, error, yaw = closure([(0, 0, 0), (0, .2, .1)], truth)
    assert (back, error, yaw) == pytest.approx((.2, 0, 0))


def test_returning_to_start_is_not_zero_error_when_robot_did_not():
    truth = [(-13, 0, 0), (-13, .2, 0)]
    back, error, _ = closure([(0, 0, 0), (0, 0, 0)], truth)
    assert (back, error) == pytest.approx((0, .2))


def test_yaw_error_wraps():
    truth = [(0, 0, 0), (0, 0, 3.1)]
    assert closure([(0, 0, 0), (0, 0, -3.1)], truth)[2] == pytest.approx(2*math.pi-6.2)
