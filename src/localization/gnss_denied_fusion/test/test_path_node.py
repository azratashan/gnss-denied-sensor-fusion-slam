import math

import pytest

from gnss_denied_fusion.path_node import Trail


def test_ground_truth_starts_at_origin_and_keeps_shape():
    trail = Trail(.05, align=True)
    trail.add(-13, 0, 0)
    trail.add(-10, 2, 0)
    assert trail.line() == [pytest.approx((0, 0)), pytest.approx((3, 2))]


def test_alignment_removes_initial_heading():
    trail = Trail(.05, align=True)
    trail.add(-13, 0, math.pi/2)
    trail.add(-13, 2, math.pi/2)
    assert trail.line()[-1] == pytest.approx((2, 0))


def test_estimates_are_not_shifted():
    trail = Trail(.05)
    trail.add(1, 2, .3)
    assert trail.line() == [(1, 2)]


def test_thinning_keeps_tip_at_latest_pose():
    trail = Trail(.05)
    for i in range(12):
        trail.add(i*.01, 0, 0)
    assert len(trail.points) == 3
    assert trail.line()[-1] == pytest.approx((.11, 0))
    assert Trail(.05).line() == []
