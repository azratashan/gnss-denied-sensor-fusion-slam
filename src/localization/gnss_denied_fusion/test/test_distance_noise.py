import math

import numpy as np
import pytest

from gnss_denied_fusion.ekf import THETA, V, Ekf
from gnss_denied_fusion.ukf import Ukf

BOTH = pytest.mark.parametrize('kind', [Ekf, Ukf])


def drive(kind, k, heading=0., speed=.26, seconds=100):
    f = kind(q=[0]*5, distance_noise=k)
    f.state[THETA], f.state[V] = heading, speed
    f.P = np.eye(5)*1e-12
    for _ in range(int(seconds*20)):
        f.predict(.05)
    return f


@BOTH
def test_disabled_by_default(kind):
    assert kind().distance_noise == 0


@BOTH
@pytest.mark.parametrize('speed', [.26, -.26])
def test_variance_grows_with_distance_along_heading_only(kind, speed):
    heading = .7
    P = drive(kind, .01, heading, speed).P[:2, :2]
    along = np.array([math.cos(heading), math.sin(heading)])
    across = np.array([-along[1], along[0]])
    assert along @ P @ along == pytest.approx(.01*26, rel=1e-3)
    # Başlangıçtaki 1e-12 ω varyansı yana (v·t²/2)²·1e-12 ≈ 1,7e-6 m² taşır; mesafe
    # terimi buna bir şey eklememeli.
    assert across @ P @ across < 5e-6


@BOTH
def test_no_growth_while_stationary(kind):
    assert drive(kind, .01, speed=0.).P[0, 0] < 1e-6


@BOTH
def test_estimate_is_unchanged(kind):
    assert drive(kind, .01).state == pytest.approx(drive(kind, 0.).state, abs=1e-9)


@BOTH
def test_invalid_value_is_rejected(kind):
    for bad in (-1., math.nan, math.inf):
        with pytest.raises(ValueError):
            kind(distance_noise=bad)
