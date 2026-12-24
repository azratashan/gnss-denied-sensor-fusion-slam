import math

import numpy as np
import pytest

from gnss_denied_fusion.ekf import THETA, X, Y, Ekf
from gnss_denied_fusion.ukf import Ukf, sigma_points, sigma_weights


def random_covariance():
    A = np.random.default_rng(1).normal(size=(5, 5))
    return A @ A.T * .01


@pytest.mark.parametrize('params', [(1, 2, 0), (.5, 2, 1), (1e-3, 2, 0)])
def test_sigma_points_reproduce_mean_and_covariance(params):
    state, P = np.array([1., -2, .3, .2, .1]), random_covariance()
    spread, wm, wc = sigma_weights(*params)
    points = sigma_points(state, P, spread)
    assert points.shape == (11, 5)
    assert wm.sum() == pytest.approx(1)
    assert wm @ points == pytest.approx(state, abs=1e-6)
    d = points - state
    assert (d.T*wc) @ d == pytest.approx(P, abs=1e-9)


def test_default_weights_are_not_negative():
    _, wm, wc = sigma_weights()
    assert wm == pytest.approx([0]+[.1]*10) and wc == pytest.approx([2]+[.1]*10)


def test_update_equals_ekf_for_linear_measurement():
    ekf, ukf = Ekf(), Ukf()
    for f in (ekf, ukf):
        f.state[:] = [1, 2, .3, .2, .1]
        f.P = random_covariance()
        f.update_wheel(.25, .12, 1e-3, 1e-3)
        f.update_gyro(.11, 1e-4)
    assert ukf.state == pytest.approx(ekf.state, abs=1e-10)
    assert ukf.P == pytest.approx(ekf.P, abs=1e-10)


def drive(f, seconds, v, omega):
    for i in range(int(seconds*200)):
        f.predict(.005)
        f.update_gyro(omega, 4e-8)
        if i % 7 == 0:
            f.update_wheel(v, omega, 1e-5, 1e-3)


def test_matches_ekf_when_uncertainty_is_small():
    ekf, ukf = Ekf(), Ukf()
    for f in (ekf, ukf):
        drive(f, 20, .26, .2)
    assert ukf.state == pytest.approx(ekf.state, abs=2e-3)
    assert np.allclose(ukf.P, ukf.P.T) and np.linalg.eigvalsh(ukf.P).min() > 0


def test_heading_mean_across_pi():
    ukf = Ukf()
    ukf.state[THETA] = math.pi - .01
    ukf.P[THETA, THETA] = .04
    ukf.predict(.01)
    assert abs(ukf.state[THETA]) == pytest.approx(math.pi-.01, abs=1e-6)
    assert ukf.P[THETA, THETA] == pytest.approx(.04, abs=1e-4)


def test_uncertain_heading_shortens_expected_travel():
    # Gerçek beklenen değer: E[cos θ] = exp(-σ²/2). EKF bunu göremez (her zaman 1).
    sigma, ekf, ukf = .5, Ekf(), Ukf()
    for f in (ekf, ukf):
        f.state[3] = 1.0
        f.P[THETA, THETA] = sigma**2
        f.predict(.05)
    truth = .05*math.exp(-sigma**2/2)
    assert ekf.state[X] == pytest.approx(.05)
    assert ukf.state[X] == pytest.approx(truth, rel=.01)
    assert ukf.state[Y] == pytest.approx(0, abs=1e-12)


def test_invalid_parameters_are_rejected():
    for bad in ((0, 2, 0), (1, 2, -5), (math.nan, 2, 0)):
        with pytest.raises(ValueError):
            sigma_weights(*bad)
    with pytest.raises(ValueError):
        Ukf([1, 1, 1])
