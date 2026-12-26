import math

import numpy as np
import pytest

from gnss_denied_fusion.ekf import (OMEGA, THETA, V, X, Y, Ekf, motion_jacobian,
                                    motion_model)


def test_straight_line():
    s = motion_model(np.array([1., 2., math.pi/2, .5, 0.]), 2.0)
    assert s == pytest.approx([1, 3, math.pi/2, .5, 0])


def test_full_circle_returns_to_start():
    s = np.array([0., 0., 0., .2, .5])
    steps = 1000
    for _ in range(steps):
        s = motion_model(s, 2*math.pi/.5/steps)
    assert s[:3] == pytest.approx([0, 0, 0], abs=1e-6)


@pytest.mark.parametrize('state', [
    [0, 0, 0, 0, 0], [1, -2, .7, .26, .65], [3, 1, -2.5, -.2, -.6]])
def test_jacobian_matches_numerical_derivative(state):
    # Elle türetilen Jacobian, merkezi farkla hesaplanan türevle aynı olmalı.
    state, dt, eps = np.array(state, dtype=float), .05, 1e-6
    numeric = np.zeros((5, 5))
    for i in range(5):
        d = np.zeros(5)
        d[i] = eps
        numeric[:, i] = (motion_model(state+d, dt)-motion_model(state-d, dt))/(2*eps)
    assert motion_jacobian(state, dt) == pytest.approx(numeric, abs=1e-8)


def drive(ekf, seconds, v, omega, wheel_omega, gyro=True):
    """200 Hz jiroskop, yaklaşık 29 Hz tekerlek (her 7 adımda bir)."""
    for i in range(int(seconds*200)):
        ekf.predict(.005)
        if gyro:
            ekf.update_gyro(omega, 4e-8)
        if i % 7 == 0:
            ekf.update_wheel(v, wheel_omega, 1e-5, 1e-3)


def test_gyro_wins_over_slipping_wheels():
    ekf = Ekf()
    drive(ekf, 2, 0., .6, .6*1.055)
    assert ekf.state[THETA] == pytest.approx(1.2, abs=.005)


def test_wheel_heading_takes_over_without_imu():
    ekf = Ekf()
    drive(ekf, 2, 0., 0., .6, gyro=False)
    assert ekf.state[THETA] == pytest.approx(1.2, abs=.03)


def test_covariance_stays_symmetric_positive_and_grows_sideways():
    ekf = Ekf()
    drive(ekf, 60, .26, 0., 0.)
    assert ekf.state[X] == pytest.approx(15.6, abs=.05)
    assert np.allclose(ekf.P, ekf.P.T, atol=1e-12)
    assert np.linalg.eigvalsh(ekf.P).min() > 0
    # Yönelim belirsizliği gidiş yönüne dik konuma geçer.
    assert ekf.P[Y, Y] > ekf.P[X, X]
    # Ölçülen hızların belirsizliği ise sınırlı kalır.
    assert ekf.P[V, V] < 1e-3 and ekf.P[OMEGA, OMEGA] < 1e-3


def test_heading_wraps():
    ekf = Ekf()
    drive(ekf, 6, 0., .6, .6)
    assert ekf.state[THETA] == pytest.approx(3.6-2*math.pi, abs=.005)


def test_long_gap_is_split_into_steps():
    ekf = Ekf()
    ekf.state[:] = [0, 0, 0, .2, .5]
    ekf.predict(2.0)
    # Yay üzerinde kesin çözüm: R = v/ω
    assert ekf.state[:3] == pytest.approx([.4*math.sin(1), .4*(1-math.cos(1)), 1], abs=1e-4)


def test_invalid_process_noise_is_rejected():
    for q in ([1, 1, 1], [1, 1, 1, 1, -1], [1, 1, 1, 1, math.nan]):
        with pytest.raises(ValueError):
            Ekf(q)
