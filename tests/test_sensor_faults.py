"""Unit tests for the ROS 2 sensor fault & dropout relay (`src/sensor_faults/`)."""

from __future__ import annotations

import numpy as np

from src.sensor_faults.fault_models import SensorFaultInjector, get_scenario_fault_config


def test_s3_passthrough_outside_windows_and_drops_inside():
    cfg = get_scenario_fault_config("s3", lidar_drop_window=(110.0, 125.0), imu_drop_window=(195.0, 208.0))
    inj = SensorFaultInjector(cfg, seed=42)

    ranges = np.array([1.2, 2.4, 3.1])
    # Outside dropout -> exact passthrough
    assert inj.corrupt_odom(50.0, 0.26, 0.01) == (0.26, 0.01)
    assert inj.corrupt_imu(50.0, 0.12) == 0.12
    np.testing.assert_array_equal(inj.corrupt_lidar(50.0, ranges), ranges)

    # Inside LiDAR dropout (110–125 s)
    assert inj.corrupt_lidar(115.0, ranges) is None
    assert inj.corrupt_imu(115.0, 0.12) == 0.12

    # Inside IMU dropout (195–208 s)
    assert inj.corrupt_imu(200.0, 0.12) is None
    np.testing.assert_array_equal(inj.corrupt_lidar(200.0, ranges), ranges)


def test_s2_slip_injects_perturbation_only_in_window():
    inj = SensorFaultInjector(get_scenario_fault_config("s2_slip"), seed=7)
    assert inj.corrupt_odom(10.0, 0.26, 0.0) == (0.26, 0.0)
    slipped = inj.corrupt_odom(80.0, 0.26, 0.0)
    assert slipped is not None
    assert slipped != (0.26, 0.0)
