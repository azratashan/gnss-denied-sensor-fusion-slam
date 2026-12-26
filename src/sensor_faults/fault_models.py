"""Sensor dropout and fault injection models for ROS 2 Foxy live relay and offline tests.

Follows Member 1's integration rule:
  - Never modifies original `/odom`, `/imu`, `/scan`, or `/ground_truth/odom` publishers.
  - Relays messages onto `/faulted/odom`, `/faulted/imu`, `/faulted/scan`.
  - In live Gazebo dropout mode (`s3`), passes healthy Gazebo sensor streams through
    unchanged outside the configured fault windows so Gazebo's native noise profiles
    (`normal` / `high_noise`) are not double-corrupted.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np


@dataclass
class FaultWindow:
    """Time window [start, end] in simulation seconds relative to node start."""

    start: float
    end: float
    sensor: str  # "odom", "imu", "lidar"
    kind: str    # "dropout", "wheel_slip", "high_noise"
    v_bias: float = 0.0
    v_std: float = 0.0
    omega_bias: float = 0.0
    omega_std: float = 0.0

    def active(self, t: float) -> bool:
        return self.start <= t <= self.end


@dataclass
class FaultConfig:
    """Fault injection configuration for a live ROS 2 relay or offline run."""

    name: str
    passthrough_base: bool = True
    odom_v_scale: float = 1.0
    odom_v_std: float = 0.0
    odom_omega_std: float = 0.0
    odom_turn_scrub: float = 0.0
    imu_gyro_bias_init: float = 0.0
    imu_gyro_bias_rw_std: float = 0.0
    imu_gyro_noise_std: float = 0.0
    lidar_range_std: float = 0.0
    windows: List[FaultWindow] = field(default_factory=list)


class SensorFaultInjector:
    """Deterministic sensor fault/dropout engine for `/faulted/...` relay and offline tests."""

    def __init__(self, config: FaultConfig, seed: int = 42) -> None:
        self.config = config
        self.rng = np.random.default_rng(seed)
        self.gyro_bias = float(config.imu_gyro_bias_init)
        self._last_imu_t: Optional[float] = None

    def corrupt_odom(self, t: float, v: float, omega: float) -> Optional[Tuple[float, float]]:
        """Drop or perturb odometry twist (v, omega)."""
        for w in self.config.windows:
            if w.sensor == "odom" and w.active(t) and w.kind == "dropout":
                return None

        if self.config.passthrough_base:
            v_out, w_out = float(v), float(omega)
        else:
            v_out = v * self.config.odom_v_scale + float(self.rng.normal(0.0, self.config.odom_v_std))
            w_out = omega * (1.0 + self.config.odom_turn_scrub) + float(
                self.rng.normal(0.0, self.config.odom_omega_std)
            )

        for w in self.config.windows:
            if w.sensor == "odom" and w.active(t) and w.kind == "wheel_slip":
                v_out += w.v_bias + float(self.rng.normal(0.0, w.v_std))
                w_out += w.omega_bias + float(self.rng.normal(0.0, w.omega_std))

        return v_out, w_out

    def corrupt_imu(self, t: float, omega_z: float) -> Optional[float]:
        """Drop or perturb IMU z-axis angular velocity."""
        for w in self.config.windows:
            if w.sensor == "imu" and w.active(t) and w.kind == "dropout":
                self._last_imu_t = t
                return None

        if self.config.passthrough_base:
            out = float(omega_z)
        else:
            if self._last_imu_t is not None and t > self._last_imu_t and self.config.imu_gyro_bias_rw_std > 0.0:
                dt = t - self._last_imu_t
                self.gyro_bias += float(
                    self.rng.normal(0.0, self.config.imu_gyro_bias_rw_std * np.sqrt(dt))
                )
            out = float(omega_z + self.gyro_bias + self.rng.normal(0.0, self.config.imu_gyro_noise_std))

        self._last_imu_t = t
        for w in self.config.windows:
            if w.sensor == "imu" and w.active(t) and w.kind == "high_noise":
                out += w.omega_bias + float(self.rng.normal(0.0, w.omega_std))
        return out

    def corrupt_lidar(self, t: float, ranges: np.ndarray, max_range: float = 3.5) -> Optional[np.ndarray]:
        """Drop or perturb 2D LiDAR scan ranges."""
        for w in self.config.windows:
            if w.sensor == "lidar" and w.active(t) and w.kind == "dropout":
                return None

        arr = np.asarray(ranges, dtype=np.float64)
        if self.config.passthrough_base or self.config.lidar_range_std <= 0.0:
            return arr
        noisy = arr + self.rng.normal(0.0, self.config.lidar_range_std, size=len(arr))
        return np.clip(noisy, 0.12, max_range)


def get_scenario_fault_config(
    scenario_id: str,
    lidar_drop_window: Tuple[float, float] = (110.0, 125.0),
    imu_drop_window: Tuple[float, float] = (195.0, 208.0),
) -> FaultConfig:
    """Return preset fault configuration for live Gazebo relay (s1, s2_slip, s3, s4)."""
    sc = scenario_id.lower()
    if sc in ("s1", "s4", "passthrough"):
        return FaultConfig(name=sc, passthrough_base=True, windows=[])
    if sc in ("s2", "s2_slip"):
        return FaultConfig(
            name=sc,
            passthrough_base=True,
            windows=[
                FaultWindow(
                    start=65.0, end=95.0, sensor="odom", kind="wheel_slip",
                    v_bias=0.06, v_std=0.04, omega_bias=0.012, omega_std=0.025,
                ),
                FaultWindow(
                    start=175.0, end=205.0, sensor="odom", kind="wheel_slip",
                    v_bias=-0.05, v_std=0.04, omega_bias=-0.015, omega_std=0.030,
                ),
            ],
        )
    if sc == "s3":
        windows: List[FaultWindow] = []
        if lidar_drop_window[1] > lidar_drop_window[0]:
            windows.append(
                FaultWindow(start=lidar_drop_window[0], end=lidar_drop_window[1], sensor="lidar", kind="dropout")
            )
        if imu_drop_window[1] > imu_drop_window[0]:
            windows.append(
                FaultWindow(start=imu_drop_window[0], end=imu_drop_window[1], sensor="imu", kind="dropout")
            )
        return FaultConfig(name="s3", passthrough_base=True, windows=windows)
    raise ValueError(f"Unknown scenario_id: {scenario_id!r}. Expected s1, s2, s3, or s4.")
