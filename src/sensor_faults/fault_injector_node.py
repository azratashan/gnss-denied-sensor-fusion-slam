"""ROS 2 Foxy sensor fault & dropout relay node (/odom, /imu, /scan -> /faulted/...).

Designed for direct integration with:
  - Member 1 (Sudem): `gnss_denied_simulation` (never alters original sensor publishers)
  - Member 2 (Azra):  `gnss_denied_fusion` (`odom_topic:=/faulted/odom imu_topic:=/faulted/imu`)
  - Member 3 (Zeynep): `gnss_denied_slam` (`-r /scan:=/faulted/scan`)

Example usage inside Docker (`docker/run.sh exec ...`):
  ros2 run gnss_denied_faults fault_injector --ros-args -p scenario:=s3
  ros2 run gnss_denied_faults fault_injector --ros-args -p scenario:=s3 \
      -p lidar_drop_start:=110.0 -p lidar_drop_end:=125.0 \
      -p imu_drop_start:=195.0 -p imu_drop_end:=208.0
"""

from __future__ import annotations

import numpy as np

from .fault_models import SensorFaultInjector, get_scenario_fault_config


def main(args=None) -> None:
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu, LaserScan

    class SensorFaultNode(Node):
        def __init__(self) -> None:
            super().__init__("sensor_fault_injector")
            self.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])

            scenario = str(self.declare_parameter("scenario", "s3").value)
            seed = int(self.declare_parameter("seed", 42).value)
            lidar_start = float(self.declare_parameter("lidar_drop_start", 110.0).value)
            lidar_end = float(self.declare_parameter("lidar_drop_end", 125.0).value)
            imu_start = float(self.declare_parameter("imu_drop_start", 195.0).value)
            imu_end = float(self.declare_parameter("imu_drop_end", 208.0).value)

            cfg = get_scenario_fault_config(
                scenario,
                lidar_drop_window=(lidar_start, lidar_end),
                imu_drop_window=(imu_start, imu_end),
            )
            self.injector = SensorFaultInjector(cfg, seed=seed)
            self._t0: float | None = None

            self.pub_odom = self.create_publisher(Odometry, "/faulted/odom", 10)
            self.pub_imu = self.create_publisher(Imu, "/faulted/imu", 10)
            self.pub_scan = self.create_publisher(LaserScan, "/faulted/scan", 10)

            self.create_subscription(Odometry, "/odom", self._on_odom, qos_profile_sensor_data)
            self.create_subscription(Imu, "/imu", self._on_imu, qos_profile_sensor_data)
            self.create_subscription(LaserScan, "/scan", self._on_scan, qos_profile_sensor_data)

            self.get_logger().info(
                f"SensorFaultNode active: scenario={scenario}, "
                f"lidar_drop=[{lidar_start:.1f}, {lidar_end:.1f}]s, "
                f"imu_drop=[{imu_start:.1f}, {imu_end:.1f}]s"
            )

        def _rel_time(self, stamp) -> float:
            t = float(stamp.sec) + float(stamp.nanosec) * 1e-9
            if self._t0 is None:
                self._t0 = t
            return t - self._t0

        def _on_odom(self, msg: Odometry) -> None:
            t = self._rel_time(msg.header.stamp)
            res = self.injector.corrupt_odom(t, msg.twist.twist.linear.x, msg.twist.twist.angular.z)
            if res is None:
                return
            msg.twist.twist.linear.x, msg.twist.twist.angular.z = res
            self.pub_odom.publish(msg)

        def _on_imu(self, msg: Imu) -> None:
            t = self._rel_time(msg.header.stamp)
            res = self.injector.corrupt_imu(t, msg.angular_velocity.z)
            if res is None:
                return
            msg.angular_velocity.z = res
            msg.orientation_covariance[0] = -1.0
            self.pub_imu.publish(msg)

        def _on_scan(self, msg: LaserScan) -> None:
            t = self._rel_time(msg.header.stamp)
            arr = np.asarray(msg.ranges, dtype=np.float64)
            corrupted = self.injector.corrupt_lidar(t, arr, max_range=float(msg.range_max))
            if corrupted is None:
                return
            if not self.injector.config.passthrough_base:
                msg.ranges = corrupted.astype(np.float32).tolist()
            self.pub_scan.publish(msg)

    rclpy.init(args=args)
    node = SensorFaultNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
