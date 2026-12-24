"""Unit tests for the Member 4 evaluation engine (preprocess, metrics, synthetic, benchmark)."""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import pytest

from src.evaluation.metrics import compute_ate, compute_nees, compute_rpe
from src.evaluation.preprocess import (
    TrajectoryData,
    align_origin_se2,
    align_timestamps,
    load_trajectory_csv,
    save_trajectory_csv,
    wrap_angle,
)
from src.evaluation.rosbag_to_csv import compose_tf_chain_se2, convert_rosbag_to_csv, quat_to_yaw
from src.evaluation.run_benchmark import run_benchmark


def test_wrap_angle_boundary():
    assert math.isclose(float(wrap_angle(np.pi + 0.1)), -np.pi + 0.1, abs_tol=1e-9)
    assert math.isclose(float(wrap_angle(-np.pi - 0.1)), np.pi - 0.1, abs_tol=1e-9)
    assert math.isclose(float(wrap_angle(0.0)), 0.0, abs_tol=1e-9)


def test_quat_to_yaw():
    # +90 deg rotation around Z
    yaw = quat_to_yaw(0.0, 0.0, math.sin(math.pi / 4.0), math.cos(math.pi / 4.0))
    assert math.isclose(yaw, math.pi / 2.0, abs_tol=1e-9)


def test_timestamp_sync_unwraps_yaw_across_pi():
    t_gt = np.array([0.0, 1.0, 2.0])
    poses_gt = np.array(
        [
            [0.0, 0.0, 3.0],
            [1.0, 0.0, -3.0],  # crosses +pi -> -pi smoothly (delta = +0.283 rad)
            [2.0, 0.0, -2.8],
        ]
    )
    gt = TrajectoryData(t_gt, poses_gt, np.zeros((3, 4)))

    t_est = np.array([0.5, 1.5])
    est = TrajectoryData(t_est, np.zeros((2, 3)), np.zeros((2, 4)))
    gt_sync, _ = align_timestamps(gt, est, max_dt=0.6)

    # Halfway between 3.0 and (2*pi - 3.0) = 3.283185 is ~3.14159 (pi), NOT 0.0!
    assert abs(abs(gt_sync.poses[0, 2]) - np.pi) < 0.05
    assert math.isclose(gt_sync.poses[0, 0], 0.5, abs_tol=1e-9)


def test_initial_se2_alignment_world_vs_odom_origin():
    """Member 1's /ground_truth/odom starts at (-13, 0) while /odom starts at (0, 0)."""
    t = np.linspace(0.0, 10.0, 11)
    gt_poses = np.column_stack([-13.0 + t, np.zeros_like(t), np.zeros_like(t)])
    est_poses = np.column_stack([t, np.zeros_like(t), np.zeros_like(t)])

    gt = TrajectoryData(t, gt_poses, np.zeros((11, 4)))
    est = TrajectoryData(t, est_poses, np.zeros((11, 4)))

    aligned, _ = align_origin_se2(gt, est, mode="initial")
    ate = compute_ate(gt, aligned)
    assert ate["rmse"] < 1e-12


def test_umeyama_alignment_recovers_rigid_rotation_and_translation():
    t = np.linspace(0.0, 5.0, 20)
    gt_xy = np.column_stack([t, np.sin(t)])
    gt_yaw = np.zeros_like(t)
    theta = 0.6
    rot = np.array([[np.cos(theta), -np.sin(theta)], [np.sin(theta), np.cos(theta)]])
    est_xy = (gt_xy - np.array([3.0, -2.0])) @ rot
    gt = TrajectoryData(t, np.column_stack([gt_xy, gt_yaw]), np.zeros((20, 4)))
    est = TrajectoryData(t, np.column_stack([est_xy, gt_yaw - theta]), np.zeros((20, 4)))

    aligned, _ = align_origin_se2(gt, est, mode="umeyama")
    ate = compute_ate(gt, aligned)
    assert ate["rmse"] < 1e-9


def test_rpe_constant_drift():
    t = np.arange(0.0, 10.0, 1.0)
    gt = TrajectoryData(t, np.column_stack([t, np.zeros_like(t), np.zeros_like(t)]), np.zeros((10, 4)))
    # 10% scale error -> 0.1 m translational RPE per 1 s step
    est = TrajectoryData(t, np.column_stack([1.1 * t, np.zeros_like(t), np.zeros_like(t)]), np.zeros((10, 4)))
    rpe = compute_rpe(gt, est, delta_steps=1)
    assert math.isclose(rpe["trans_rmse"], 0.1, abs_tol=1e-9)
    assert math.isclose(rpe["rot_rmse_rad"], 0.0, abs_tol=1e-9)


def test_nees_consistent_overconfident_and_unavailable():
    t = np.linspace(0.0, 9.0, 10)
    gt = TrajectoryData(t, np.zeros((10, 3)), np.zeros((10, 4)))

    # 1) Zero covariance -> gracefully unavailable
    est_nocov = TrajectoryData(t, np.ones((10, 3)) * 0.1, np.zeros((10, 4)))
    res_na = compute_nees(gt, est_nocov, dim=2)
    assert res_na["available"] is False
    assert res_na["consistency"] == "N/A"

    # 2) Consistent: error = [0.1, 0.1], cov = diag(0.01, 0.01) -> NEES = 1 + 1 = 2.0
    cov_ok = np.tile([0.01, 0.0, 0.01, 0.01], (10, 1))
    est_ok = TrajectoryData(t, np.tile([0.1, 0.1, 0.0], (10, 1)), cov_ok)
    res_ok = compute_nees(gt, est_ok, dim=2)
    assert res_ok["available"] is True
    assert math.isclose(res_ok["anees"], 2.0, abs_tol=1e-9)
    assert res_ok["consistency"] == "Consistent"

    # 3) Overconfident: error = [1.0, 1.0], cov = diag(0.01, 0.01) -> NEES = 200.0
    est_bad = TrajectoryData(t, np.tile([1.0, 1.0, 0.0], (10, 1)), cov_ok)
    res_bad = compute_nees(gt, est_bad, dim=2)
    assert res_bad["consistency"] == "Overconfident"
    assert res_bad["anees"] > 100.0


def test_csv_roundtrip(tmp_path: Path):
    t = np.array([0.0, 0.5, 1.0])
    traj = TrajectoryData(
        timestamps=t,
        poses=np.array([[1.0, 2.0, 0.5], [1.5, 2.1, 0.6], [2.0, 2.2, 0.7]]),
        covs=np.tile([0.01, 0.001, 0.02, 0.005], (3, 1)),
    )
    csv_path = tmp_path / "sample.csv"
    save_trajectory_csv(csv_path, traj)
    loaded = load_trajectory_csv(csv_path)
    np.testing.assert_allclose(loaded.timestamps, traj.timestamps, atol=1e-6)
    np.testing.assert_allclose(loaded.poses, traj.poses, atol=1e-6)
    np.testing.assert_allclose(loaded.covs, traj.covs, rtol=1e-5)


def test_compose_tf_chain_se2_for_slam_toolbox():
    """Verify map->odom composed with odom->base_footprint reproduces map->base_footprint."""
    # Step 1: map->odom is identity at t=0, then jumps by (+1.0, -0.5, 0.0) at t=2.0 (loop closure)
    m2o = [
        (0.0, 0.0, 0.0, 0.0),
        (2.0, 1.0, -0.5, 0.0),
    ]
    o2b = [
        (0.0, 0.0, 0.0, 0.0),
        (1.0, 2.0, 0.0, 0.0),
        (2.0, 4.0, 0.0, 0.0),
        (3.0, 6.0, 0.0, 0.0),
    ]
    traj = compose_tf_chain_se2(m2o, o2b)
    assert len(traj) == 4
    np.testing.assert_allclose(traj.poses[1], [2.0, 0.0, 0.0], atol=1e-9)
    np.testing.assert_allclose(traj.poses[2], [5.0, -0.5, 0.0], atol=1e-9)
    np.testing.assert_allclose(traj.poses[3], [7.0, -0.5, 0.0], atol=1e-9)


def test_real_ros2_foxy_db3_bag_tf_roundtrip(tmp_path: Path):
    """Write a genuine ROS 2 Foxy .db3 bag (/ground_truth/odom + /tf without /slam/odom) and verify CSV export."""
    from rosbags.rosbag2 import StoragePlugin, Writer
    from rosbags.typesys import Stores, get_typestore

    ts = get_typestore(Stores.ROS2_FOXY)
    Time = ts.types["builtin_interfaces/msg/Time"]
    Header = ts.types["std_msgs/msg/Header"]
    Point = ts.types["geometry_msgs/msg/Point"]
    Quaternion = ts.types["geometry_msgs/msg/Quaternion"]
    Vector3 = ts.types["geometry_msgs/msg/Vector3"]
    Pose = ts.types["geometry_msgs/msg/Pose"]
    PoseWithCovariance = ts.types["geometry_msgs/msg/PoseWithCovariance"]
    Twist = ts.types["geometry_msgs/msg/Twist"]
    TwistWithCovariance = ts.types["geometry_msgs/msg/TwistWithCovariance"]
    Odometry = ts.types["nav_msgs/msg/Odometry"]
    Transform = ts.types["geometry_msgs/msg/Transform"]
    TransformStamped = ts.types["geometry_msgs/msg/TransformStamped"]
    TFMessage = ts.types["tf2_msgs/msg/TFMessage"]

    bag_dir = tmp_path / "foxy_test_bag"
    with Writer(bag_dir, version=8, storage_plugin=StoragePlugin.SQLITE3) as writer:
        c_gt = writer.add_connection("/ground_truth/odom", "nav_msgs/msg/Odometry", typestore=ts)
        c_tf = writer.add_connection("/tf", "tf2_msgs/msg/TFMessage", typestore=ts)

        for k in range(4):
            t_sec = float(k)
            stamp = Time(sec=k, nanosec=0)
            gt_msg = Odometry(
                header=Header(stamp=stamp, frame_id="world"),
                child_frame_id="base_footprint",
                pose=PoseWithCovariance(
                    pose=Pose(
                        position=Point(x=-13.0 + t_sec, y=0.0, z=0.0),
                        orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
                    ),
                    covariance=np.zeros(36, dtype=np.float64),
                ),
                twist=TwistWithCovariance(
                    twist=Twist(linear=Vector3(x=0.0, y=0.0, z=0.0), angular=Vector3(x=0.0, y=0.0, z=0.0)),
                    covariance=np.zeros(36, dtype=np.float64),
                ),
            )
            writer.write(c_gt, k * 10**9, ts.serialize_cdr(gt_msg, "nav_msgs/msg/Odometry"))

            # map -> odom shifts by (+0.5, -0.25) at t>=2; odom -> base_footprint moves along +x
            m2o_x = 0.5 if k >= 2 else 0.0
            m2o_y = -0.25 if k >= 2 else 0.0
            tf_msg = TFMessage(
                transforms=[
                    TransformStamped(
                        header=Header(stamp=stamp, frame_id="map"),
                        child_frame_id="odom",
                        transform=Transform(
                            translation=Vector3(x=m2o_x, y=m2o_y, z=0.0),
                            rotation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
                        ),
                    ),
                    TransformStamped(
                        header=Header(stamp=stamp, frame_id="odom"),
                        child_frame_id="base_footprint",
                        transform=Transform(
                            translation=Vector3(x=t_sec, y=0.0, z=0.0),
                            rotation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
                        ),
                    ),
                ]
            )
            writer.write(c_tf, k * 10**9, ts.serialize_cdr(tf_msg, "tf2_msgs/msg/TFMessage"))

    out_dir = tmp_path / "csv_out"
    written = convert_rosbag_to_csv(bag_dir, out_dir, scenario="s4", slam_method_key="slam")
    assert "gt" in written and "slam" in written

    gt_loaded = load_trajectory_csv(written["gt"])
    slam_loaded = load_trajectory_csv(written["slam"])
    assert len(gt_loaded) == 4 and len(slam_loaded) == 4
    np.testing.assert_allclose(gt_loaded.poses[0], [-13.0, 0.0, 0.0], atol=1e-6)
    np.testing.assert_allclose(slam_loaded.poses[2], [2.5, -0.25, 0.0], atol=1e-6)
    np.testing.assert_allclose(slam_loaded.poses[3], [3.5, -0.25, 0.0], atol=1e-6)


def test_end_to_end_benchmark_synthetic(tmp_path: Path):
    results = run_benchmark(
        config_path=Path("src/evaluation/config.yaml"),
        data_dir=tmp_path / "data",
        figures_dir=tmp_path / "figures",
        summary_md=tmp_path / "results_summary.md",
        summary_json=tmp_path / "results_summary.json",
        generate_synthetic=True,
        seed=42,
        selected_scenarios=["s1", "s4"],
    )
    assert len(results) == 2
    assert (tmp_path / "figures" / "s4_f6_false_loop_closure.png").exists()
    assert (tmp_path / "figures" / "s1_trajectory_2d.png").exists()
