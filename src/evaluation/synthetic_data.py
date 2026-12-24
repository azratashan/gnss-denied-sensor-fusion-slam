"""Deterministic synthetic trajectory generator matching Member 1's Gazebo warehouse.

Generates realistic S1–S4 benchmark datasets along the exact 59.2 m closed loop of
`simulation/gnss_denied_simulation/demo.py` (`ROUTES['loop']`):
  - World start pose: (-13.0, 0.0, 0.0) in `world` frame (/ground_truth/odom)
  - Local estimator start pose: (0.0, 0.0, 0.0) in `odom` frame (/odom, EKF, UKF, SLAM)
  - Segments: drive 26 m (+x, y=0) -> turn +90° -> drive 3.6 m (+y) -> turn +90°
              -> drive 26 m (-x, y=3.6) -> turn +90° -> drive 3.6 m (-y) -> turn +90°

This allows end-to-end validation of the Member 4 evaluation pipeline, metrics,
plots, and failure analysis before ROS 2 bags from Members 2 & 3 are available.
"""

from __future__ import annotations

import argparse
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np

from .preprocess import TrajectoryData, save_trajectory_csv, wrap_angle

LOOP_SEGMENTS: List[Tuple[str, float]] = [
    ("drive", 26.0),
    ("turn", np.pi / 2.0),
    ("drive", 3.6),
    ("turn", np.pi / 2.0),
    ("drive", 26.0),
    ("turn", np.pi / 2.0),
    ("drive", 3.6),
    ("turn", np.pi / 2.0),
]


def _generate_ground_truth_loop(
    dt: float = 0.1,
    linear_speed: float = 0.24,
    angular_speed: float = 0.45,
    start_pose: Tuple[float, float, float] = (-13.0, 0.0, 0.0),
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Generate kinematic ground truth (t, poses [N,3], v [N], omega [N]) on the warehouse loop."""
    x, y, yaw = start_pose
    times = [0.0]
    poses = [[x, y, yaw]]
    v_list = [0.0]
    w_list = [0.0]

    t = 0.0
    for kind, amount in LOOP_SEGMENTS:
        if kind == "drive":
            duration = amount / linear_speed
            n_steps = max(1, int(round(duration / dt)))
            v = amount / (n_steps * dt)
            for _ in range(n_steps):
                t += dt
                x += v * np.cos(yaw) * dt
                y += v * np.sin(yaw) * dt
                times.append(t)
                poses.append([x, y, float(wrap_angle(yaw))])
                v_list.append(v)
                w_list.append(0.0)
        else:
            duration = abs(amount) / angular_speed
            n_steps = max(1, int(round(duration / dt)))
            w = amount / (n_steps * dt)
            for _ in range(n_steps):
                t += dt
                yaw = float(wrap_angle(yaw + w * dt))
                times.append(t)
                poses.append([x, y, yaw])
                v_list.append(0.0)
                w_list.append(w)

    return (
        np.asarray(times, dtype=np.float64),
        np.asarray(poses, dtype=np.float64),
        np.asarray(v_list, dtype=np.float64),
        np.asarray(w_list, dtype=np.float64),
    )


def _integrate_noisy_motion(
    t: np.ndarray,
    v_true: np.ndarray,
    w_true: np.ndarray,
    rng: np.random.Generator,
    v_scale: float,
    v_noise_std: float,
    w_bias: float,
    w_noise_std: float,
    turn_scrub: float,
    slip_windows: List[Tuple[float, float, float, float]] | None = None,
    cov_init: Tuple[float, float] = (0.005, 0.001),
    cov_growth_xy: float = 0.0015,
    cov_growth_yaw: float = 0.0002,
    publish_cov: bool = True,
    cov_underestimate_factor: float = 1.0,
) -> TrajectoryData:
    """Integrate dead-reckoning / filtered motion in the local `odom` frame starting at (0, 0, 0)."""
    n = len(t)
    dt = np.diff(t, prepend=t[0])
    dt[0] = 0.0

    poses = np.zeros((n, 3), dtype=np.float64)
    covs = np.zeros((n, 4), dtype=np.float64)

    x, y, yaw = 0.0, 0.0, 0.0
    var_x, var_y, var_yaw = cov_init[0], cov_init[0], cov_init[1]

    for k in range(1, n):
        dti = dt[k]
        v_meas = v_true[k] * v_scale + rng.normal(0.0, v_noise_std)
        w_meas = w_true[k] * (1.0 + turn_scrub) + w_bias + rng.normal(0.0, w_noise_std)

        extra_var_xy = 0.0
        extra_var_yaw = 0.0
        for w_start, w_end, v_slip_bias, w_slip_std in slip_windows or []:
            if w_start <= t[k] <= w_end:
                v_meas += v_slip_bias + rng.normal(0.0, 0.05)
                w_meas += rng.normal(0.0, w_slip_std)
                extra_var_xy = 0.008 * dti
                extra_var_yaw = 0.002 * dti

        yaw = float(wrap_angle(yaw + w_meas * dti))
        x += v_meas * np.cos(yaw) * dti
        y += v_meas * np.sin(yaw) * dti
        poses[k] = [x, y, yaw]

        if publish_cov:
            step_dist = abs(v_true[k]) * dti + 0.05 * dti
            var_x += (cov_growth_xy * step_dist + extra_var_xy) * cov_underestimate_factor
            var_y += (cov_growth_xy * step_dist + extra_var_xy) * cov_underestimate_factor
            var_yaw += (cov_growth_yaw * (abs(w_true[k]) * dti + 0.05 * dti) + extra_var_yaw) * cov_underestimate_factor
            cov_xy = 0.12 * np.sqrt(var_x * var_y) * np.sin(2.0 * yaw)
            covs[k] = [var_x, cov_xy, var_y, var_yaw]

    if publish_cov:
        covs[0] = [cov_init[0], 0.0, cov_init[0], cov_init[1]]

    return TrajectoryData(timestamps=t.copy(), poses=poses, covs=covs)


def _generate_slam_trajectory(
    t: np.ndarray,
    gt_poses: np.ndarray,
    rng: np.random.Generator,
    drift_rate: float,
    meas_noise_xy: float,
    meas_noise_yaw: float,
    dropout_window: Tuple[float, float] | None = None,
    corridor_degen_window: Tuple[float, float] | None = None,
    loop_closure_time: float | None = None,
    false_loop_closure_time: float | None = None,
) -> TrajectoryData:
    """Generate a Factor Graph SLAM trajectory in the local frame starting at (0, 0, 0)."""
    n = len(t)
    dt = np.diff(t, prepend=t[0])
    dt[0] = 0.0

    # Express GT in local frame starting at (0, 0, 0)
    gt_local = gt_poses.copy()
    gt_local[:, 0] -= gt_poses[0, 0]
    gt_local[:, 1] -= gt_poses[0, 1]
    gt_local[:, 2] = wrap_angle(gt_poses[:, 2] - gt_poses[0, 2])

    poses = np.zeros((n, 3), dtype=np.float64)
    covs = np.zeros((n, 4), dtype=np.float64)

    drift_x, drift_y, drift_yaw = 0.0, 0.0, 0.0
    var_x, var_y, var_yaw = 0.008, 0.008, 0.0015
    lc_applied = False
    flc_applied = False

    for k in range(1, n):
        dti = dt[k]
        in_dropout = dropout_window is not None and dropout_window[0] <= t[k] <= dropout_window[1]
        in_degen = corridor_degen_window is not None and corridor_degen_window[0] <= t[k] <= corridor_degen_window[1]

        if in_dropout:
            # Dead reckoning during LiDAR dropout
            drift_x += rng.normal(0.018, 0.015) * dti
            drift_y += rng.normal(-0.012, 0.015) * dti
            drift_yaw += rng.normal(0.003, 0.003) * dti
            var_x += 0.006 * dti
            var_y += 0.006 * dti
            var_yaw += 0.0008 * dti
        elif in_degen:
            # Longitudinal degeneracy along corridor axis (F5)
            drift_x += rng.normal(0.014, 0.010) * dti
            drift_y += rng.normal(0.0, 0.002) * dti
            drift_yaw += rng.normal(0.0, 0.001) * dti
            var_x = min(0.09, var_x + 0.003 * dti)
            var_y = max(0.008, var_y * 0.995)
            var_yaw = max(0.0015, var_yaw * 0.995)
        else:
            drift_x += rng.normal(drift_rate, 0.004) * dti
            drift_y += rng.normal(-0.5 * drift_rate, 0.004) * dti
            drift_yaw += rng.normal(0.0004, 0.0006) * dti
            var_x = min(0.05, var_x + 0.00035 * dti)
            var_y = min(0.05, var_y + 0.00035 * dti)
            var_yaw = min(0.008, var_yaw + 0.00005 * dti)

        # True loop closure waterfall drop (S4)
        if loop_closure_time is not None and not lc_applied and t[k] >= loop_closure_time:
            drift_x *= 0.12
            drift_y *= 0.12
            drift_yaw *= 0.15
            var_x = 0.009
            var_y = 0.009
            var_yaw = 0.0015
            lc_applied = True

        # False loop closure (F6, perceptual aliasing without robust kernel)
        if false_loop_closure_time is not None and not flc_applied and t[k] >= false_loop_closure_time:
            drift_y -= 3.6  # Incorrectly snaps corridor y=3.6 onto corridor y=0.0!
            drift_x += 0.85
            var_x = 0.012  # Overconfident false snap
            var_y = 0.012
            flc_applied = True

        px = gt_local[k, 0] + drift_x + rng.normal(0.0, meas_noise_xy)
        py = gt_local[k, 1] + drift_y + rng.normal(0.0, meas_noise_xy)
        pyaw = float(wrap_angle(gt_local[k, 2] + drift_yaw + rng.normal(0.0, meas_noise_yaw)))

        poses[k] = [px, py, pyaw]
        covs[k] = [var_x, 0.0, var_y, var_yaw]

    covs[0] = [0.008, 0.0, 0.008, 0.0015]
    return TrajectoryData(timestamps=t.copy(), poses=poses, covs=covs)


def generate_all_scenarios(output_dir: str | Path, seed: int = 42) -> Dict[str, List[Path]]:
    """Generate deterministic synthetic CSV datasets for S1–S4 (plus F6 unrobust SLAM)."""
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)

    t, gt_poses, v_true, w_true = _generate_ground_truth_loop()
    gt_traj = TrajectoryData(
        timestamps=t,
        poses=gt_poses,
        covs=np.zeros((len(t), 4), dtype=np.float64),
    )

    written: Dict[str, List[Path]] = {}

    # ---------------- S1: Nominal (Baseline) ----------------
    s1_files = []
    p = output_dir / "s1_gt.csv"
    save_trajectory_csv(p, gt_traj)
    s1_files.append(p)

    # Wheel odom: matches Member 1's observed ~3-4 m loop drift & cornering scrub
    s1_odom = _integrate_noisy_motion(
        t, v_true, w_true, rng,
        v_scale=1.005, v_noise_std=0.008, w_bias=0.0005, w_noise_std=0.004,
        turn_scrub=0.045, publish_cov=False,
    )
    s1_ekf = _integrate_noisy_motion(
        t, v_true, w_true, rng,
        v_scale=1.003, v_noise_std=0.005, w_bias=0.00035, w_noise_std=0.0015,
        turn_scrub=0.012, cov_init=(0.01, 0.002), cov_growth_xy=0.004, cov_growth_yaw=0.0003,
        cov_underestimate_factor=0.65,
    )
    s1_ukf = _integrate_noisy_motion(
        t, v_true, w_true, rng,
        v_scale=1.002, v_noise_std=0.004, w_bias=0.00025, w_noise_std=0.0012,
        turn_scrub=0.008, cov_init=(0.012, 0.002), cov_growth_xy=0.0045, cov_growth_yaw=0.00035,
        cov_underestimate_factor=1.05,
    )
    s1_slam = _generate_slam_trajectory(
        t, gt_poses, rng, drift_rate=0.0012, meas_noise_xy=0.015, meas_noise_yaw=0.004,
    )
    for key, traj in [("odom", s1_odom), ("ekf", s1_ekf), ("ukf", s1_ukf), ("slam", s1_slam)]:
        path = output_dir / f"s1_{key}.csv"
        save_trajectory_csv(path, traj)
        s1_files.append(path)
    written["s1"] = s1_files

    # ---------------- S2: High Noise & Wheel Slip (F1, F2, F3) ----------------
    s2_files = []
    p = output_dir / "s2_gt.csv"
    save_trajectory_csv(p, gt_traj)
    s2_files.append(p)

    slip_windows_odom = [(65.0, 95.0, 0.055, 0.025), (175.0, 205.0, -0.045, 0.030)]
    slip_windows_filt = [(65.0, 95.0, 0.025, 0.012), (175.0, 205.0, -0.020, 0.015)]

    s2_odom = _integrate_noisy_motion(
        t, v_true, w_true, rng,
        v_scale=1.02, v_noise_std=0.020, w_bias=0.0012, w_noise_std=0.010,
        turn_scrub=0.065, slip_windows=slip_windows_odom, publish_cov=False,
    )
    # EKF becomes strongly overconfident (F3) due to linearization & narrow Q under slip
    s2_ekf = _integrate_noisy_motion(
        t, v_true, w_true, rng,
        v_scale=1.012, v_noise_std=0.012, w_bias=0.0011, w_noise_std=0.004,
        turn_scrub=0.025, slip_windows=slip_windows_filt,
        cov_init=(0.01, 0.002), cov_growth_xy=0.005, cov_growth_yaw=0.0004,
        cov_underestimate_factor=0.18,
    )
    # UKF preserves better covariance consistency
    s2_ukf = _integrate_noisy_motion(
        t, v_true, w_true, rng,
        v_scale=1.008, v_noise_std=0.009, w_bias=0.0007, w_noise_std=0.003,
        turn_scrub=0.015, slip_windows=slip_windows_filt,
        cov_init=(0.015, 0.003), cov_growth_xy=0.018, cov_growth_yaw=0.0010,
        cov_underestimate_factor=1.15,
    )
    s2_slam = _generate_slam_trajectory(
        t, gt_poses, rng, drift_rate=0.0022, meas_noise_xy=0.035, meas_noise_yaw=0.008,
    )
    for key, traj in [("odom", s2_odom), ("ekf", s2_ekf), ("ukf", s2_ukf), ("slam", s2_slam)]:
        path = output_dir / f"s2_{key}.csv"
        save_trajectory_csv(path, traj)
        s2_files.append(path)
    written["s2"] = s2_files

    # ---------------- S3: Partial Sensor Dropout (F4) ----------------
    s3_files = []
    p = output_dir / "s3_gt.csv"
    save_trajectory_csv(p, gt_traj)
    s3_files.append(p)

    imu_dropout = [(195.0, 208.0, 0.015, 0.022)]
    s3_odom = _integrate_noisy_motion(
        t, v_true, w_true, rng,
        v_scale=1.006, v_noise_std=0.009, w_bias=0.0006, w_noise_std=0.0045,
        turn_scrub=0.045, publish_cov=False,
    )
    s3_ekf = _integrate_noisy_motion(
        t, v_true, w_true, rng,
        v_scale=1.005, v_noise_std=0.007, w_bias=0.0006, w_noise_std=0.0025,
        turn_scrub=0.018, slip_windows=imu_dropout,
        cov_init=(0.01, 0.002), cov_growth_xy=0.005, cov_growth_yaw=0.0004,
        cov_underestimate_factor=0.30,
    )
    s3_ukf = _integrate_noisy_motion(
        t, v_true, w_true, rng,
        v_scale=1.004, v_noise_std=0.006, w_bias=0.0004, w_noise_std=0.0020,
        turn_scrub=0.012, slip_windows=imu_dropout,
        cov_init=(0.015, 0.003), cov_growth_xy=0.012, cov_growth_yaw=0.0008,
        cov_underestimate_factor=1.10,
    )
    s3_slam = _generate_slam_trajectory(
        t, gt_poses, rng, drift_rate=0.0015, meas_noise_xy=0.018, meas_noise_yaw=0.005,
        dropout_window=(110.0, 125.0),
    )
    for key, traj in [("odom", s3_odom), ("ekf", s3_ekf), ("ukf", s3_ukf), ("slam", s3_slam)]:
        path = output_dir / f"s3_{key}.csv"
        save_trajectory_csv(path, traj)
        s3_files.append(path)
    written["s3"] = s3_files

    # ---------------- S4: Repeated Corridors & Loop Closure (F5, F6) ----------------
    s4_files = []
    p = output_dir / "s4_gt.csv"
    save_trajectory_csv(p, gt_traj)
    s4_files.append(p)

    s4_odom = _integrate_noisy_motion(
        t, v_true, w_true, rng,
        v_scale=1.008, v_noise_std=0.009, w_bias=0.0007, w_noise_std=0.0045,
        turn_scrub=0.050, publish_cov=False,
    )
    s4_ekf = _integrate_noisy_motion(
        t, v_true, w_true, rng,
        v_scale=1.004, v_noise_std=0.006, w_bias=0.0005, w_noise_std=0.0018,
        turn_scrub=0.015, cov_init=(0.01, 0.002), cov_growth_xy=0.0045, cov_growth_yaw=0.00035,
        cov_underestimate_factor=0.50,
    )
    s4_ukf = _integrate_noisy_motion(
        t, v_true, w_true, rng,
        v_scale=1.003, v_noise_std=0.005, w_bias=0.00035, w_noise_std=0.0015,
        turn_scrub=0.010, cov_init=(0.012, 0.0025), cov_growth_xy=0.0065, cov_growth_yaw=0.00045,
        cov_underestimate_factor=1.05,
    )
    # Robust SLAM with corridor degeneracy (145–165 s) and true loop closure at 235 s (do_loop_closing:=true)
    s4_slam = _generate_slam_trajectory(
        t, gt_poses, rng, drift_rate=0.0032, meas_noise_xy=0.018, meas_noise_yaw=0.005,
        corridor_degen_window=(145.0, 165.0),
        loop_closure_time=235.0,
    )
    # SLAM with loop closure disabled (do_loop_closing:=false, per Member 3 docs/slam.md protocol)
    s4_slam_no_lc = _generate_slam_trajectory(
        t, gt_poses, rng, drift_rate=0.0032, meas_noise_xy=0.018, meas_noise_yaw=0.005,
        corridor_degen_window=(145.0, 165.0),
        loop_closure_time=None,
    )
    # Unrobust SLAM illustrating F6 (false loop closure at 160 s snapping y=3.6 -> y=0.0)
    s4_slam_f6 = _generate_slam_trajectory(
        t, gt_poses, rng, drift_rate=0.0032, meas_noise_xy=0.018, meas_noise_yaw=0.005,
        corridor_degen_window=(145.0, 165.0),
        false_loop_closure_time=160.0,
    )
    for key, traj in [
        ("odom", s4_odom),
        ("ekf", s4_ekf),
        ("ukf", s4_ukf),
        ("slam_no_lc", s4_slam_no_lc),
        ("slam", s4_slam),
        ("slam_f6_unrobust", s4_slam_f6),
    ]:
        path = output_dir / f"s4_{key}.csv"
        save_trajectory_csv(path, traj)
        s4_files.append(path)
    written["s4"] = s4_files

    return written


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Generate deterministic warehouse benchmark CSVs (S1–S4)."
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("experiments/data"),
        help="Output directory for synthetic CSV files",
    )
    parser.add_argument("--seed", type=int, default=42, help="Random seed")
    args = parser.parse_args()

    written = generate_all_scenarios(args.output_dir, seed=args.seed)
    total = sum(len(v) for v in written.values())
    print(f"Generated {total} synthetic CSV files across {len(written)} scenarios in {args.output_dir}")


if __name__ == "__main__":
    main()
