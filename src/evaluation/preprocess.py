"""Preprocessing utilities: CSV I/O, timestamp synchronization, angle wrapping, and SE(2) alignment."""

from __future__ import annotations

import csv
from dataclasses import dataclass
from pathlib import Path
from typing import Tuple

import numpy as np

CSV_COLUMNS = [
    "timestamp",
    "x",
    "y",
    "yaw",
    "cov_xx",
    "cov_xy",
    "cov_yy",
    "cov_yawyaw",
]


@dataclass
class TrajectoryData:
    """Standardized 2D trajectory container matching the 8-column CSV contract."""

    timestamps: np.ndarray  # shape (N,)
    poses: np.ndarray       # shape (N, 3) -> [x, y, yaw]
    covs: np.ndarray        # shape (N, 4) -> [cov_xx, cov_xy, cov_yy, cov_yawyaw]

    def __len__(self) -> int:
        return int(self.timestamps.shape[0])


def wrap_angle(angle: np.ndarray | float) -> np.ndarray | float:
    """Wrap angle(s) in radians to [-pi, pi]."""
    return np.arctan2(np.sin(angle), np.cos(angle))


def pose_to_se2(x: float, y: float, yaw: float) -> np.ndarray:
    """Convert planar pose (x, y, yaw) to a 3x3 SE(2) homogeneous matrix."""
    c = float(np.cos(yaw))
    s = float(np.sin(yaw))
    return np.array(
        [
            [c, -s, float(x)],
            [s, c, float(y)],
            [0.0, 0.0, 1.0],
        ],
        dtype=np.float64,
    )


def se2_to_pose(mat: np.ndarray) -> Tuple[float, float, float]:
    """Extract (x, y, yaw) from a 3x3 SE(2) matrix."""
    x = float(mat[0, 2])
    y = float(mat[1, 2])
    yaw = float(np.arctan2(mat[1, 0], mat[0, 0]))
    return x, y, yaw


def load_trajectory_csv(path: str | Path) -> TrajectoryData:
    """Load an 8-column trajectory CSV sorted by timestamp."""
    path = Path(path)
    if not path.exists():
        raise FileNotFoundError(f"Trajectory CSV not found: {path}")

    rows = []
    with path.open("r", encoding="utf-8", newline="") as f:
        reader = csv.DictReader(f)
        if reader.fieldnames is None:
            raise ValueError(f"Empty CSV file: {path}")
        missing = [c for c in ("timestamp", "x", "y", "yaw") if c not in reader.fieldnames]
        if missing:
            raise ValueError(f"Missing required columns {missing} in {path}")
        for row in reader:
            rows.append(
                [
                    float(row["timestamp"]),
                    float(row["x"]),
                    float(row["y"]),
                    float(row["yaw"]),
                    float(row.get("cov_xx", 0.0) or 0.0),
                    float(row.get("cov_xy", 0.0) or 0.0),
                    float(row.get("cov_yy", 0.0) or 0.0),
                    float(row.get("cov_yawyaw", 0.0) or 0.0),
                ]
            )

    if not rows:
        raise ValueError(f"No data rows found in {path}")

    data = np.asarray(rows, dtype=np.float64)
    # Sort by timestamp and drop exact duplicate timestamps
    order = np.argsort(data[:, 0])
    data = data[order]
    _, unique_idx = np.unique(data[:, 0], return_index=True)
    data = data[unique_idx]

    return TrajectoryData(
        timestamps=data[:, 0],
        poses=np.column_stack([data[:, 1], data[:, 2], wrap_angle(data[:, 3])]),
        covs=data[:, 4:8],
    )


def save_trajectory_csv(path: str | Path, traj: TrajectoryData) -> None:
    """Save a TrajectoryData object to the standardized 8-column CSV format."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(CSV_COLUMNS)
        for t, pose, cov in zip(traj.timestamps, traj.poses, traj.covs):
            writer.writerow(
                [
                    f"{t:.6f}",
                    f"{pose[0]:.6f}",
                    f"{pose[1]:.6f}",
                    f"{float(wrap_angle(pose[2])):.6f}",
                    f"{cov[0]:.8e}",
                    f"{cov[1]:.8e}",
                    f"{cov[2]:.8e}",
                    f"{cov[3]:.8e}",
                ]
            )


def align_timestamps(
    gt: TrajectoryData,
    est: TrajectoryData,
    max_dt: float = 0.05,
) -> Tuple[TrajectoryData, TrajectoryData]:
    """Interpolate ground-truth poses onto estimation timestamps within overlap bounds.

    Ground-truth yaw is unwrapped prior to linear interpolation to avoid discontinuity
    artifacts across +/-pi, then wrapped back to [-pi, pi].
    """
    t_min = max(float(gt.timestamps[0]), float(est.timestamps[0]))
    t_max = min(float(gt.timestamps[-1]), float(est.timestamps[-1]))
    in_range = (est.timestamps >= t_min) & (est.timestamps <= t_max)

    est_t = est.timestamps[in_range]
    if est_t.size == 0:
        raise ValueError("No overlapping timestamps between ground truth and estimate.")

    # Verify nearest ground-truth sample is within max_dt
    idx_right = np.searchsorted(gt.timestamps, est_t, side="left")
    idx_right = np.clip(idx_right, 0, len(gt.timestamps) - 1)
    idx_left = np.clip(idx_right - 1, 0, len(gt.timestamps) - 1)
    nearest_dt = np.minimum(
        np.abs(est_t - gt.timestamps[idx_left]),
        np.abs(est_t - gt.timestamps[idx_right]),
    )
    valid = nearest_dt <= max_dt

    est_t = est_t[valid]
    if est_t.size < 2:
        raise ValueError(
            f"Fewer than 2 synchronized samples within max_dt={max_dt}s."
        )

    est_mask = np.zeros(len(est), dtype=bool)
    est_mask[np.flatnonzero(in_range)[valid]] = True

    gt_yaw_unwrapped = np.unwrap(gt.poses[:, 2])
    gt_x_interp = np.interp(est_t, gt.timestamps, gt.poses[:, 0])
    gt_y_interp = np.interp(est_t, gt.timestamps, gt.poses[:, 1])
    gt_yaw_interp = wrap_angle(np.interp(est_t, gt.timestamps, gt_yaw_unwrapped))

    gt_synced = TrajectoryData(
        timestamps=est_t.copy(),
        poses=np.column_stack([gt_x_interp, gt_y_interp, gt_yaw_interp]),
        covs=np.zeros((est_t.size, 4), dtype=np.float64),
    )
    est_synced = TrajectoryData(
        timestamps=est.timestamps[est_mask].copy(),
        poses=est.poses[est_mask].copy(),
        covs=est.covs[est_mask].copy(),
    )
    return gt_synced, est_synced


def _apply_se2_transform(
    traj: TrajectoryData,
    rot_2x2: np.ndarray,
    trans_2: np.ndarray,
) -> TrajectoryData:
    """Apply a rigid SE(2) transform (R, t) to poses and rotate 2D position covariances."""
    theta_offset = float(np.arctan2(rot_2x2[1, 0], rot_2x2[0, 0]))
    xy_new = (traj.poses[:, :2] @ rot_2x2.T) + trans_2
    yaw_new = wrap_angle(traj.poses[:, 2] + theta_offset)

    # Rotate 2x2 position covariance: Sigma' = R Sigma R^T
    c = rot_2x2[0, 0]
    s = rot_2x2[1, 0]
    cxx = traj.covs[:, 0]
    cxy = traj.covs[:, 1]
    cyy = traj.covs[:, 2]

    cxx_new = c * c * cxx - 2.0 * c * s * cxy + s * s * cyy
    cxy_new = c * s * (cxx - cyy) + (c * c - s * s) * cxy
    cyy_new = s * s * cxx + 2.0 * c * s * cxy + c * c * cyy

    covs_new = np.column_stack([cxx_new, cxy_new, cyy_new, traj.covs[:, 3]])
    return TrajectoryData(
        timestamps=traj.timestamps.copy(),
        poses=np.column_stack([xy_new, yaw_new]),
        covs=covs_new,
    )


def align_origin_se2(
    gt: TrajectoryData,
    est: TrajectoryData,
    mode: str = "initial",
) -> Tuple[TrajectoryData, np.ndarray]:
    """Align an estimated trajectory to the ground-truth frame in SE(2).

    Parameters
    ----------
    gt, est : TrajectoryData
        Synchronized trajectories of identical length.
    mode : {"none", "initial", "umeyama"}
        - "none": return estimate unchanged.
        - "initial": align initial pose P_0 to Q_0 via T = Q_0 @ inv(P_0).
          Required when /ground_truth/odom starts at (-13, 0) in `world` while
          /odom starts at (0, 0) in `odom`.
        - "umeyama": rigid 2D Kabsch/Umeyama least-squares alignment over all points.

    Returns
    -------
    aligned_est : TrajectoryData
    transform : np.ndarray (3x3 SE(2) matrix)
    """
    if mode == "none":
        return est, np.eye(3, dtype=np.float64)

    if mode == "initial":
        q0 = pose_to_se2(gt.poses[0, 0], gt.poses[0, 1], gt.poses[0, 2])
        p0 = pose_to_se2(est.poses[0, 0], est.poses[0, 1], est.poses[0, 2])
        t_mat = q0 @ np.linalg.inv(p0)
        rot = t_mat[:2, :2]
        trans = t_mat[:2, 2]
        return _apply_se2_transform(est, rot, trans), t_mat

    if mode == "umeyama":
        q_xy = gt.poses[:, :2]
        p_xy = est.poses[:, :2]
        mu_q = np.mean(q_xy, axis=0)
        mu_p = np.mean(p_xy, axis=0)
        qc = q_xy - mu_q
        pc = p_xy - mu_p
        cov_h = (qc.T @ pc) / len(q_xy)
        u, _, vt = np.linalg.svd(cov_h)
        det_sign = np.linalg.det(u @ vt)
        d_mat = np.diag([1.0, 1.0 if det_sign >= 0.0 else -1.0])
        rot = u @ d_mat @ vt
        trans = mu_q - rot @ mu_p
        t_mat = np.eye(3, dtype=np.float64)
        t_mat[:2, :2] = rot
        t_mat[:2, 2] = trans
        return _apply_se2_transform(est, rot, trans), t_mat

    raise ValueError(f"Unsupported alignment mode: {mode!r}. Expected 'none', 'initial', or 'umeyama'.")
