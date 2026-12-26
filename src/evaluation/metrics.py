"""Pure NumPy evaluation metrics: ATE, RPE, and NEES/ANEES consistency."""

from __future__ import annotations

from typing import Dict, Optional, Tuple

import numpy as np

from .preprocess import TrajectoryData, wrap_angle

# Exact chi-square 95% confidence bounds (alpha = 0.05) for d = 2 and d = 3
CHI2_BOUNDS = {
    2: {
        "expected": 2.0,
        "lower_two_sided_95": 0.0506356,
        "upper_two_sided_95": 7.3777589,
        "upper_one_sided_95": 5.9914645,
    },
    3: {
        "expected": 3.0,
        "lower_two_sided_95": 0.2157953,
        "upper_two_sided_95": 9.3484036,
        "upper_one_sided_95": 7.8147279,
    },
}


def compute_ate(gt: TrajectoryData, est: TrajectoryData) -> Dict[str, object]:
    """Compute Absolute Trajectory Error (ATE) in position [m] and heading [rad/deg]."""
    dx = gt.poses[:, 0] - est.poses[:, 0]
    dy = gt.poses[:, 1] - est.poses[:, 1]
    pos_err = np.hypot(dx, dy)
    yaw_err = np.abs(wrap_angle(gt.poses[:, 2] - est.poses[:, 2]))

    return {
        "rmse": float(np.sqrt(np.mean(pos_err ** 2))),
        "mean": float(np.mean(pos_err)),
        "median": float(np.median(pos_err)),
        "std": float(np.std(pos_err)),
        "max": float(np.max(pos_err)),
        "final": float(pos_err[-1]),
        "yaw_rmse_rad": float(np.sqrt(np.mean(yaw_err ** 2))),
        "yaw_rmse_deg": float(np.degrees(np.sqrt(np.mean(yaw_err ** 2)))),
        "per_step_errors": pos_err,
        "per_step_yaw_errors": yaw_err,
        "timestamps": est.timestamps,
    }


def _relative_se2_batch(poses: np.ndarray, delta: int) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Compute relative SE(2) motion T_k^{-1} T_{k+delta} for all k in [0, N - delta)."""
    x0, y0, th0 = poses[:-delta, 0], poses[:-delta, 1], poses[:-delta, 2]
    x1, y1, th1 = poses[delta:, 0], poses[delta:, 1], poses[delta:, 2]

    dx = x1 - x0
    dy = y1 - y0
    c0 = np.cos(th0)
    s0 = np.sin(th0)

    rel_x = c0 * dx + s0 * dy
    rel_y = -s0 * dx + c0 * dy
    rel_th = wrap_angle(th1 - th0)
    return rel_x, rel_y, rel_th


def compute_rpe(
    gt: TrajectoryData,
    est: TrajectoryData,
    delta_steps: Optional[int] = None,
    delta_sec: Optional[float] = 1.0,
) -> Dict[str, object]:
    """Compute Relative Pose Error (RPE) over fixed step or time interval delta.

    E_k = (Q_k^{-1} Q_{k+delta})^{-1} (P_k^{-1} P_{k+delta})
    """
    n = len(gt)
    if delta_steps is None:
        if delta_sec is not None and n > 1:
            dt_med = float(np.median(np.diff(est.timestamps)))
            delta = max(1, int(round(delta_sec / max(dt_med, 1e-6))))
        else:
            delta = 1
    else:
        delta = max(1, int(delta_steps))

    if delta >= n:
        delta = max(1, n - 1)

    q_rx, q_ry, q_rth = _relative_se2_batch(gt.poses, delta)
    p_rx, p_ry, p_rth = _relative_se2_batch(est.poses, delta)

    # E_k = Q_rel^{-1} P_rel
    dx = p_rx - q_rx
    dy = p_ry - q_ry
    cq = np.cos(q_rth)
    sq = np.sin(q_rth)

    e_x = cq * dx + sq * dy
    e_y = -sq * dx + cq * dy
    e_th = np.abs(wrap_angle(p_rth - q_rth))

    trans_err = np.hypot(e_x, e_y)

    return {
        "delta_steps": delta,
        "trans_rmse": float(np.sqrt(np.mean(trans_err ** 2))),
        "trans_mean": float(np.mean(trans_err)),
        "trans_max": float(np.max(trans_err)),
        "rot_rmse_rad": float(np.sqrt(np.mean(e_th ** 2))),
        "rot_rmse_deg": float(np.degrees(np.sqrt(np.mean(e_th ** 2)))),
        "rot_mean_deg": float(np.degrees(np.mean(e_th))),
        "per_step_trans": trans_err,
        "per_step_rot_rad": e_th,
        "timestamps": est.timestamps[delta:],
    }


def compute_nees(
    gt: TrajectoryData,
    est: TrajectoryData,
    dim: int = 2,
    eps_reg: float = 1e-12,
) -> Dict[str, object]:
    """Compute Normalized Estimation Error Squared (NEES) and ANEES.

    If covariance columns are zero or non-positive-definite (e.g., methods that do not
    publish uncertainty), returns `available=False` so callers can skip NEES cleanly.
    """
    if dim not in CHI2_BOUNDS:
        raise ValueError(f"Unsupported NEES dimension: {dim}. Use 2 or 3.")

    bounds = CHI2_BOUNDS[dim]
    covs = est.covs

    # Check whether meaningful covariance is present
    if dim == 2:
        has_cov = np.any((covs[:, 0] > eps_reg) & (covs[:, 2] > eps_reg))
    else:
        has_cov = np.any(
            (covs[:, 0] > eps_reg) & (covs[:, 2] > eps_reg) & (covs[:, 3] > eps_reg)
        )

    if not has_cov:
        return {
            "available": False,
            "dim": dim,
            "anees": None,
            "median": None,
            "max": None,
            "pct_within_95": None,
            "consistency": "N/A",
            "bounds": bounds,
            "per_step_nees": None,
            "timestamps": est.timestamps,
        }

    ex = gt.poses[:, 0] - est.poses[:, 0]
    ey = gt.poses[:, 1] - est.poses[:, 1]
    eth = wrap_angle(gt.poses[:, 2] - est.poses[:, 2])

    n = len(est)
    nees_vals = np.full(n, np.nan, dtype=np.float64)

    for k in range(n):
        cxx, cxy, cyy, ctt = covs[k]
        if dim == 2:
            if cxx <= eps_reg or cyy <= eps_reg:
                continue
            det = cxx * cyy - cxy * cxy
            if det <= eps_reg:
                continue
            inv_00 = cyy / det
            inv_01 = -cxy / det
            inv_11 = cxx / det
            nees_vals[k] = (
                ex[k] * ex[k] * inv_00
                + 2.0 * ex[k] * ey[k] * inv_01
                + ey[k] * ey[k] * inv_11
            )
        else:
            if cxx <= eps_reg or cyy <= eps_reg or ctt <= eps_reg:
                continue
            det = cxx * cyy - cxy * cxy
            if det <= eps_reg:
                continue
            inv_00 = cyy / det
            inv_01 = -cxy / det
            inv_11 = cxx / det
            nees_2d = (
                ex[k] * ex[k] * inv_00
                + 2.0 * ex[k] * ey[k] * inv_01
                + ey[k] * ey[k] * inv_11
            )
            nees_vals[k] = nees_2d + (eth[k] * eth[k]) / ctt

    valid_mask = np.isfinite(nees_vals)
    if not np.any(valid_mask):
        return {
            "available": False,
            "dim": dim,
            "anees": None,
            "median": None,
            "max": None,
            "pct_within_95": None,
            "consistency": "N/A",
            "bounds": bounds,
            "per_step_nees": None,
            "timestamps": est.timestamps,
        }

    valid_vals = nees_vals[valid_mask]
    anees = float(np.mean(valid_vals))
    pct_within = float(
        100.0
        * np.mean(
            (valid_vals >= bounds["lower_two_sided_95"])
            & (valid_vals <= bounds["upper_two_sided_95"])
        )
    )
    pct_below_upper = float(100.0 * np.mean(valid_vals <= bounds["upper_one_sided_95"]))

    if anees > bounds["upper_two_sided_95"]:
        consistency = "Overconfident"
    elif anees < bounds["lower_two_sided_95"]:
        consistency = "Pessimistic"
    else:
        consistency = "Consistent"

    return {
        "available": True,
        "dim": dim,
        "anees": anees,
        "median": float(np.median(valid_vals)),
        "max": float(np.max(valid_vals)),
        "pct_within_95": pct_within,
        "pct_below_upper_95": pct_below_upper,
        "consistency": consistency,
        "bounds": bounds,
        "per_step_nees": nees_vals,
        "timestamps": est.timestamps,
    }
