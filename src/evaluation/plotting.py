"""Publication-grade 300 DPI academic plotting utilities for Group G14."""

from __future__ import annotations

from pathlib import Path
from typing import Dict, List, Optional

import matplotlib

matplotlib.use("Agg")
import matplotlib.patches as patches
import matplotlib.pyplot as plt
import numpy as np

from .preprocess import TrajectoryData

# Consistent publication styling
plt.rcParams.update(
    {
        "font.size": 10,
        "axes.titlesize": 11.5,
        "axes.labelsize": 10.5,
        "legend.fontsize": 9,
        "xtick.labelsize": 9.5,
        "ytick.labelsize": 9.5,
        "axes.grid": True,
        "grid.alpha": 0.3,
        "grid.linestyle": "--",
    }
)


def _shade_fault_windows(
    ax: plt.Axes,
    fault_windows: List[Dict[str, object]],
    loop_closure_time: Optional[float] = None,
) -> None:
    """Add shaded gray fault windows and optional vertical loop-closure marker."""
    ymin, ymax = ax.get_ylim()
    for fw in fault_windows:
        start = float(fw["start"])
        end = float(fw["end"])
        label = str(fw.get("label", "Fault"))
        ax.axvspan(start, end, color="#888888", alpha=0.18, zorder=0)
        ax.text(
            0.5 * (start + end),
            ymax - 0.04 * (ymax - ymin),
            label,
            ha="center",
            va="top",
            fontsize=8,
            color="#444444",
            bbox=dict(boxstyle="round,pad=0.2", facecolor="white", edgecolor="none", alpha=0.75),
        )
    if loop_closure_time is not None:
        ax.axvline(
            float(loop_closure_time),
            color="#1f77b4",
            linestyle="--",
            linewidth=1.3,
            alpha=0.85,
            label=f"Loop Closure (t={loop_closure_time:.0f}s)",
        )


def _draw_warehouse_racks(ax: plt.Axes) -> None:
    """Draw subtle warehouse rack outlines (6 rows, 22 x 1.2 m) matching Member 1's world."""
    rack_ys = [-9.0, -5.4, -1.8, 1.8, 5.4, 9.0]
    for ry in rack_ys:
        rect = patches.Rectangle(
            (-11.0, ry - 0.6),
            22.0,
            1.2,
            linewidth=0.6,
            edgecolor="#bbbbbb",
            facecolor="#eeeeee",
            alpha=0.6,
            zorder=0,
        )
        ax.add_patch(rect)


def plot_trajectory_2d(
    scenario_title: str,
    gt: TrajectoryData,
    method_trajs: Dict[str, TrajectoryData],
    method_styles: Dict[str, Dict[str, str]],
    out_path: Path,
    dpi: int = 300,
) -> Path:
    """Plot 1: 2D trajectory overlay (Ground Truth vs. estimators) in warehouse world frame."""
    fig, ax = plt.subplots(figsize=(8.2, 4.8))
    _draw_warehouse_racks(ax)

    ax.plot(
        gt.poses[:, 0],
        gt.poses[:, 1],
        color="#111111",
        linewidth=2.2,
        label="Ground Truth (/ground_truth/odom)",
        zorder=5,
    )
    ax.scatter(
        [gt.poses[0, 0]],
        [gt.poses[0, 1]],
        color="#111111",
        marker="o",
        s=50,
        zorder=6,
        label="Start (-13, 0)",
    )

    for key, traj in method_trajs.items():
        style = method_styles.get(key, {"label": key, "color": "#555555", "linestyle": "-"})
        ax.plot(
            traj.poses[:, 0],
            traj.poses[:, 1],
            color=style["color"],
            linestyle=style["linestyle"],
            linewidth=1.6,
            label=style["label"],
            zorder=4,
        )

    ax.set_title(f"{scenario_title} — 2D Trajectory Comparison (World Frame)")
    ax.set_xlabel("X [m]")
    ax.set_ylabel("Y [m]")
    ax.set_aspect("equal", adjustable="datalim")
    ax.legend(loc="best", framealpha=0.92)
    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=dpi)
    plt.close(fig)
    return out_path


def plot_ate_over_time(
    scenario_title: str,
    ate_results: Dict[str, Dict[str, object]],
    method_styles: Dict[str, Dict[str, str]],
    fault_windows: List[Dict[str, object]],
    loop_closure_time: Optional[float],
    out_path: Path,
    dpi: int = 300,
) -> Path:
    """Plot 2: Absolute Trajectory Error (ATE) over time [m]."""
    fig, ax = plt.subplots(figsize=(8.2, 4.2))
    for key, res in ate_results.items():
        style = method_styles.get(key, {"label": key, "color": "#555555", "linestyle": "-"})
        ax.plot(
            res["timestamps"],
            res["per_step_errors"],
            color=style["color"],
            linestyle=style["linestyle"],
            linewidth=1.6,
            label=f"{style['label']} (RMSE={res['rmse']:.2f} m)",
        )

    ax.set_title(f"{scenario_title} — Absolute Trajectory Error (ATE)")
    ax.set_xlabel("Simulation Time [s]")
    ax.set_ylabel("ATE [m]")
    ax.set_ylim(bottom=0.0)
    _shade_fault_windows(ax, fault_windows, loop_closure_time)
    ax.legend(loc="upper left", framealpha=0.92)
    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=dpi)
    plt.close(fig)
    return out_path


def plot_rpe_over_time(
    scenario_title: str,
    rpe_results: Dict[str, Dict[str, object]],
    method_styles: Dict[str, Dict[str, str]],
    fault_windows: List[Dict[str, object]],
    loop_closure_time: Optional[float],
    out_path: Path,
    dpi: int = 300,
) -> Path:
    """Plot 3: Relative Pose Error (RPE translation) over time [m]."""
    fig, ax = plt.subplots(figsize=(8.2, 4.2))
    for key, res in rpe_results.items():
        style = method_styles.get(key, {"label": key, "color": "#555555", "linestyle": "-"})
        ax.plot(
            res["timestamps"],
            res["per_step_trans"],
            color=style["color"],
            linestyle=style["linestyle"],
            linewidth=1.4,
            alpha=0.9,
            label=f"{style['label']} (RMSE={res['trans_rmse']:.3f} m)",
        )

    ax.set_title(f"{scenario_title} — Relative Pose Error (RPE, Translational)")
    ax.set_xlabel("Simulation Time [s]")
    ax.set_ylabel("RPE Translation [m]")
    ax.set_ylim(bottom=0.0)
    _shade_fault_windows(ax, fault_windows, loop_closure_time)
    ax.legend(loc="upper left", framealpha=0.92)
    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=dpi)
    plt.close(fig)
    return out_path


def plot_nees_over_time(
    scenario_title: str,
    nees_results: Dict[str, Dict[str, object]],
    method_styles: Dict[str, Dict[str, str]],
    fault_windows: List[Dict[str, object]],
    loop_closure_time: Optional[float],
    out_path: Path,
    dpi: int = 300,
) -> Optional[Path]:
    """Plot 4: NEES consistency over time with chi-square 95% confidence bounds."""
    available = {k: v for k, v in nees_results.items() if v.get("available")}
    if not available:
        return None

    fig, ax = plt.subplots(figsize=(8.2, 4.2))
    max_nees = 0.0
    bounds = None

    for key, res in available.items():
        style = method_styles.get(key, {"label": key, "color": "#555555", "linestyle": "-"})
        vals = np.asarray(res["per_step_nees"], dtype=np.float64)
        finite = vals[np.isfinite(vals)]
        if finite.size > 0:
            max_nees = max(max_nees, float(np.percentile(finite, 99)))
        bounds = res["bounds"]
        ax.plot(
            res["timestamps"],
            vals,
            color=style["color"],
            linestyle=style["linestyle"],
            linewidth=1.5,
            label=f"{style['label']} (ANEES={res['anees']:.2f}, {res['consistency']})",
        )

    if bounds is not None:
        ax.axhline(
            bounds["upper_two_sided_95"],
            color="#d62728",
            linestyle="--",
            linewidth=1.3,
            label=f"χ² 95% Upper Bound ({bounds['upper_two_sided_95']:.2f})",
        )
        ax.axhline(
            bounds["expected"],
            color="#333333",
            linestyle=":",
            linewidth=1.1,
            label=f"Expected E[NEES] ({bounds['expected']:.1f})",
        )

    dim = next(iter(available.values()))["dim"]
    ax.set_title(f"{scenario_title} — Covariance Consistency (NEES, d={dim})")
    ax.set_xlabel("Simulation Time [s]")
    ax.set_ylabel("NEES")
    if max_nees > 25.0:
        ax.set_yscale("log")
        ax.set_ylim(bottom=0.02)
    else:
        ax.set_ylim(bottom=0.0, top=max(12.0, max_nees * 1.15))

    _shade_fault_windows(ax, fault_windows, loop_closure_time)
    ax.legend(loc="upper left", framealpha=0.92)
    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=dpi)
    plt.close(fig)
    return out_path


def plot_f6_comparison(
    gt: TrajectoryData,
    robust_slam: TrajectoryData,
    unrobust_slam: TrajectoryData,
    robust_ate: Dict[str, object],
    unrobust_ate: Dict[str, object],
    out_path: Path,
    dpi: int = 300,
) -> Path:
    """Side-by-side F6 failure analysis plot: Unrobust SLAM (perceptual aliasing) vs. Robust SLAM."""
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.0, 4.4))

    _draw_warehouse_racks(ax1)
    ax1.plot(gt.poses[:, 0], gt.poses[:, 1], color="#111111", linewidth=2.0, label="Ground Truth")
    ax1.plot(
        unrobust_slam.poses[:, 0],
        unrobust_slam.poses[:, 1],
        color="#d62728",
        linestyle="--",
        linewidth=1.6,
        label="Unrobust SLAM (L2 — F6 Map Tearing)",
    )
    ax1.plot(
        robust_slam.poses[:, 0],
        robust_slam.poses[:, 1],
        color="#1f77b4",
        linewidth=1.7,
        label="Robust SLAM (Huber/Cauchy Kernel)",
    )
    ax1.set_title("S4 (F6): False Loop Closure vs. Robust Kernel")
    ax1.set_xlabel("X [m]")
    ax1.set_ylabel("Y [m]")
    ax1.set_aspect("equal", adjustable="datalim")
    ax1.legend(loc="best", fontsize=8.5, framealpha=0.92)

    ax2.plot(
        unrobust_ate["timestamps"],
        unrobust_ate["per_step_errors"],
        color="#d62728",
        linestyle="--",
        linewidth=1.6,
        label=f"Unrobust SLAM (RMSE={unrobust_ate['rmse']:.2f} m)",
    )
    ax2.plot(
        robust_ate["timestamps"],
        robust_ate["per_step_errors"],
        color="#1f77b4",
        linewidth=1.7,
        label=f"Robust SLAM (RMSE={robust_ate['rmse']:.2f} m)",
    )
    ax2.axvline(160.0, color="#d62728", linestyle=":", linewidth=1.2, label="False Loop Closure (t=160s)")
    ax2.axvline(235.0, color="#1f77b4", linestyle="--", linewidth=1.2, label="True Loop Closure (t=235s)")
    ax2.set_title("ATE Impact of False vs. Validated Loop Closure")
    ax2.set_xlabel("Simulation Time [s]")
    ax2.set_ylabel("ATE [m]")
    ax2.set_ylim(bottom=0.0)
    ax2.legend(loc="upper left", fontsize=8.5, framealpha=0.92)

    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=dpi)
    plt.close(fig)
    return out_path
