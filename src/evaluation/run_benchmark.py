"""Single-command benchmark runner for Group G14 GNSS-denied localization evaluation.

Evaluates all configured scenarios (S1–S4) and methods (odom, ekf, ukf, slam),
generates 300 DPI figures under `experiments/figures/`, and writes summary tables
to `experiments/results_summary.md` and `experiments/results_summary.json`.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any, Dict, List

import yaml

from .metrics import compute_ate, compute_nees, compute_rpe
from .plotting import (
    plot_ate_over_time,
    plot_f6_comparison,
    plot_nees_over_time,
    plot_rpe_over_time,
    plot_trajectory_2d,
)
from .preprocess import align_origin_se2, align_timestamps, load_trajectory_csv
from .synthetic_data import generate_all_scenarios


def _format_num(val: Any, fmt: str = "{:.3f}") -> str:
    if val is None:
        return "—"
    return fmt.format(val)


def evaluate_scenario(
    scenario_id: str,
    scenario_cfg: Dict[str, Any],
    methods_cfg: List[Dict[str, Any]],
    eval_cfg: Dict[str, Any],
    data_dir: Path,
    figures_dir: Path,
) -> Dict[str, Any]:
    """Run alignment, metrics, and plotting for a single scenario."""
    gt_path = data_dir / f"{scenario_id}_gt.csv"
    if not gt_path.exists():
        raise FileNotFoundError(f"Ground-truth CSV missing for {scenario_id}: {gt_path}")

    gt_raw = load_trajectory_csv(gt_path)
    max_dt = float(eval_cfg.get("max_sync_dt_sec", 0.05))
    rpe_delta_sec = float(eval_cfg.get("rpe_delta_sec", 1.0))
    nees_dim = int(eval_cfg.get("nees_dim", 2))
    dpi = int(eval_cfg.get("dpi", 300))

    method_styles = {m["key"]: m for m in methods_cfg}
    aligned_trajs = {}
    ate_results = {}
    rpe_results = {}
    nees_results = {}
    summary_rows = []
    gt_for_plot = gt_raw

    for m in methods_cfg:
        key = m["key"]
        csv_path = data_dir / f"{scenario_id}_{key}.csv"
        if not csv_path.exists():
            continue

        est_raw = load_trajectory_csv(csv_path)
        method_gt_path = data_dir / f"{scenario_id}_{key}_gt.csv"
        gt_for_method = load_trajectory_csv(method_gt_path) if method_gt_path.exists() else gt_raw
        gt_sync, est_sync = align_timestamps(gt_for_method, est_raw, max_dt=max_dt)
        align_mode = m.get("alignment", eval_cfg.get("default_alignment", "initial"))
        est_aligned, _ = align_origin_se2(gt_sync, est_sync, mode=align_mode)

        if not method_gt_path.exists():
            gt_for_plot = gt_sync
        aligned_trajs[key] = est_aligned

        ate = compute_ate(gt_sync, est_aligned)
        rpe = compute_rpe(gt_sync, est_aligned, delta_sec=rpe_delta_sec)
        nees = compute_nees(gt_sync, est_aligned, dim=nees_dim)

        ate_results[key] = ate
        rpe_results[key] = rpe
        nees_results[key] = nees

        summary_rows.append(
            {
                "scenario": scenario_id.upper(),
                "scenario_name": scenario_cfg["name"],
                "method_key": key,
                "method_label": m["label"],
                "samples": len(est_aligned),
                "ate_rmse_m": ate["rmse"],
                "ate_mean_m": ate["mean"],
                "ate_max_m": ate["max"],
                "ate_final_m": ate["final"],
                "yaw_rmse_deg": ate["yaw_rmse_deg"],
                "rpe_trans_rmse_m": rpe["trans_rmse"],
                "rpe_rot_rmse_deg": rpe["rot_rmse_deg"],
                "anees": nees["anees"],
                "nees_pct_within_95": nees["pct_within_95"],
                "consistency": nees["consistency"],
            }
        )

    title = scenario_cfg["name"]
    fault_windows = scenario_cfg.get("fault_windows", [])
    lc_time = scenario_cfg.get("loop_closure_time", None)

    generated_figures = []
    if aligned_trajs:
        generated_figures.append(
            str(
                plot_trajectory_2d(
                    title, gt_for_plot, aligned_trajs, method_styles,
                    figures_dir / f"{scenario_id}_trajectory_2d.png", dpi=dpi,
                )
            )
        )
        generated_figures.append(
            str(
                plot_ate_over_time(
                    title, ate_results, method_styles, fault_windows, lc_time,
                    figures_dir / f"{scenario_id}_ate_over_time.png", dpi=dpi,
                )
            )
        )
        generated_figures.append(
            str(
                plot_rpe_over_time(
                    title, rpe_results, method_styles, fault_windows, lc_time,
                    figures_dir / f"{scenario_id}_rpe_over_time.png", dpi=dpi,
                )
            )
        )
        nees_fig = plot_nees_over_time(
            title, nees_results, method_styles, fault_windows, lc_time,
            figures_dir / f"{scenario_id}_nees_over_time.png", dpi=dpi,
        )
        if nees_fig is not None:
            generated_figures.append(str(nees_fig))

    # Optional F6 false loop closure comparison plot for S4
    f6_path = data_dir / f"{scenario_id}_slam_f6_unrobust.csv"
    f6_summary = None
    if f6_path.exists() and "slam" in aligned_trajs:
        f6_raw = load_trajectory_csv(f6_path)
        gt_f6, f6_sync = align_timestamps(gt_raw, f6_raw, max_dt=max_dt)
        f6_aligned, _ = align_origin_se2(gt_f6, f6_sync, mode="initial")
        f6_ate = compute_ate(gt_f6, f6_aligned)
        f6_nees = compute_nees(gt_f6, f6_aligned, dim=nees_dim)
        generated_figures.append(
            str(
                plot_f6_comparison(
                    gt_f6, aligned_trajs["slam"], f6_aligned,
                    ate_results["slam"], f6_ate,
                    figures_dir / f"{scenario_id}_f6_false_loop_closure.png", dpi=dpi,
                )
            )
        )
        f6_summary = {
            "ate_rmse_m": f6_ate["rmse"],
            "ate_max_m": f6_ate["max"],
            "anees": f6_nees["anees"],
            "consistency": f6_nees["consistency"],
        }

    return {
        "scenario": scenario_id,
        "name": title,
        "rows": summary_rows,
        "figures": generated_figures,
        "f6_unrobust_slam": f6_summary,
    }


def write_summary_markdown(
    all_results: List[Dict[str, Any]],
    out_md: Path,
    nees_dim: int,
    data_source_note: str,
) -> None:
    """Write comparative benchmark metrics table to Markdown."""
    lines = [
        "# Karşılaştırmalı Deney Sonuçları Özeti (Grup G14)",
        "",
        f"> **Veri Kaynağı:** {data_source_note}  ",
        f"> **NEES Boyutu:** $d = {nees_dim}$ (Beklenen: {float(nees_dim):.1f}, %95 çift yönlü aralık: "
        + ("[0.051, 7.378]" if nees_dim == 2 else "[0.216, 9.348]")
        + ")",
        "",
        "| Senaryo | Yöntem | ATE RMSE [m] | ATE Mean [m] | ATE Max [m] | Yaw RMSE [°] | RPE Trans [m] | RPE Rot [°] | ANEES | %95 İçinde [%] | Tutarlılık |",
        "| :--- | :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | :--- |",
    ]

    for sc in all_results:
        for r in sc["rows"]:
            lines.append(
                "| {sc} | {m} | {ate_rmse} | {ate_mean} | {ate_max} | {yaw} | {rpe_t} | {rpe_r} | {anees} | {pct} | {cons} |".format(
                    sc=r["scenario"],
                    m=r["method_label"],
                    ate_rmse=_format_num(r["ate_rmse_m"]),
                    ate_mean=_format_num(r["ate_mean_m"]),
                    ate_max=_format_num(r["ate_max_m"]),
                    yaw=_format_num(r["yaw_rmse_deg"], "{:.2f}"),
                    rpe_t=_format_num(r["rpe_trans_rmse_m"]),
                    rpe_r=_format_num(r["rpe_rot_rmse_deg"], "{:.2f}"),
                    anees=_format_num(r["anees"], "{:.2f}"),
                    pct=_format_num(r["nees_pct_within_95"], "{:.1f}"),
                    cons=r["consistency"],
                )
            )

    f6_blocks = [sc for sc in all_results if sc.get("f6_unrobust_slam")]
    if f6_blocks:
        lines.extend(
            [
                "",
                "## F6 (Yanlış Veri Eşleştirme / Perceptual Aliasing) Ek Karşılaştırması (S4)",
                "",
            ]
        )
        for sc in f6_blocks:
            f6 = sc["f6_unrobust_slam"]
            lines.append(
                f"- **Robust Olmayan SLAM ($L_2$):** ATE RMSE = **{f6['ate_rmse_m']:.3f} m**, "
                f"ATE Max = **{f6['ate_max_m']:.3f} m**, ANEES = **{_format_num(f6['anees'], '{:.2f}')}** ({f6['consistency']})."
            )
            lines.append(
                "- Karşılaştırma grafiği: `experiments/figures/s4_f6_false_loop_closure.png`"
            )

    lines.extend(["", "## Üretilen Grafikler", ""])
    for sc in all_results:
        lines.append(f"### {sc['name']}")
        for fig_path in sc["figures"]:
            rel = Path(fig_path).as_posix()
            lines.append(f"- `{rel}`")
        lines.append("")

    out_md.parent.mkdir(parents=True, exist_ok=True)
    out_md.write_text("\n".join(lines), encoding="utf-8")


def run_benchmark(
    config_path: Path,
    data_dir: Path | None = None,
    figures_dir: Path | None = None,
    summary_md: Path | None = None,
    summary_json: Path | None = None,
    generate_synthetic: bool = False,
    seed: int = 42,
    selected_scenarios: List[str] | None = None,
) -> List[Dict[str, Any]]:
    """Execute full evaluation benchmark across configured scenarios."""
    with config_path.open("r", encoding="utf-8") as f:
        cfg = yaml.safe_load(f)

    eval_cfg = cfg["evaluation"]
    d_dir = data_dir or Path(eval_cfg["data_dir"])
    f_dir = figures_dir or Path(eval_cfg["figures_dir"])
    out_md = summary_md or Path(eval_cfg["summary_md"])
    out_json = summary_json or Path(eval_cfg["summary_json"])

    if generate_synthetic:
        generate_all_scenarios(d_dir, seed=seed)

    scenarios_cfg = cfg["scenarios"]
    methods_cfg = cfg["methods"]
    target_ids = selected_scenarios or list(scenarios_cfg.keys())

    all_results = []
    for sc_id in target_ids:
        if sc_id not in scenarios_cfg:
            raise ValueError(f"Unknown scenario id: {sc_id}")
        res = evaluate_scenario(sc_id, scenarios_cfg[sc_id], methods_cfg, eval_cfg, d_dir, f_dir)
        all_results.append(res)

    note = (
        f"Deterministik sentetik depo verisi (seed={seed}, Üye 1 59.2 m kapalı döngü geometrisi; "
        "ROS 2 bag entegrasyonuna hazır)."
        if generate_synthetic
        else f"CSV veri dizini: `{d_dir.as_posix()}`"
    )
    write_summary_markdown(all_results, out_md, int(eval_cfg.get("nees_dim", 2)), note)

    out_json.parent.mkdir(parents=True, exist_ok=True)
    out_json.write_text(json.dumps(all_results, indent=2, ensure_ascii=False), encoding="utf-8")
    return all_results


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Run GNSS-denied localization & SLAM benchmark evaluation (Group G14)."
    )
    parser.add_argument(
        "--config",
        type=Path,
        default=Path("src/evaluation/config.yaml"),
        help="Path to evaluation config.yaml",
    )
    parser.add_argument("--data-dir", type=Path, default=None, help="Override CSV data directory")
    parser.add_argument("--figures-dir", type=Path, default=None, help="Override figures output directory")
    parser.add_argument(
        "--generate-synthetic",
        action="store_true",
        help="Generate deterministic synthetic S1–S4 datasets before evaluating",
    )
    parser.add_argument("--seed", type=int, default=42, help="Random seed for synthetic data")
    parser.add_argument(
        "--scenarios",
        nargs="+",
        default=None,
        help="Optional subset of scenario IDs (e.g. s1 s4)",
    )
    args = parser.parse_args()

    results = run_benchmark(
        config_path=args.config,
        data_dir=args.data_dir,
        figures_dir=args.figures_dir,
        generate_synthetic=args.generate_synthetic,
        seed=args.seed,
        selected_scenarios=args.scenarios,
    )
    print(f"Benchmark completed for {len(results)} scenarios.")
    for sc in results:
        print(f"  {sc['name']}: {len(sc['rows'])} methods evaluated, {len(sc['figures'])} figures saved.")


if __name__ == "__main__":
    main()
