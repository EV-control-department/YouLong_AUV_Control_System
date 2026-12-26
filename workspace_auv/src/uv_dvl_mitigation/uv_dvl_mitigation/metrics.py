"""Quantitative evaluation metrics and CSV/Markdown report export."""

from __future__ import annotations

import csv
from dataclasses import dataclass
import math
from pathlib import Path

import numpy as np


@dataclass(frozen=True)
class TrialMetrics:
    scenario: str
    estimator: str
    ate_m: float
    max_drift_m: float
    rpe_1s_m: float
    vel_rmse_m_s: float
    peak_vel_err_m_s: float
    false_lock_recall: float  # fraction of false_lock/recovery_spike frames rejected
    false_positive_rate: float  # fraction of clean "ok" frames wrongly rejected
    avg_latency_ms: float
    n_frames: int
    n_fault_frames: int


def compute_metrics(
    scenario: str,
    estimator: str,
    timestamps: list[float],
    gt_pos: list[tuple[float, float, float]],
    est_pos: list[tuple[float, float, float]],
    gt_vel: list[tuple[float, float, float]],
    est_vel: list[tuple[float, float, float]],
    fault_labels: list[str],
    rejected_dvl: list[bool],
    latencies_ms: list[float],
) -> TrialMetrics:
    pos_err = np.array(
        [math.hypot(e[0] - g[0], e[1] - g[1]) for e, g in zip(est_pos, gt_pos)],
        dtype=float,
    )
    vel_err = np.array(
        [math.hypot(e[0] - g[0], e[1] - g[1]) for e, g in zip(est_vel, gt_vel)],
        dtype=float,
    )

    ate_m = float(np.sqrt(np.mean(pos_err ** 2)))
    max_drift_m = float(np.max(pos_err))
    vel_rmse_m_s = float(np.sqrt(np.mean(vel_err ** 2)))
    peak_vel_err_m_s = float(np.max(vel_err))

    # 1 s relative position error (RPE)
    rpe_errs = []
    if len(timestamps) > 1:
        avg_dt = max(1e-3, (timestamps[-1] - timestamps[0]) / max(1, len(timestamps) - 1))
        step = max(1, int(round(1.0 / avg_dt)))
        for i in range(0, len(timestamps) - step):
            dgx = gt_pos[i + step][0] - gt_pos[i][0]
            dgy = gt_pos[i + step][1] - gt_pos[i][1]
            dex = est_pos[i + step][0] - est_pos[i][0]
            dey = est_pos[i + step][1] - est_pos[i][1]
            rpe_errs.append(math.hypot(dex - dgx, dey - dgy))
    rpe_1s_m = float(np.sqrt(np.mean(np.square(rpe_errs)))) if rpe_errs else 0.0

    # False-lock spike recall & clean false positive rate
    fl_total = 0
    fl_rej = 0
    ok_total = 0
    ok_rej = 0
    for lbl, rej in zip(fault_labels, rejected_dvl):
        if lbl in ("false_lock_spike", "recovery_spike"):
            fl_total += 1
            if rej:
                fl_rej += 1
        elif lbl == "ok":
            ok_total += 1
            if rej:
                ok_rej += 1

    fl_recall = (fl_rej / fl_total) if fl_total > 0 else float("nan")
    fpr = (ok_rej / ok_total) if ok_total > 0 else float("nan")
    avg_lat = float(np.mean(latencies_ms)) if latencies_ms else 0.0

    return TrialMetrics(
        scenario=scenario,
        estimator=estimator,
        ate_m=ate_m,
        max_drift_m=max_drift_m,
        rpe_1s_m=rpe_1s_m,
        vel_rmse_m_s=vel_rmse_m_s,
        peak_vel_err_m_s=peak_vel_err_m_s,
        false_lock_recall=fl_recall,
        false_positive_rate=fpr,
        avg_latency_ms=avg_lat,
        n_frames=len(timestamps),
        n_fault_frames=sum(1 for l in fault_labels if l != "ok"),
    )


def _fmt_pct(val: float) -> str:
    return "—" if math.isnan(val) else f"{val * 100:.1f}%"


def write_reports(results: list[TrialMetrics], out_dir: Path) -> tuple[Path, Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = out_dir / "metrics.csv"
    md_path = out_dir / "summary.md"

    fields = [
        "scenario",
        "estimator",
        "ate_m",
        "max_drift_m",
        "rpe_1s_m",
        "vel_rmse_m_s",
        "peak_vel_err_m_s",
        "false_lock_recall",
        "false_positive_rate",
        "avg_latency_ms",
        "n_frames",
        "n_fault_frames",
    ]
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        for r in results:
            writer.writerow({k: getattr(r, k) for k in fields})

    lines = [
        "# DVL 失效抑制多方案对照实验报告",
        "",
        "| 场景 | 方案 | ATE (m) | 最大漂移 (m) | RPE 1s (m) | 速度 RMSE (m/s) | 峰值速度误差 (m/s) | 假有效拦截率 | 正常误拒率 | 平均耗时 (ms) |",
        "| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for r in results:
        lines.append(
            f"| `{r.scenario}` | `{r.estimator}` | {r.ate_m:.4f} | {r.max_drift_m:.4f} | "
            f"{r.rpe_1s_m:.4f} | {r.vel_rmse_m_s:.4f} | {r.peak_vel_err_m_s:.4f} | "
            f"{_fmt_pct(r.false_lock_recall)} | {_fmt_pct(r.false_positive_rate)} | {r.avg_latency_ms:.3f} |"
        )
    lines.append("")
    md_path.write_text("\n".join(lines), encoding="utf-8")
    return csv_path, md_path
