"""Integration test for the full 5-estimator x 6-scenario ablation matrix."""

from __future__ import annotations

from pathlib import Path

from uv_dvl_mitigation.ablation_runner import generate_synthetic_sequence, run_ablation
from uv_dvl_mitigation.metrics import write_reports


def test_ablation_matrix_runs_and_beats_baseline_on_false_lock(tmp_path: Path) -> None:
    seq = generate_synthetic_sequence(duration_s=20.0, rate_hz=20.0, seed=13)
    results = run_ablation(seq)
    assert len(results) == 36  # 6 estimators x 6 scenarios

    csv_path, md_path = write_reports(results, tmp_path)
    assert csv_path.exists() and csv_path.stat().st_size > 100
    assert md_path.exists() and "low_alt_false_lock" in md_path.read_text(encoding="utf-8")

    by_key = {(r.scenario, r.estimator): r for r in results}
    s0 = by_key[("low_alt_false_lock", "S0_dvl_baseline")]
    sa = by_key[("low_alt_false_lock", "S-A_gating_only")]
    sb = by_key[("low_alt_false_lock", "S-B_optical_flow")]
    sc = by_key[("low_alt_false_lock", "S-C_stereo_vio")]
    sd = by_key[("low_alt_false_lock", "S-D_hybrid_voting")]
    se = by_key[("low_alt_false_lock", "S-E_light_guard")]

    for mitigated in (sa, sb, sc, sd, se):
        assert mitigated.peak_vel_err_m_s < s0.peak_vel_err_m_s * 0.5
        assert mitigated.max_drift_m < s0.max_drift_m

    # S-E_light_guard must cause zero false rejections on clean data
    se_clean = by_key[("clean", "S-E_light_guard")]
    assert se_clean.false_positive_rate == 0.0
    assert se_clean.ate_m < 0.01
