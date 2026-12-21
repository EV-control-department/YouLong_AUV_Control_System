"""StaticTargetFilter unit tests: distance weighting, gating, cluster reset, reliability."""

from uv_task.static_target_filter import StaticTargetFilter


def test_close_observations_dominate_far_observations():
    kf = StaticTargetFilter(base_std_m=0.08, dist_coeff=1e-4)
    # Noisy far measurement at 10m (std ~ 1.00m)
    assert kf.update((12.0, 2.0, 1.2), distance_m=10.0) is True
    # Accurate close measurements at 2.5m (std ~ 0.10m)
    for _ in range(4):
        assert kf.update((11.2, 0.5, 1.2), distance_m=2.5) is True

    est = kf.estimate
    assert est is not None
    # Close observations should pull y much closer to 0.5 than 2.0
    assert abs(est[1] - 0.5) < 0.05
    assert kf.is_reliable(min_count=3, max_std_m=0.20) is True


def test_single_outlier_rejected_without_corrupting_estimate():
    kf = StaticTargetFilter(base_std_m=0.08, dist_coeff=1e-4, gate_min_m=0.80, gate_sigma=3.0, reset_streak=5)
    for _ in range(4):
        assert kf.update((11.2, 0.0, 1.2), distance_m=3.0) is True

    before = kf.estimate
    # Wild false positive in murky water
    assert kf.update((11.2, 4.5, 1.2), distance_m=3.0) is False
    assert kf.estimate == before
    assert kf.rejected == 1


def test_consecutive_outliers_reset_bad_initial_lock():
    kf = StaticTargetFilter(base_std_m=0.08, dist_coeff=1e-4, gate_min_m=0.80, gate_sigma=3.0, reset_streak=3)
    # Bad initial lock from a far false positive
    assert kf.update((11.2, 5.0, 1.2), distance_m=4.0) is True
    assert kf.update((11.2, 0.2, 1.2), distance_m=3.0) is False
    assert kf.update((11.2, 0.2, 1.2), distance_m=3.0) is False
    # 3rd consecutive outlier resets to the new consistent target
    assert kf.update((11.2, 0.2, 1.2), distance_m=3.0) is True
    assert kf.estimate == (11.2, 0.2, 1.2)
    assert kf.count == 1
