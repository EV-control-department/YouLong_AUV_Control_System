"""PerceptionMemoryWindow unit tests (time window, best_pose, median 3D)."""

from uv_task.perception_memory import PerceptionMemoryWindow


def test_memory_window_expiration_and_best_pose():
    now = [10.0]
    mem = PerceptionMemoryWindow(max_entries=10, max_age_s=5.0, clock=lambda: now[0])

    # Sighting with 3D world coordinate at t=10
    mem.record('gate_center', (8.0, 1.2, 1.2, 0.0), world_xyz=(12.0, 1.3, 1.2))
    # Later raw sighting without 3D coordinate at t=11
    now[0] = 11.0
    mem.record('gate_seen', (8.2, 1.6, 1.2, 0.0))

    # best_pose prefers the 3D sighting when both are fresh
    assert mem.best_pose() == (8.0, 1.2, 1.2, 0.0)
    assert mem.best_pose('gate_seen') == (8.2, 1.6, 1.2, 0.0)

    # After t=16, t=10 sighting expires, leaving only t=11
    now[0] = 16.0
    assert mem.best_pose() == (8.2, 1.6, 1.2, 0.0)
    assert mem.median_world_xyz('gate_center') is None

    # After t=17, everything expires
    now[0] = 17.0
    assert mem.best_pose() is None
    assert mem.recent() == []


def test_memory_window_median_world_xyz_rejects_outlier():
    now = [0.0]
    mem = PerceptionMemoryWindow(max_entries=10, max_age_s=30.0, clock=lambda: now[0])
    mem.record('gate_center', (8.0, 0.0, 1.2, 0.0), world_xyz=(12.0, 1.0, 1.2))
    mem.record('gate_center', (8.0, 0.1, 1.2, 0.0), world_xyz=(12.1, 1.05, 1.2))
    mem.record('gate_center', (8.0, 0.2, 1.2, 0.0), world_xyz=(19.5, 9.9, 1.2))  # outlier

    xyz = mem.median_world_xyz('gate_center')
    assert xyz == (12.1, 1.05, 1.2)
