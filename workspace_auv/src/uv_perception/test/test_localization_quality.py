"""Numerical geometry regressions, runnable without ROS or a simulator."""
import ast
import importlib.util
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest


PACKAGE = Path(__file__).parents[1] / 'uv_perception'
spec = importlib.util.spec_from_file_location('quality', PACKAGE / 'localization_quality.py')
quality = importlib.util.module_from_spec(spec)
spec.loader.exec_module(quality)


def ray(origin, target=(5, 0, 0), stamp=(1, 0)):
    origin = np.array(origin, dtype=float)
    direction = np.array(target, dtype=float) - origin
    direction /= np.linalg.norm(direction)
    return dict(origin=origin, direction=direction, stamp=stamp)


def geometry(origins, target=(5, 0, 0)):
    return quality.localization_geometry([ray(o, target) for o in origins], target)


def test_translation_along_sightline_has_zero_depth_evidence():
    q = geometry([(0, 0, 0), (1, 0, 0), (2, 0, 0)])
    assert q['baseline_m'] == 2
    assert q['effective_baseline_m'] == 0
    assert q['parallax_deg'] == 0
    assert q['localization_quality'] == 0


def test_lateral_baseline_dominates_and_has_physical_units():
    small = geometry([(0, -.05, 0), (0, 0, 0), (0, .05, 0)])
    large = geometry([(0, -1, 0), (0, 0, 0), (0, 1, 0)])
    assert large['baseline_m'] == 2
    assert large['effective_baseline_m'] == pytest.approx(2 * 5 / np.sqrt(26))
    assert large['parallax_deg'] == pytest.approx(np.degrees(2 * np.arctan(1 / 5)))
    assert large['independent_views'] == 3
    assert small['localization_quality'] < large['localization_quality']
    assert large['ray_residual_m'] < 1e-10


def test_repeated_frames_do_not_invent_independent_views_or_precision():
    rays = [ray((0, y, 0), stamp=(i + 1, 0)) for i, y in enumerate((-1, 0, 1))]
    before = quality.localization_geometry(rays, (5, 0, 0))
    repeated = [dict(r, stamp=(10 + i, 0)) for i, r in enumerate(rays * 10)]
    after = quality.localization_geometry(rays + repeated, (5, 0, 0))
    assert before['independent_views'] == after['independent_views'] == 3
    assert before['localization_quality'] == pytest.approx(after['localization_quality'])
    assert before['observation_frames'] == 3
    assert after['observation_frames'] == 33
    assert after['last_observed_stamp'] == (39, 0)


def test_rotation_in_place_and_wrong_forward_direction_cannot_raise_quality():
    rays = [ray((0, 0, 0), target=(5, y, 0)) for y in (-.1, 0, .1)]
    q = quality.localization_geometry(rays, (5, 0, 0))
    assert q['independent_views'] == 1
    assert q['localization_quality'] == 0
    behind = quality.localization_geometry([ray((0, y, 0)) for y in (-1, 0, 1)], (-5, 0, 0))
    assert behind['support_ratio'] == 0
    assert behind['localization_quality'] == 0


def test_outlier_cannot_supply_long_baseline_or_freshen_image_time():
    rays = [ray((0, y, 0), stamp=(i + 1, 0)) for i, y in enumerate((-1, 0, 1))]
    clean = quality.localization_geometry(rays, (5, 0, 0))
    rays.append(ray((0, 10, 0), target=(5, 10, 0), stamp=(99, 0)))
    dirty = quality.localization_geometry(rays, (5, 0, 0))
    assert dirty['baseline_m'] == clean['baseline_m']
    assert dirty['support_ratio'] == .75
    assert dirty['localization_quality'] < clean['localization_quality']
    assert dirty['last_observed_stamp'] == (3, 0)


def test_supported_group_never_uses_its_bad_sampled_centre_ray():
    good = [ray((0, y, 0)) for y in (-1, 0, 1)]
    clean = quality.localization_geometry(good, (5, 0, 0))
    # The first ray at the farthest sampled centre is wrong, while the group's
    # median and majority support the true point. Pair diagnostics must use an
    # individually supporting ray, not that initial outlier direction.
    bad = ray((0, -1, 0), target=(5, 10, 0), stamp=(99, 0))
    q = quality.localization_geometry([bad] + good + good, (5, 0, 0))
    assert q['parallax_deg'] == pytest.approx(clean['parallax_deg'])
    assert q['effective_baseline_m'] == pytest.approx(clean['effective_baseline_m'])
    assert q['last_observed_stamp'] == (1, 0)


def method(name):
    source = PACKAGE / 'position.py'
    tree = ast.parse(source.read_text())
    fn = next(n for c in tree.body if isinstance(c, ast.ClassDef)
              for n in c.body if isinstance(n, ast.FunctionDef) and n.name == name)
    fn.decorator_list = []
    namespace = dict(np=np, math=__import__('math'), MIN_PAIR_BASELINE=.08, MAX_DISTANCE=50)
    exec(compile(ast.Module(body=[fn], type_ignores=[]), str(source), 'exec'), namespace)
    return namespace[name]


def test_quality_does_not_relax_low_parallax_solver_rejection():
    node = SimpleNamespace(_min_parallax_deg=20)
    rays = [ray((0, y, 0)) for y in (-.05, 0, .05)]
    assert method('_intersect_rays_3d')(node, rays) is None
    lateral = [ray((0, y, 0)) for y in (-2, 0, 2)]
    assert method('_intersect_rays_3d')(node, lateral) == pytest.approx((5, 0, 0))


def test_cached_publication_preserves_actual_measurement_stamp():
    fill = method('_fill_geometry_fields')
    data = geometry([(0, -2, 0), (0, 0, 0), (0, 2, 0)])
    data['last_observed_stamp'] = (123, 456)
    obj = SimpleNamespace(last_observed=SimpleNamespace(sec=0, nanosec=0))
    fill(obj, data)
    fill(obj, data)
    assert (obj.last_observed.sec, obj.last_observed.nanosec) == (123, 456)
    assert obj.localization_quality == data['localization_quality']


def test_five_degree_solver_accepts_useful_small_parallax_but_rejects_near_parallel():
    # 0.8 m transverse baseline at 5 m gives 9.15 degrees: valid at 5, invalid at 20.
    wide=[ray((0,y,0)) for y in (-.4,0,.4)]
    narrow=[ray((0,y,0)) for y in (-.1,0,.1)]  # 2.29 degrees
    for minimum,expected in ((5.,True),(20.,False)):
        node=SimpleNamespace(_min_parallax_deg=minimum,
                             _pair_rejected_baseline=0,_pair_rejected_parallax=0)
        node._intersect_rays_3d=lambda rays:method('_intersect_rays_3d')(node,rays)
        for solver in ('_intersect_rays_pairwise','_intersect_rays_3d'):
            result=method(solver)(node,wide)
            if expected:assert result==pytest.approx((5,0,0))
            else:assert result is None
            assert method(solver)(node,narrow) is None
