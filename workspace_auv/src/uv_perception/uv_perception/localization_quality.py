"""Explainable ray geometry diagnostics, independent of detector confidence.

The score is an engineering heuristic, NOT a probability or a calibrated error
bound. It cannot detect shared calibration/pose errors or a consistently wrong
object association. Metres, degrees and distinct camera centres remain available
so consumers can apply their own task-specific limits.
"""
import math

import numpy as np


VIEW_SEPARATION_M = 0.1
SUPPORT_RESIDUAL_M = 0.5
SUPPORT_ANGLE_DEG = 3.0


def localization_geometry(rays, position):
    """Describe the evidence supporting *position*, without changing the solver.

    Spatial views use farthest-point sampling with 0.1 m separation, followed
    by nearest-centre grouping. Repeated frames / stereo alternation at the
    same centres therefore never count as independent geometric evidence.
    Baseline and parallax describe the SAME supporting pair with the greatest
    transverse baseline. Its effective baseline is the smaller projection
    perpendicular to either target sightline (conservative at large parallax).
    Residuals are RMS across spatial groups, using each group's median residual.
    """
    result = dict(localization_quality=0.0, baseline_m=0.0,
                  effective_baseline_m=0.0, parallax_deg=0.0,
                  independent_views=0, observation_frames=0,
                  ray_residual_m=0.0, support_ratio=0.0,
                  last_observed_stamp=(0, 0))
    position = np.asarray(position, dtype=float)
    valid = []
    for ray in rays:
        origin = np.asarray(ray['origin'], dtype=float)
        direction = np.asarray(ray['direction'], dtype=float)
        norm = float(np.linalg.norm(direction))
        if not (np.all(np.isfinite(origin)) and np.all(np.isfinite(direction))
                and np.all(np.isfinite(position)) and norm > 1e-9):
            continue
        direction = direction / norm
        delta = position - origin
        distance = float(np.linalg.norm(delta))
        if distance < 1e-9:
            continue
        along = float(np.dot(delta, direction))
        residual = float(np.linalg.norm(delta - along * direction))
        angle = math.degrees(math.acos(float(np.clip(along / distance, -1, 1))))
        valid.append((ray, origin, direction, delta / distance, residual, angle))
    if not valid:
        return result

    origins = np.array([r[1] for r in valid])
    distances = np.linalg.norm(origins[:, None] - origins[None, :], axis=2)
    first, second = np.unravel_index(int(np.argmax(distances)), distances.shape)
    centres = [int(first)]
    if distances[first, second] >= VIEW_SEPARATION_M - 1e-9:
        centres.append(int(second))
    while True:
        nearest = distances[:, centres].min(axis=1)
        candidate = int(np.argmax(nearest))
        if nearest[candidate] < VIEW_SEPARATION_M - 1e-9 or candidate in centres:
            break
        centres.append(candidate)
    labels = distances[:, centres].argmin(axis=1)
    groups = [[valid[i] for i in range(len(valid)) if labels[i] == j]
              for j in range(len(centres))]
    residuals = [float(np.median([r[4] for r in group])) for group in groups]
    eligible = [[r for r in group
                 if r[4] <= SUPPORT_RESIDUAL_M and r[5] <= SUPPORT_ANGLE_DEG]
                for group in groups]
    supported = [j for j, group in enumerate(groups)
                 if residuals[j] <= SUPPORT_RESIDUAL_M
                 and float(np.median([r[5] for r in group])) <= SUPPORT_ANGLE_DEG
                 and eligible[j]]
    result['independent_views'] = len(supported)
    result['ray_residual_m'] = math.sqrt(float(np.mean(np.square(residuals))))
    result['support_ratio'] = len(supported) / len(groups)
    stamps = {tuple(r[0].get('stamp', (0, 0))) for r in valid}
    result['observation_frames'] = len(stamps - {(0, 0)})
    supported_stamps = [tuple(r[0].get('stamp', (0, 0)))
                        for j in supported for r in eligible[j]]
    if supported_stamps:
        result['last_observed_stamp'] = max(supported_stamps)

    # A group's median can pass while its sampled centre ray is an outlier.
    # Choose an actually supporting ray nearest that centre for the pair;
    # never let a rejected representative supply baseline or measured parallax.
    representatives = {
        j: min(eligible[j], key=lambda r: (
            float(np.linalg.norm(r[1] - valid[centres[j]][1])), r[4]))
        for j in supported}
    # Use actual rays, rather than a synthetic average origin. A camera
    # rotating in place adds no baseline, even if measured directions differ.
    best_effective = -1.0
    for index, i in enumerate(supported):
        a = representatives[i]
        for j in supported[index + 1:]:
            b = representatives[j]
            baseline = b[1] - a[1]
            effective = min(float(np.linalg.norm(np.cross(baseline, a[3]))),
                            float(np.linalg.norm(np.cross(baseline, b[3]))))
            if effective < best_effective or (effective == best_effective
                    and float(np.linalg.norm(baseline)) <= result['baseline_m']):
                continue
            best_effective = effective
            measured = math.acos(float(np.clip(np.dot(a[2], b[2]), -1, 1)))
            geometric = math.acos(float(np.clip(np.dot(a[3], b[3]), -1, 1)))
            result['baseline_m'] = float(np.linalg.norm(baseline))
            result['effective_baseline_m'] = effective
            result['parallax_deg'] = math.degrees(min(measured, geometric))

    # Explicit reference scales: 1 m transverse baseline, 45 deg parallax,
    # three spatial views, 0.25 m ray residual. Baseline dominates the score;
    # repeated rays have no multiplicative precision benefit. No sigma is
    # reported because bbox/attitude/calibration noise is not yet calibrated.
    baseline_score = min(result['effective_baseline_m'] / 1.0, 1.0)
    angle = min(result['parallax_deg'], 90.0)
    parallax_score = min(math.sin(math.radians(angle)) / math.sin(math.pi / 4), 1.0)
    view_score = min(result['independent_views'] / 3.0, 1.0)
    consistency = result['support_ratio'] / (1.0 + (result['ray_residual_m'] / 0.25) ** 2)
    result['localization_quality'] = float(
        baseline_score ** 0.7 * parallax_score ** 0.2 * view_score ** 0.1 * consistency)
    return result
