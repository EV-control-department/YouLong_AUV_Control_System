"""Defect-2 quantification: what the 3-D least-squares fallback returns for a
realistic 3-ray bundle from a slowly translating vehicle.

Uses the REAL code (harness.py imports the shipped position.py with stubbed ROS):
  * rays are built with the exact pixel->ray lines of _process_detection,
  * `_intersect_rays_pairwise` (20 deg parallax + 0.08 m baseline gate) and its
    `_intersect_rays_3d` fallback (cond(A) < 1e5, no t>0 check) are the shipped
    implementations.

Scenario = 3 detections of one drum over 0.2 s at 10 Hz (front_left, front_right,
front_left), vehicle translating s in [0.25, 1.0] m toward it at range R = 8..20 m,
bbox-centre jitter 1-3 px, attitude jitter 0.2 deg roll / 0.5 deg pitch / 0.3 deg yaw.
"""
from __future__ import annotations

import math
import sys

import numpy as np

import harness

N_TRIALS = 3000


def geometry(node, R, lateral=0.8, depth=0.45):
    """Object lateral/depth offsets typical of a SAUVC drum seen from 8-20 m."""
    return np.array([R, lateral, depth])  # in a frame where +x is the bearing


def run_case(module, node, R, s, sigma_px, seed):
    rng = np.random.default_rng(seed)
    obj_pos0 = np.array([R, 0.8, 0.45])          # object in vehicle-start frame (+x fwd, +y stbd, +z down)
    heading = np.array([1.0, 0.0, 0.0])
    rays = []
    t0 = 0.0
    for k in range(3):
        # frame 0 = front_left, 1 = front_right, 2 = front_left
        cam = 'front_left' if k != 1 else 'front_right'
        # vehicle translation toward object (+ small lateral wobble)
        travel = heading * s * (k / 2.0)
        origin = np.array([0.0, 0.0, 0.0]) + travel + np.array([0.0, 0.02 * k, 0.0])
        roll = rng.normal(0, 0.2)
        pitch = rng.normal(0, 0.5)
        yaw = rng.normal(0, 0.3)
        R_robot = harness.rot_body_to_world(roll, pitch, yaw)
        obj_world = obj_pos0 - np.array([0.0, 0.0, 0.0])
        # object is fixed in world; camera moves toward it
        obj_w = obj_pos0
        origin = travel + np.array([0.0, 0.02 * k, 0.0])
        pr = harness.project(node, cam, origin, R_robot, obj_w)
        if pr is None:
            return None
        px = pr[0] + rng.normal(0, sigma_px)
        py = pr[1] + rng.normal(0, sigma_px)
        ro, d = harness.pixels_to_ray(node, cam, px, py, origin, R_robot)
        rays.append({'origin': ro, 'direction': d, 'weight': 1.0})
    # run the real intersection code
    calls = {'fallback': 0}
    orig3d = node._intersect_rays_3d

    def wrapped(r):
        calls['fallback'] += 1
        return orig3d(r)

    node._intersect_rays_3d = wrapped
    try:
        pos = node._intersect_rays_pairwise(rays)
    finally:
        node._intersect_rays_3d = orig3d
    used_fallback = calls['fallback'] > 0
    # geometry of the ray bundle
    dirs = np.array([r['direction'] for r in rays])
    spread = 0.0
    for i in range(3):
        for j in range(i + 1, 3):
            spread = max(spread, math.degrees(math.acos(
                min(1.0, abs(float(dirs[i] @ dirs[j]))))))
    # LS conditioning of the same bundle (as the fallback computes it)
    A = np.zeros((3, 3)); b = np.zeros(3)
    for r in rays:
        d = r['direction'] / np.linalg.norm(r['direction'])
        P = np.eye(3) - np.outer(d, d)
        A += P; b += P @ r['origin']
    cond = float(np.linalg.cond(A))
    veh = np.array([0.0, 0.0, 0.0])  # last-frame vehicle is at s*heading
    veh = np.array([s, 0.0, 0.0])
    out = dict(spread=spread, cond=cond, used_fallback=used_fallback,
               pos=pos, R=R, s=s, sigma=sigma_px,
               err=float(np.linalg.norm(pos - obj_pos0)) if pos is not None else None,
               d_veh=float(np.linalg.norm(pos - veh)) if pos is not None else None,
               accepted=bool(pos is not None and np.linalg.norm(pos - veh) < 50.0),
               ts=[float(np.dot(pos - r['origin'], r['direction'])) for r in rays]
               if pos is not None else None)
    return out


def summarize(cases):
    ok = [c for c in cases if c is not None and c['pos'] is not None]
    n = len(cases)
    if not ok:
        return None
    err = np.array([c['err'] for c in ok])
    dveh = np.array([c['d_veh'] for c in ok])
    behind = np.mean([min(c['ts']) <= 0.0 for c in ok])
    accepted = np.mean([c['accepted'] for c in cases if c is not None])
    fallback = np.mean([c['used_fallback'] for c in cases if c is not None])
    spread = np.array([c['spread'] for c in cases if c is not None])
    cond = np.array([c['cond'] for c in cases if c is not None])
    return dict(n=n, med_err=float(np.median(err)), p90_err=float(np.percentile(err, 90)),
                med_dveh=float(np.median(dveh)), ghost=float(np.mean(dveh < 1.0)),
                behind=float(behind), accepted=float(accepted), fallback=float(fallback),
                med_spread=float(np.median(spread)), med_cond=float(np.median(cond)),
                cond_below_1e5=float(np.mean(cond < 1e5)))


def main():
    module = harness.load_position_module()
    node = harness.make_node(module)
    print('=== shipped _intersect_rays_pairwise on a 3-ray bundle (10 Hz, 3 frames) ===')
    print('columns: R[m] s[m] sigma[px]  n   median|err|[m]  p90err  median d_veh  '
          'ghost<1m  t<=0  accepted<50  fallback  spread[deg] cond_med  cond<1e5')
    rows = []
    for R in (8.0, 12.0, 16.0, 20.0):
        for s in (0.25, 0.5, 1.0):
            for sigma in (1.0, 2.0, 3.0):
                cases = [run_case(module, node, R, s, sigma, seed=1000 * int(R) + int(100 * s) + int(sigma) + k)
                         for k in range(N_TRIALS)]
                st = summarize(cases)
                rows.append((R, s, sigma, st))
                print(f'{R:5.1f} {s:4.2f} {sigma:6.1f} {st["n"]:5d}  {st["med_err"]:11.2f}  '
                      f'{st["p90_err"]:6.2f}  {st["med_dveh"]:11.2f}  {st["ghost"]*100:7.1f}%  '
                      f'{st["behind"]*100:4.0f}%  {st["accepted"]*100:9.1f}%  {st["fallback"]*100:6.0f}%  '
                      f'{st["med_spread"]:9.2f}  {st["med_cond"]:9.3g}  {st["cond_below_1e5"]*100:6.1f}%')
    np.save('/tmp/fallback_mc.npy', np.array([[r[0], r[1], r[2], r[3]['med_err'],
                                               r[3]['behind'], r[3]['ghost'],
                                               r[3]['accepted']] for r in rows]))

    # ---- cond(A) vs true angular spread (the 1e5 acceptance threshold) -------
    print()
    print('=== cond(A) < 1e5  <->  what parallax? (bundle of N rays with max angular spread theta) ===')
    for N in (2, 3, 4, 6):
        for theta_deg in (0.1, 0.2, 0.36, 0.5, 1.0, 2.0, 5.0, 20.0):
            th = math.radians(theta_deg)
            # N directions spread evenly in a cone of max pairwise angle theta
            dirs = []
            for i in range(N):
                a = (i / max(1, N - 1) - 0.5) * th
                dirs.append(np.array([math.cos(a), math.sin(a), 0.0]))
            A = np.zeros((3, 3))
            for d in dirs:
                A += np.eye(3) - np.outer(d, d)
            cond = float(np.linalg.cond(A))
            print(f'  N={N} theta={theta_deg:5.2f}deg cond={cond:10.4g}  accepted={cond < 1e5}')
        print()
    # solve cond == 1e5 for N=3
    for N in (2, 3, 4):
        lo, hi = 1e-5, 1.0
        for _ in range(200):
            mid = 0.5 * (lo + hi)
            th = mid
            dirs = [np.array([math.cos((i / max(1, N - 1) - 0.5) * th),
                              math.sin((i / max(1, N - 1) - 0.5) * th), 0.0]) for i in range(N)]
            A = np.zeros((3, 3))
            for d in dirs:
                A += np.eye(3) - np.outer(d, d)
            if np.linalg.cond(A) < 1e5:
                hi = mid
            else:
                lo = mid
        print(f'  --> cond=1e5 at theta = {math.degrees(hi)*2:.3f} deg total spread '
              f'(N={N}, symmetric fan)')
    # 20 deg pair gate <-> required baseline
    print()
    print('=== MIN_PARALLAX_DEG=20 requires baseline b = 2*R*tan(10deg) ===')
    for R in (5, 8, 10, 12, 16, 20, 24):
        print(f'  R={R:5.1f} m -> b_required = {2*R*math.tan(math.radians(10)):6.2f} m')
    # what parallax does the 0.1 m stereo baseline give?
    print()
    print('=== actual parallax offered by the hardware ===')
    for R in (5, 8, 10, 16, 20, 24):
        print(f'  R={R:5.1f} m: stereo 0.1 m -> {math.degrees(math.atan(0.1/R)):6.3f} deg; '
              f'forward motion 1 m -> {math.degrees(math.atan(1.0/R)):6.3f} deg (perpendicular only!)')


if __name__ == '__main__':
    main()
