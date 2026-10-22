"""Two algebra lemmas that explain the ghost signature, run on the REAL fallback.

L1  A ray bundle with (nearly) a common origin has its least-squares minimiser
    (nearly) AT that origin, whatever the directions are.  So a bundle of
    mutually inconsistent rays -- e.g. three different drums routed into one
    instance by the 50 deg association gate -- collapses to a "ghost" within a
    few centimetres of the vehicle.

L2  Pseudoscopic stereo: when the image-plane axes are flipped (the 180 deg
    front optical_to_body error), the stereo disparity changes sign, and the
    least-squares depth flips sign too: a drum at 8-20 m in front comes out
    8-20 m BEHIND the camera.  That is the "behind" population the shipped
    estimator publishes (84 % of accepted solutions in the recorded-detection
    replay, 72 % in the faithful synthetic replay).
"""
from __future__ import annotations

import math

import numpy as np

import harness

CORRECT_FRONT = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], dtype=float)


def ls_solve(rays):
    A = np.zeros((3, 3)); b = np.zeros(3)
    for r in rays:
        d = r['direction'] / np.linalg.norm(r['direction'])
        P = np.eye(3) - np.outer(d, d)
        A += P; b += P @ r['origin']
    return np.linalg.solve(A, b), float(np.linalg.cond(A))


def make_ray(node, camera, px, py, origin, R):
    ro, d = harness.pixels_to_ray(node, camera, px, py, origin, R)
    return {'origin': ro, 'direction': d, 'weight': 1.0}


def main():
    shipped = harness.load_position_module(harness.SHIPPED_SNAPSHOT)
    node = harness.make_node(shipped)
    R_id = harness.rot_body_to_world(-0.04, -3.6, 0.76)
    origin = np.array([16.98, 1.98, 1.03])          # recorded step-33 pose
    drums = [(24.0, 1.2, 1.45), (24.0, -1.2, 1.45), (24.0, 3.6, 1.45)]
    R_robot = R_id

    print('L1: LS minimiser of a bundle of rays to THREE DIFFERENT drums routed into one instance')
    print('    (that is what the 50 deg gate + "fill fewest" does)')
    bundle = []
    for cam, wp in zip(('front_left', 'front_right', 'front_left'), drums):
        px, py = harness.project(node, cam, origin, R_robot, np.array(wp))
        bundle.append(make_ray(node, cam, px, py, origin, R_robot))
    sol, cond = ls_solve(bundle)
    d_veh = np.linalg.norm(sol - origin)
    ts = [float(np.dot(sol - r['origin'], r['direction'])) for r in bundle]
    print(f'    origins (3 rays, 2 cameras): {[np.round(r["origin"]-origin,3).tolist() for r in bundle]}')
    print(f'    LS solution {np.round(sol,3)}  -> {d_veh:.3f} m from the vehicle, '
          f't={[round(t,2) for t in ts]}, cond={cond:.3g}')
    # directions -- pairwise angles between them (3 different drums!)
    for i in range(3):
        for j in range(i + 1, 3):
            c = float(np.clip(bundle[i]['direction'] @ bundle[j]['direction'], -1, 1))
            print(f'    angle(ray{i},ray{j}) = {math.degrees(math.acos(c)):.1f} deg')
    # exact algebra with one shared origin
    shared = [dict(origin=origin, direction=r['direction'], weight=1.0) for r in bundle]
    sol2, _ = ls_solve(shared)
    print(f'    with one shared origin the solution is exactly the origin: '
          f'residual={np.linalg.norm(sol2 - origin):.2e} m')
    print()

    print('L2: pseudoscopic stereo: depth sign flips when the image plane is 180 deg wrong')
    print(f'    {"range R":>8} {"depth, SHIPPED estimator":>28} {"depth, after matrix fix":>28}')
    # renderer = documented extrinsic (what the recorded YOLO boxes match);
    # (a) the SHIPPED estimator, (b) the estimator after the extrinsic fix
    fixed = harness.load_position_module()
    for R in (8.0, 12.0, 16.0, 20.0):
        wp = origin + np.array([R, 0.8, 0.45])
        rays_code, rays_true = [], []
        for cam in ('front_left', 'front_right'):
            px, py = harness.project(node, cam, origin, R_robot, wp,
                                     optical_to_body=CORRECT_FRONT)
            # (a) shipped estimator: its own (mirrored) optical_to_body
            rays_code.append(make_ray(node, cam, px, py, origin, R_robot))
            # (b) estimator after the extrinsic fix
            p = node._cam_params[cam]
            v_cam = np.array([(px - p['cx']) / p['fx'], (py - p['cy']) / p['fy'], 1.0])
            v_cam = v_cam / np.linalg.norm(v_cam)
            d_c = R_robot @ (fixed.CAM_PARAMS[cam]['optical_to_body'] @ v_cam)
            rays_true.append(dict(origin=origin + R_robot @ p['offset'],
                                  direction=d_c / np.linalg.norm(d_c), weight=1.0))
        sol_code, _ = ls_solve(rays_code)
        sol_true, _ = ls_solve(rays_true)
        depth_code = float(np.dot(sol_code - origin, np.array([1.0, 0, 0])))
        depth_true = float(np.dot(sol_true - origin, np.array([1.0, 0, 0])))
        print(f'    {R:8.1f} {depth_code:28.2f} {depth_true:28.2f}')

    print()
    print('L3: the 50 deg gate cannot separate the three red drums (bearing algebra).')
    for veh in ((19.0, 2.0, 1.0), (17.0, 1.97, 1.0), (21.0, 2.0, 1.0), (14.3, 1.98, 1.0)):
        R = 24.0 - veh[0]
        bearings = [math.degrees(math.atan2(dy - veh[1], R))
                    for dy in (1.2, -1.2, -3.6)]
        span = max(bearings) - min(bearings)
        print(f'    vehicle {veh} (range {R:.1f} m): bearings to y=+1.2,-1.2,-3.6 = '
              f'{bearings[0]:+.1f} / {bearings[1]:+.1f} / {bearings[2]:+.1f} deg, '
              f'span={span:.1f} deg, gate=50 deg -> {"SEPARABLE" if span > 50 else "NOT separable"}')
    # angle at which the three drums span 50 deg
    span_y = 4.8
    r50 = span_y / math.tan(math.radians(50.0))
    print(f'    the 4.8 m wide drum row only spans 50 deg closer than R = 4.8/tan(50) = {r50:.2f} m')
    print()
    print('L4: what a 0.3 m ghost does to a correct 24 m estimate under EMA alpha=0.3')
    pos = 24.0
    for k in range(1, 6):
        pos = pos * 0.7 + 0.3 * 0.3
        print(f'    after {k} ghost updates: {pos:.2f} m  (weight left on the truth: {0.7**k:.3f})')
    for n in (3, 5, 7, 10):
        print(f'    after {n} frames the original estimate keeps weight {0.7**n:.3f}')


if __name__ == '__main__':
    main()
