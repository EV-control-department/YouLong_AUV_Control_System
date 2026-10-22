"""Instrument the real intersection code on the RECORDED detections.

For every _intersect_rays_3d fallback call this records the bundle geometry
(direction spread, cond(A), the LS solution and the forward parameters t_i) and
the ghost outcome, so the defect mechanism is backed by measured numbers rather
than argument.
"""
from __future__ import annotations

import json
import math

import numpy as np

import harness

REPO = '/home/origin/YouLong_AUV_Control_System'
EPISODE = REPO + '/youlong/episodes/2026-10-21T16-06-10_mission/decisions.jsonl'
IMG_SIZE = {'front_left': (1280, 960), 'front_right': (1280, 960),
            'down_left': (1920, 1080), 'down_right': (1920, 1080)}
GT_DRUMS = [(24.0, 3.6, 1.45), (24.0, 1.2, 1.45), (24.0, -1.2, 1.45), (24.0, -3.6, 1.45)]


def map_pose(pose):
    org = pose['origin']
    oy = math.radians(org[3])
    pos = np.array([org[0] + math.cos(oy) * pose['x'] - math.sin(oy) * pose['y'],
                    org[1] + math.sin(oy) * pose['x'] + math.cos(oy) * pose['y'],
                    org[2] + pose['z']])
    yaw = (org[3] + pose['yaw'] + 180.0) % 360.0 - 180.0
    return pos, pose['roll'], pose['pitch'], yaw


def bundle_stats(rays):
    dirs = np.array([r['direction'] for r in rays])
    origins = np.array([r['origin'] for r in rays])
    # angular spread: max pairwise angle between directions
    max_pair = 0.0
    for i in range(len(dirs)):
        for j in range(i + 1, len(dirs)):
            c = float(np.clip(abs(dirs[i] @ dirs[j]), -1, 1))
            max_pair = max(max_pair, math.degrees(math.acos(c)))
    baseline = max(float(np.linalg.norm(origins[i] - origins[j]))
                   for i in range(len(origins)) for j in range(i + 1, len(origins)))
    return max_pair, baseline, origins, dirs


def main():
    # shipped pre-fix snapshot: this is the code the audited run executed
    module = harness.load_position_module(harness.SHIPPED_SNAPSHOT)
    node = harness.make_node(module)
    rows = [json.loads(line) for line in open(EPISODE)]

    fallback_calls = []
    orig_3d = node._intersect_rays_3d
    orig_pair = node._intersect_rays_pairwise

    def wrapped_3d(rays):
        # replicate A for cond reporting, then call the real code
        A = np.zeros((3, 3)); b = np.zeros(3)
        for ray in rays:
            o, d = ray['origin'], ray['direction']
            d = d / np.linalg.norm(d)
            w = ray.get('weight', 1.0)
            P = np.eye(3) - np.outer(d, d)
            A += w * P
            b += w * (P @ o)
        cond = float(np.linalg.cond(A))
        out = orig_3d(rays)
        spread, baseline, origins, dirs = bundle_stats(rays)
        ts = []
        if out is not None:
            ts = [float(np.dot(out - o, d)) for o, d in zip(origins, dirs)]
        fallback_calls.append(dict(n=len(rays), cond=cond, spread=spread,
                                   baseline=baseline, sol=out, ts=ts,
                                   weights=[float(r.get('weight', 1.0)) for r in rays]))
        return out

    def wrapped_pair(rays):
        out = orig_pair(rays)
        if out is not None:
            # was it produced by the pairwise branch or by the 3-D fallback?
            pass
        return out

    node._intersect_rays_3d = wrapped_3d
    node._intersect_rays_pairwise = wrapped_pair

    for step, row in enumerate(rows):
        obs = row['observation']
        pos, roll, pitch, yaw = map_pose(obs['pose'])
        t = obs['t']
        harness.set_pose(node, t, pos, roll, pitch, yaw)
        for cam in ('front_left', 'front_right', 'down_left', 'down_right'):
            w, h = IMG_SIZE[cam]
            dets = []
            for d in obs['detections'].get(cam, []):
                bb = d.get('bbox')
                if not bb:
                    continue
                dets.append(harness.FakeDet(d['class_id'],
                                            (bb[0] + bb[2]) / 2 * w,
                                            (bb[1] + bb[3]) / 2 * h, d['conf']))
            if dets:
                node._process_detection(harness.FakeDetectionArray(dets, t), cam)

    print(f'total _intersect_rays_3d calls: {len(fallback_calls)}')
    spreads = np.array([c['spread'] for c in fallback_calls])
    conds = np.array([c['cond'] for c in fallback_calls])
    print('direction spread [deg]: ',
          'min=%.3f p10=%.3f median=%.3f p90=%.3f max=%.3f' % (
              spreads.min(), np.percentile(spreads, 10), np.median(spreads),
              np.percentile(spreads, 90), spreads.max()))
    print('cond(A): median=%.3g p90=%.3g max=%.3g ; frac(cond<1e5)=%.3f' % (
        np.median(conds), np.percentile(conds, 90), conds.max(), (conds < 1e5).mean()))
    sols = [c for c in fallback_calls if c['sol'] is not None]
    print('calls returning a solution: %d / %d (%.1f%%)' % (
        len(sols), len(fallback_calls), 100 * len(sols) / len(fallback_calls)))

    ghosts = 0; behind = 0; far = 0; errs = [] ; dveh = []
    # nearest recorded vehicle pose for ghost metric
    vehs = []
    for r in rows:
        p, *_ = map_pose(r['observation']['pose'])
        vehs.append(p)
    for c in sols:
        s = c['sol']
        d = min(math.dist(s, v) for v in vehs)
        dveh.append(d)
        errs.append(min(math.dist(s, g) for g in GT_DRUMS))
        if d < 1.0:
            ghosts += 1
        if c['ts'] and min(c['ts']) <= 0.0:
            behind += 1
        if np.linalg.norm(s - vehs[0]) > 50:
            far += 1
    dveh = np.array(dveh); errs = np.array(errs)
    print()
    print('accepted fallback solutions: n=%d' % len(sols))
    print('  ghost (within 1 m of a recorded vehicle pose): %d (%.1f%%)' % (ghosts, 100 * ghosts / len(sols)))
    print('  has at least one ray with t<=0 (behind camera): %d (%.1f%%)' % (behind, 100 * behind / len(sols)))
    print('  distance to nearest vehicle pose: median=%.2f p10=%.2f p90=%.2f max=%.2f' % (
        np.median(dveh), np.percentile(dveh, 10), np.percentile(dveh, 90), dveh.max()))
    print('  GT error (nearest drum): median=%.2f  min=%.2f  max=%.2f' % (
        np.median(errs), errs.min(), errs.max()))
    print()
    print('sample calls (spread deg, cond, d_veh, GT err, min t, sol):')
    for c in fallback_calls[:6]:
        if c['sol'] is None:
            print('  spread=%.3f cond=%.3g -> None' % (c['spread'], c['cond']))
            continue
        s = c['sol']
        print('  spread=%6.3f cond=%9.3g d_veh=%6.2f GTerr=%6.2f min_t=%9.2f sol=(%6.2f,%6.2f,%6.2f)' % (
            c['spread'], c['cond'], min(math.dist(s, v) for v in vehs),
            min(math.dist(s, g) for g in GT_DRUMS), min(c['ts']),
            s[0], s[1], s[2]))
    print()
    print('calls with spread<1 deg: %d  (median cond %.3g, median d_veh %.2f m)' % (
        (spreads < 1).sum(), np.median(conds[spreads < 1]) if (spreads < 1).any() else -1,
        np.median([min(math.dist(c['sol'], v) for v in vehs) for c in sols
                   if c['spread'] < 1]) if any(c['spread'] < 1 for c in sols) else -1))
    print('calls with spread<0.3 deg: %d' % (spreads < 0.3).sum())
    np.save('/tmp/spreads.npy', spreads)
    np.save('/tmp/conds.npy', conds)


if __name__ == '__main__':
    main()
