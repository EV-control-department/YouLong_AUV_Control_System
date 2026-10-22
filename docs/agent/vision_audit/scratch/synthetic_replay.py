"""Synthetic 50-step replay of the real position.py pipeline.

Feed: 3 red drums + 1 blue drum of sauvc_2026_finals_flare_center.scn at their
scene coordinates, rendered to the two front cameras at 10 Hz while the vehicle
translates at 0.30 m/s (a survey-speed transit; the recorded run averaged
0.064 m/s), bbox-centre jitter 1.5 px, attitude jitter 0.2/0.5/0.3 deg.

Modes
  self_consistent : pixels are produced with the SAME optical_to_body that
                    position.py uses.  This isolates the estimator's own defects.
  faithful        : pixels are produced with the documented extrinsic
                    T_b_front_cam (the convention the recorded YOLO boxes match,
                    verified in verify_extrinsics_pixels.py) while position.py
                    still uses its own matrix -> reproduces the shipped system.
  faithful_fixed  : same pixels, but the node is additionally patched (see
                    position_patched.py) to use the documented extrinsic.
Every mode runs the REAL PositionNode methods through _process_detection.

Instrumentation: _associate_ray is wrapped (pre-state / returned id / outcome),
_intersect_rays_3d is wrapped (fallback calls, cond, t_i).
"""
from __future__ import annotations

import importlib.util
import math
import sys

import numpy as np

import harness

REPO = '/home/origin/YouLong_AUV_Control_System'
CORRECT_FRONT = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], dtype=float)
WORLD = {
    'blue_drump': [(24.0, 3.6, 1.45)],
    'red_drump': [(24.0, 1.2, 1.45), (24.0, -1.2, 1.45), (24.0, -3.6, 1.45)],
}
START = np.array([17.0, 1.97, 1.0])       # target-region entry, z~1.0 m
DT = 0.1
N_STEPS = 50
SPEED = 0.30                              # m/s along +x
JITTER_PX = 1.5


def load_patched(path=None):
    p = path or (REPO + '/docs/agent/vision_audit/scratch/position_patched.py')
    spec = importlib.util.spec_from_file_location('position_patched', p)
    m = importlib.util.module_from_spec(spec)
    sys.modules['position_patched'] = m
    spec.loader.exec_module(m)
    return m


class Tracker:
    def __init__(self):
        self.calls = 0
        self.new = 0
        self.dropped = 0
        self.phase2 = 0
        self.phase3_same = 0
        self.phase3_fill = 0
        self.new_ids = []
        self.max_cos_at_call = []
        self.n_incomplete_at_call = []
        self.fallback_calls = 0
        self.fallback_cond = []
        self.fallback_ts = []
        self.pair_rejects = []  # (b, p) snapshot deltas

    def wrap(self, node):
        orig = node._associate_ray
        orig3d = node._intersect_rays_3d
        origpair = node._intersect_rays_pairwise

        def assoc(class_id, camera_pair, ray_origin, v_world):
            pre_complete = set()
            pre_incomplete = set()
            for (cid, cp, iid), data in node.object_memory.items():
                if cid == class_id and cp == camera_pair:
                    pre_complete.add(iid)
            for (cid, cp, iid) in node.ray_history:
                if cid == class_id and cp == camera_pair and iid not in pre_complete:
                    pre_incomplete.add(iid)
            # max cos over stored positions (phase-2 score)
            best = -2.0
            for iid in pre_complete:
                data = node.object_memory.get((class_id, camera_pair, iid))
                if not data:
                    continue
                d = data['position'] - ray_origin
                n = np.linalg.norm(d)
                if n > 1e-9:
                    best = max(best, float(np.dot(v_world, d / n)))
            iid = orig(class_id, camera_pair, ray_origin, v_world)
            self.calls += 1
            self.max_cos_at_call.append(best)
            if iid is None:
                self.dropped += 1
                return None
            self.n_incomplete_at_call.append(len(pre_incomplete))
            if iid not in pre_complete and iid not in pre_incomplete:
                self.new += 1
                self.new_ids.append(iid)
            elif iid in pre_incomplete:
                if best > math.cos(math.radians(node._angle_match_threshold)):
                    self.phase3_same += 1
                else:
                    self.phase3_fill += 1
            else:
                self.phase2 += 1
            return iid

        def fallback(rays):
            out = orig3d(rays)
            self.fallback_calls += 1
            A = np.zeros((3, 3)); b = np.zeros(3)
            for r in rays:
                d = r['direction'] / np.linalg.norm(r['direction'])
                P = np.eye(3) - np.outer(d, d)
                A += P; b += P @ r['origin']
            self.fallback_cond.append(float(np.linalg.cond(A)))
            if out is not None:
                self.fallback_ts.append([float(np.dot(out - r['origin'], r['direction'])) for r in rays])
            return out

        def pair(rays):
            b0, p0 = node._pair_rejected_baseline, node._pair_rejected_parallax
            out = origpair(rays)
            self.pair_rejects.append((node._pair_rejected_baseline - b0,
                                      node._pair_rejected_parallax - p0))
            return out

        node._associate_ray = assoc
        node._intersect_rays_3d = fallback
        node._intersect_rays_pairwise = pair


def run(module, optical_render=None, patched_extrinsic=False, n_steps=N_STEPS,
        speed=SPEED, seed=7, verbose=True, lateral_start=None, lateral_speed=0.0,
        start=None):
    harness._install_stubs()
    node = harness.make_node(module)
    if patched_extrinsic:
        for cam in ('front_left', 'front_right'):
            node._cam_params[cam]['optical_to_body'] = CORRECT_FRONT
    rng = np.random.default_rng(seed)
    tr = Tracker(); tr.wrap(node)
    render = optical_render  # None => same as node (self-consistent)

    history = []
    for step in range(n_steps):
        t = step * DT
        base = np.asarray(START if start is None else start, dtype=float)
        pos = base + np.array([speed * t, 0.0, 0.0])
        if lateral_start is not None and step >= lateral_start:
            pos = base + np.array([speed * lateral_start * DT,
                                    lateral_speed * (step - lateral_start) * DT, 0.0])
        roll = rng.normal(0, 0.2)
        pitch = -3.0 + rng.normal(0, 0.5)
        yaw = 0.5 + rng.normal(0, 0.3)
        R = harness.rot_body_to_world(roll, pitch, yaw)
        harness.set_pose(node, t, pos, roll, pitch, yaw)
        for cam in ('front_left', 'front_right'):
            dets = []
            for cls, pts in WORLD.items():
                for wp in pts:
                    pr = harness.project(node, cam, pos, R, np.array(wp), optical_to_body=render)
                    if pr is None:
                        continue
                    px = pr[0] + rng.normal(0, JITTER_PX)
                    py = pr[1] + rng.normal(0, JITTER_PX)
                    dets.append(harness.FakeDet(4 if cls == 'red_drump' else 0, px, py, 0.95))
            node._process_detection(harness.FakeDetectionArray(dets, t), cam)
        # publish snapshot
        node._clock.t = t
        node._broadcast_objects()
        pub = node.pub_objects.msgs[-1].objects
        history.append(dict(step=step, t=t, pos=pos.copy(),
                            n_instances={c: len({iid for (cid, cp, iid) in node.ray_history if cid == c}) for c in (4, 0)},
                            pub=[dict(name=o.class_name, iid=o.instance_id,
                                      world=np.array([o.world_x, o.world_y, o.world_z]),
                                      nobs=o.num_observations) for o in pub],
                            rays=node._ray_added_total,
                            skipped=node._ray_skipped_baseline,
                            attempts=node._intersect_attempts))
    if verbose:
        print(f'{"step":>4} {"t":>4} {"added":>6} {"skip":>6} {"red_inst":>8} {"blu_inst":>8}  published')
        for h in history:
            if h['step'] % 5 == 0 or h['step'] == n_steps - 1:
                pubs = ' '.join(
                    f"{p['name']}[{p['iid']}]GTerr={min(math.dist(p['world'], g) for g in WORLD.get(p['name'], [(1e9, 0, 0)])):.1f}"
                    f"/dv={math.dist(p['world'], h['pos']):.2f}" for p in h['pub'])
                print(f"{h['step']:>4} {h['t']:>4.1f} {h['rays']:>6} {h['skipped']:>6} "
                      f"{h['n_instances'][4]:>8} {h['n_instances'][0]:>8}  {pubs}")

    # ---- summary -----------------------------------------------------------
    print()
    print(f'mode: render={ "code-mirror" if optical_render is None else "documented" } '
          f'estimator={ "code-mirror" if not patched_extrinsic else "documented" }')
    nrays = node._ray_added_total
    print(f'  rays added={nrays}  skipped_by_MIN_BASELINE={node._ray_skipped_baseline} '
          f'({100*node._ray_skipped_baseline/max(1,nrays+node._ray_skipped_baseline):.0f}% dropped)')
    print(f'  red_drump instances={len({iid for (c,cp,iid) in node.ray_history if c==4})} '
          f'(max id={max((iid for (c,cp,iid) in node.ray_history if c==4), default=-1)})')
    print(f'  blue_drump instances={len({iid for (c,cp,iid) in node.ray_history if c==0})}')
    print(f'  _associate_ray calls={tr.calls}  new-instance={tr.new} '
          f'({100*tr.new/max(1,tr.calls):.1f}% of rays)  dropped={tr.dropped}  '
          f'phase2-hit={tr.phase2} phase3-direction={tr.phase3_same} '
          f'phase3-fill={tr.phase3_fill}')
    print(f'  fallback(_intersect_rays_3d) calls={tr.fallback_calls} of '
          f'{node._intersect_attempts} attempts')
    if tr.fallback_cond:
        conds = np.array(tr.fallback_cond)
        print(f'  cond(A): median={np.median(conds):.3g}  frac(cond<1e5)='
              f'{100*np.mean(conds<1e5):.1f}%')
    if tr.fallback_ts:
        behind = np.mean([min(t) <= 0 for t in tr.fallback_ts])
        print(f'  fallback solutions with a ray behind (t<=0): {100*behind:.1f}%')
    rej_b = sum(x[0] for x in tr.pair_rejects); rej_p = sum(x[1] for x in tr.pair_rejects)
    print(f'  pair-gate rejects: baseline={rej_b} parallax={rej_p}')
    # ghost statistics over published snapshots
    allpub = [(h, p) for h in history for p in h['pub']]
    if allpub:
        dv = np.array([math.dist(p['world'], h['pos']) for h, p in allpub])
        errs = {'red_drump': [], 'blue_drump': []}
        for h, p in allpub:
            gts = WORLD.get(p['name'])
            if gts:
                errs[p['name']].append(min(math.dist(p['world'], g) for g in gts))
        print(f'  published objects: n={len(allpub)}  ghost(d<1m)={100*np.mean(dv<1.0):.1f}%  '
              f'median d_veh={np.median(dv):.2f} m')
        for k, v in errs.items():
            if v:
                print(f'    {k}: n={len(v)} GT error median={np.median(v):.2f} m '
                      f'max={np.max(v):.2f} m')
    return dict(node=node, tracker=tr, history=history)


def main():
    shipped = harness.load_position_module(harness.SHIPPED_SNAPSHOT)
    fixed = harness.load_position_module()          # tracked file (extrinsic fixed 16:35)
    patched = load_patched()

    print('#' * 90)
    print('# A) self-consistent pixels (isolates the estimator from the extrinsic bug)')
    print('#' * 90)
    run(fixed, optical_render=None)

    print()
    print('#' * 90)
    print('# B) shipped snapshot (180deg front matrix) on documented pixels')
    print('#' * 90)
    run(shipped, optical_render=CORRECT_FRONT)

    print()
    print('#' * 90)
    print('# C) patched estimator on the same documented pixels (extrinsic fixed too)')
    print('#' * 90)
    run(patched, optical_render=CORRECT_FRONT)

    print()
    print('#' * 90)
    print('# D) patched estimator, explicit documented extrinsic')
    print('#' * 90)
    run(patched, optical_render=CORRECT_FRONT, patched_extrinsic=True)


if __name__ == '__main__':
    main()
