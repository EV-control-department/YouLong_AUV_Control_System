"""Replay the RECORDED detections of 2026-10-21T16-06-10_mission through the real
position.py estimator and compare published positions with the scene ground truth.

Input : youlong/episodes/2026-10-21T16-06-10_mission/decisions.jsonl
        (45 decision snapshots; each has map pose + normalized YOLO bboxes)
Code  : workspace_auv/src/uv_perception/uv_perception/position.py (unmodified,
        imported with stub ROS modules by harness.py)

Why this is a valid repro: the estimator is memoryless except for ray_history /
object_memory, which this script feeds in the same order the node receives them
(front_left then front_right then down_* per snapshot).  Snapshots are 4-60 s
apart, i.e. a SPARSE sampling of the real 10 Hz stream, so this replay is a
*lower bound* on the instance explosion (fewer rays than the real run).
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
GT = {
    'blue_drump': [(24.0, 3.6, 1.45)],
    'red_drump': [(24.0, 1.2, 1.45), (24.0, -1.2, 1.45), (24.0, -3.6, 1.45)],
    'gate_red_stick': [(16.0, 1.25, 1.1)],
    'gate_green_stick': [(16.0, 2.75, 1.1)],
    'red_stick': [(13.0, 0.0, 1.2)],
    'yellow_stick': [(11.5, 0.0, 1.58)],
    'blue_stick': [(6.0, 0.0, 1.55)],
    'yellow_flag': [(6.0, 0.0, 0.8)],
}


def map_pose(pose):
    org = pose['origin']
    oy = math.radians(org[3])
    pos = np.array([org[0] + math.cos(oy) * pose['x'] - math.sin(oy) * pose['y'],
                    org[1] + math.sin(oy) * pose['x'] + math.cos(oy) * pose['y'],
                    org[2] + pose['z']])
    yaw = (org[3] + pose['yaw'] + 180.0) % 360.0 - 180.0
    return pos, pose['roll'], pose['pitch'], yaw


def replay(module_path, label):
    print('#' * 100)
    print('#', label)
    print('#' * 100)
    module = harness.load_position_module(module_path)
    node = harness.make_node(module)
    rows = [json.loads(line) for line in open(EPISODE)]

    print(f'{"step":>4} {"veh map pose":>26} {"instances":>9} {"hist_keys":>9} '
          f'{"added":>6} {"skip":>6} {"pub":>4}  published red_drump (err_GT, d_veh)')
    for step, row in enumerate(rows):
        obs = row['observation']
        pos, roll, pitch, yaw = map_pose(obs['pose'])
        t = obs['t']
        harness.set_pose(node, t, pos, roll, pitch, yaw)
        for cam in ('front_left', 'front_right', 'down_left', 'down_right'):
            dets = []
            w, h = IMG_SIZE[cam]
            for d in obs['detections'].get(cam, []):
                bbox = d.get('bbox')
                if not bbox:
                    continue
                px = (bbox[0] + bbox[2]) / 2.0 * w
                py = (bbox[1] + bbox[3]) / 2.0 * h
                dets.append(harness.FakeDet(d['class_id'], px, py, d['conf']))
            if dets:
                node._process_detection(harness.FakeDetectionArray(dets, t), cam)
        node._clock.t = t
        node._broadcast_objects()
        pub = node.pub_objects.msgs[-1].objects
        reds = [o for o in pub if o.class_name == 'red_drump']
        reds_txt = ' '.join(
            f'(i{o.instance_id}: e={min(math.dist((o.world_x, o.world_y, o.world_z), g) for g in GT["red_drump"]):.1f}'
            f' dv={math.dist((o.world_x, o.world_y, o.world_z), pos):.2f})'
            for o in reds[:3])
        red_ids = [i for (c, cp, i) in node.object_memory if c == 4]
        print(f'{step:>4} ({pos[0]:6.2f},{pos[1]:6.2f},{pos[2]:5.2f}) '
              f'{len(red_ids):>9} {len(node.ray_history):>9} '
              f'{node._ray_added_total:>6} {node._ray_skipped_baseline:>6} {len(pub):>4}  {reds_txt}')

    print()
    print('=== final state ===')
    print('object_memory keys :', len(node.object_memory))
    print('ray_history keys   :', len(node.ray_history))
    print('next_instance_id   :', node._next_instance_id)
    print('ray added/skipped  :', node._ray_added_total, '/', node._ray_skipped_baseline)
    print('intersect attempts/fails:', node._intersect_attempts, '/', node._intersect_fails)
    print('pair rejects b/p   :', node._pair_rejected_baseline, '/', node._pair_rejected_parallax)

    # Ghost statistics over every red_drump instance that ever got a position
    print()
    print('=== red_drump instance positions vs GT (object_memory) ===')
    errs, dvehs, rays = [], [], []
    for (cid, cp, iid), data in sorted(node.object_memory.items()):
        if cid != 4:
            continue
        p = data['position']
        errs.append(min(math.dist(p, g) for g in GT['red_drump']))
        # vehicle position at end of run for d_veh is not meaningful for all;
        # compute nearest recorded vehicle pose instead
        dvehs.append(min(math.dist(p, np.array([r['observation']['pose']['origin'][0] +
                                                r['observation']['pose']['x'],
                                                r['observation']['pose']['origin'][1] +
                                                r['observation']['pose']['y'],
                                                r['observation']['pose']['origin'][2] +
                                                r['observation']['pose']['z']]))
                         for r in rows[::5]))
        rays.append(data['observations'])
    errs, dvehs, rays = map(np.array, (errs, dvehs, rays))
    print(f'n={len(errs)}  GT error: median={np.median(errs):.2f} m  min={errs.min():.2f}  max={errs.max():.2f}')
    print(f'           dist to nearest recorded vehicle pose: median={np.median(dvehs):.2f} m '
          f'p10={np.percentile(dvehs,10):.2f} p90={np.percentile(dvehs,90):.2f}')
    print(f'           observations(rays) per instance: median={np.median(rays):.0f} '
          f'max={rays.max():.0f}  n_with_3rays={(rays==3).sum()}')
    print(f'           fraction with d_veh < 1 m: {(dvehs<1).mean()*100:.0f}%')


def main():
    replay(harness.SHIPPED_SNAPSHOT, 'SHIPPED snapshot (front matrix 180 deg wrong)')
    print()
    replay(None, 'EXTRINSIC-FIXED tracked position.py')


if __name__ == '__main__':
    main()
