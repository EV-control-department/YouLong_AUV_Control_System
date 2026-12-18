#!/usr/bin/env python3
"""Build disposable, fully labelled Stonefish scenes without changing source assets."""
import argparse
import copy
import importlib.util
import json
from pathlib import Path
import random
import xml.etree.ElementTree as ET

import numpy as np

REPO = Path(__file__).resolve().parents[2]
ARENA = REPO / 'sauvc_stonefish/sauvc_stonefish'
NAMES = ['blue_drump', 'blue_stick', 'gate_green_stick', 'gate_red_stick',
         'red_drump', 'red_stick', 'yellow_flag', 'yellow_stick',
         'golf_ball', 'start_frame', 'pinger']
CLASS = {'gate_red_stick': 3, 'gate_green_stick': 2, 'orange_obstacle': 6,
         'flare_blue': 1, 'flare_red': 5, 'flare_yellow': 7,
         'start_frame': 9, 'pinger_housing': 10}


def load_generator():
    spec = importlib.util.spec_from_file_location('arena_generator', ARENA/'tools/generate_scene.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def split_gate(g, body, cfg):
    """Each post includes all its colour bands; feet and crossbar stay background."""
    groups = {name: g.Mesh() for name in ('gate_red_stick', 'gate_green_stick', 'gate_support')}
    width, thick = cfg['gate']['clear_width'], cfg['gate']['post_thickness']
    for face, uv in zip(body.visual.f, body.visual.uv):
        verts = [body.visual.v[i] for i in face]
        # Each source box is separate, so side faces also identify their component.
        ys = [v[1] for v in verts]
        xs = [v[0] for v in verts]
        post = (max(abs(x) for x in xs) <= thick/2 + 1e-6
                and min(abs(y) for y in ys) >= width/2 - 1e-6
                and max(ys)-min(ys) <= thick+1e-6 and min(ys)*max(ys)>0)
        name = ('gate_red_stick' if sum(ys) > 0 else 'gate_green_stick') if post else 'gate_support'
        mesh = groups[name]
        offset = len(mesh.v)
        mesh.v.extend(verts)
        mesh.face(tuple(range(offset, offset+len(face))), uv=copy.deepcopy(uv))
    return [g.Body(name, body.anchor, mesh, material=body.material,
                   texture=body.texture, scenes=('finals',)) for name, mesh in groups.items()]


def make_scene(out, index):
    g = load_generator()
    rng = random.Random(20261022 + index)
    cfg = json.loads((ARENA/'config/arena.json').read_text())
    cfg['gate']['x'] = rng.uniform(14.3, 17.1)
    cfg['gate']['y'] = rng.uniform(-1.5, 1.5)
    for f in cfg['flares']:
        f['x'] = rng.uniform(9, 18)
        f['y'] = rng.uniform(-5.5, 5.5)
    cfg['orange']['x'] = rng.uniform(4, 8)
    cfg['orange']['y'] = rng.uniform(-3, 3)
    drum_y = [-4.8, -2.4, 0, 2.4]
    rng.shuffle(drum_y)
    for d, y in zip(cfg['drums'], drum_y):
        d['x'] = rng.uniform(22.3, 24.1)
        d['y'] = y + rng.uniform(-.25, .25)
    cfg['simulation']['dynamic_golf_balls'] = False  # deterministic labels, no falling during capture
    folder = out/'scenes'/f'layout_{index:02d}'
    (folder/'meshes').mkdir(parents=True, exist_ok=True)
    bodies = []
    for b in g.build(cfg):
        if 'finals' not in b.scenes:
            continue
        bodies.extend(split_gate(g, b, cfg) if b.name == 'navigation_gate' else [b])
    root = ET.Element('scenario')
    template = ET.parse(ARENA/'data/scenarios/finals_environment.scn').getroot()
    for element in template:
        if element.tag != 'include':
            root.append(copy.deepcopy(element))
    root.find('.//sun').set('azimuth', str(rng.uniform(0, 360)))
    root.find('.//sun').set('elevation', str(rng.uniform(35, 80)))
    root.find('.//water').set('jerlov', str(rng.uniform(0, .6)))
    looks = copy.deepcopy(ET.parse(ARENA/'data/scenarios/finals_assets.scn').getroot().find('looks'))
    for look in looks:
        if 'texture' in look.attrib:
            look.set('texture', str(ARENA/'data'/look.get('texture')))
    root.append(looks)
    instances = []
    for i, body in enumerate(bodies):
        for suffix, mesh in [('visual', body.visual), ('collision', body.physical)]:
            g.export_obj(folder/'meshes'/f'{body.name}_{suffix}.obj', mesh)
        element = g.static_xml(root, body)
        for mesh in element.iter('mesh'):
            mesh.set('filename', str(folder/mesh.get('filename')))
        cid = CLASS.get(body.name)
        if body.name.startswith('drum_'):
            cid = 0 if body.name.endswith('blue') else 4
        elif body.name.startswith('golf_ball_'):
            cid = 8
        if cid is not None:
            verts = np.array([g.ned(g.vec(body.anchor, v)) for v in body.visual.v])
            instances.append({'name': body.name, 'class_id': cid,
                              # Stonefish 1.6 Obstacle::BuildGraphicalObject builds visual then physical.
                              'render_id': 2*i+2, 'center': ((verts.min(0)+verts.max(0))/2).tolist(),
                              'bounds': [verts.min(0).tolist(), verts.max(0).tolist()]})
    rig = g.child(root, 'animated', name='dataset_rig', type='empty', collisions='false')
    trajectory = g.child(rig, 'trajectory', type='manual')
    g.child(trajectory, 'keypoint', time='0', xyz='8 0 .6', rpy='0 0 0')
    g.child(rig, 'ros_subscriber', topic='/dataset/pose')
    for name, kind, topic in [('rgb', 'camera', '/dataset/rgb'), ('instance', 'segmentation', '/dataset/instance')]:
        sensor = g.child(rig, 'sensor', name=name, type=kind, rate='20')
        g.child(sensor, 'origin', xyz='0 0 0', rpy='0 0 0')
        g.child(sensor, 'specs', resolution_x='640', resolution_y='480', horizontal_fov='80')
        g.child(sensor, 'rendering', minimum_distance='.03', maximum_distance='40')
        g.child(sensor, 'ros_publisher', topic=topic)
    g.write_xml(folder/'capture.scn', root)
    split = 'train' if index < 7 else 'val' if index < 9 else 'test'
    info = {'layout': index, 'seed': 20261022+index, 'split': split, 'instances': instances, 'config': cfg}
    (folder/'instances.json').write_text(json.dumps(info, indent=2)+'\n')
    return info


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, default=REPO/'datasets/sauvc_segment_v1')
    parser.add_argument('--layouts', type=int, default=10)
    args = parser.parse_args()
    out = args.output.resolve()
    if list((out/'scenes').glob('layout_*/capture_report.json')):
        parser.error('Existing captures found; use a new --output directory to preserve dataset integrity')
    if args.layouts < 10:
        parser.error('At least 10 layouts required for independent train/val/test partitions')
    summaries = [make_scene(out, i) for i in range(args.layouts)]
    (out/'data.yaml').write_text('path: '+str(out)+'\ntrain: images/train\nval: images/val\ntest: images/test\nnames:\n'+''.join(f'  {i}: {n}\n' for i,n in enumerate(NAMES)))
    (out/'generation.json').write_text(json.dumps({'names': NAMES, 'layouts': len(summaries),
        'label_policy': 'one visible physical instance; black bands included; feet/crossbar background; balls fixed during capture',
        'render_id_contract': 'Local Stonefish runtime: 2*static_index+2; independently verify against projected instance centres',
        'splits': {s: [x['layout'] for x in summaries if x['split']==s] for s in ['train','val','test']}}, indent=2)+'\n')
    print(out)

if __name__ == '__main__':
    main()
