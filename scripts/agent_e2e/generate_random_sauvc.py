"""Offline scenario authoring; never imported by the online mission agent."""
import argparse
import copy
import json
import random
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml


def generate(seed, scene_out, profile_out, manifest_out, hard=False):
    repo = Path(__file__).resolve().parents[2]
    source = repo / 'workspace_sim/src/stonefish_ros2/Data/sauvc_2026_finals_agent_relocated.scn'
    template = repo / 'workspace_auv/src/uv_agent/config/sauvc_finals_profile.yaml'
    for path in (scene_out, profile_out, manifest_out):
        if path.exists():
            raise FileExistsError(path)
    rng = random.Random(seed)
    gate_y = round(rng.choice([-1, 1]) * rng.uniform(1.8, 2.6), 3)
    orange_x = round(rng.uniform(4.5, 7.5), 3)
    colors = ['red', 'blue', 'yellow']
    rng.shuffle(colors)
    flare_x = {color: round(slot + rng.uniform(-.25, .25), 3)
               for color, slot in zip(colors, (9.2, 10.8, 12.5))}
    drum_y = [-3.6, -1.2, 1.2, 3.6]
    rng.shuffle(drum_y)
    flare_xy = {color: (x, 0.0) for color, x in flare_x.items()}
    if hard:
        cluster_rng = random.Random(seed ^ 0x48415244)
        flare_xy = {
            'red': (round(cluster_rng.uniform(14.9, 15.3), 3), round(gate_y-cluster_rng.uniform(.42, .50), 3)),
            'blue': (round(cluster_rng.uniform(15.8, 16.1), 3), round(gate_y+cluster_rng.uniform(.42, .50), 3)),
            'yellow': (round(cluster_rng.uniform(16.5, 16.8), 3), round(gate_y-cluster_rng.uniform(.38, .44), 3)),
        }
    tree = ET.parse(source, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    root = tree.getroot()
    nodes = {n.get('name'): n for n in root.findall('static')}

    def xyz(name):
        return list(map(float, nodes[name].find('world_transform').get('xyz').split()))

    anchors = {color: xyz('CommFlare' + color.title()) for color in colors}
    old_gate_y = (xyz('NavGateLeftRed')[1] + xyz('NavGateRightGreen')[1]) / 2
    old_orange = xyz('OrangeFlareBody')
    for name, node in nodes.items():
        transform = node.find('world_transform')
        if transform is None:
            continue
        p = xyz(name)
        if name.startswith('NavGate'):
            p[1] += gate_y - old_gate_y
        elif name.startswith('OrangeFlare'):
            p[0] += orange_x - old_orange[0]
            p[1] -= old_orange[1]  # Keep physical edge offsets about centre y=0.
        elif name.startswith('Drum'):
            p[1] = drum_y[['DrumBlue', 'DrumRed1', 'DrumRed2', 'DrumRed3'].index(name)]
        else:
            for color, anchor in anchors.items():
                if name.startswith('CommFlare' + color.title()) or name == 'GolfBall' + color.title():
                    p[0] += flare_xy[color][0] - anchor[0]
                    p[1] += flare_xy[color][1] - anchor[1]
                    break
        transform.set('xyz', ' '.join(f'{value:.3f}' for value in p))

    profile = copy.deepcopy(yaml.safe_load(template.read_text()))
    profile['name'] = (f'sauvc_hard_low_precision_{seed}' if hard
                       else f'sauvc_random_centerline_seed_{seed}')
    survey = profile['survey']
    survey['source'] = f'static_prelaunch_rounded_survey_seed_{seed}'
    survey['gate']['y'] = round(gate_y * 2) / 2
    if hard:
        survey['gate'].update(y=float(round(gate_y)), x_error_m=1.5, y_error_m=1.0)
    for obstacle in survey['obstacles']:
        color = obstacle['name'].split('_')[0]
        actual = (orange_x, 0.0) if color == 'orange' else flare_xy[color]
        grid = 1 if hard else .5
        obstacle['x'], obstacle['y'] = (float(round(v/grid)*grid) for v in actual)
        if hard:
            obstacle['error_m'] = 1.0 if color == 'orange' else 1.25
        assert sum((actual[i]-obstacle[k])**2 for i, k in enumerate(('x', 'y'))) <= obstacle['error_m']**2
    bypass = 2.0 if hard else 1.35
    profile['mission']['bypass_y'] = -bypass if gate_y > 0 else bypass
    manifest = {
        'seed': seed, 'hard': hard, 'offline_authoring_only': True,
        'source_scene': str(source.relative_to(repo)),
        'scene': str(scene_out), 'profile': str(profile_out),
        'sampling': {'gate_y_absolute_range_m': [1.8, 2.6], 'orange_x_range_m': [4.5, 7.5],
                     'communication_x_slots_m': [9.2, 10.8, 12.5], 'slot_jitter_m': .25,
                     'all_flare_center_y_m': 0, 'drum_order': 'shuffled'},
        'gate_center_xy': [16, gate_y], 'orange_center_xy': [orange_x, 0],
        'communication_centers_xy': flare_xy,
        'drum_y_by_name': dict(zip(['DrumBlue', 'DrumRed1', 'DrumRed2', 'DrumRed3'], drum_y)),
        'survey_gate_xy': [16, survey['gate']['y']],
        'bypass_y': profile['mission']['bypass_y'],
        'runtime_scene_truth_input': False,
    }
    assert abs(gate_y - survey['gate']['y']) <= survey['gate']['y_error_m']
    assert xyz('OrangeFlareBody')[1] == 0
    assert all(abs(xyz('CommFlare' + c.title())[1]-flare_xy[c][1]) < .001 for c in colors)
    if hard:
        manifest['sampling']['all_flare_center_y_m'] = 'orange only; communication flares cluster about gate'
        margin = min(abs(y-gate_y)-.30-.02 for x, y in flare_xy.values())
        assert margin > 0
        manifest['offline_level_centerline_lateral_margin_m'] = margin
    for path in (scene_out, profile_out, manifest_out):
        path.parent.mkdir(parents=True, exist_ok=True)
    tree.write(scene_out, encoding='utf-8', xml_declaration=True)
    profile_out.write_text('# Offline rounded pre-launch survey; not runtime ground truth.\n'
                           + yaml.safe_dump(profile, sort_keys=False))
    manifest_out.write_text(json.dumps(manifest, indent=2))
    return manifest


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed', type=int, required=True)
    parser.add_argument('--scene', type=Path, required=True)
    parser.add_argument('--profile', type=Path, required=True)
    parser.add_argument('--manifest', type=Path, required=True)
    parser.add_argument('--hard', action='store_true', help='Archived mode; use make_clear_gate_scene.py for a certified open passage.')
    args = parser.parse_args()
    if args.hard:
        parser.error('The old in-opening flare layout is archived. Use make_clear_gate_scene.py for the validated clear-gate layout.')
    print(json.dumps(generate(args.seed, args.scene, args.profile, args.manifest, args.hard), indent=2))
