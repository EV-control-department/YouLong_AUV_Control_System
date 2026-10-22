"""Author a gate-adjacent challenge with an independently certified open route."""
import copy
import json
from pathlib import Path
import random
import xml.etree.ElementTree as ET

import yaml

from validate_scene_passage import validate


def generate(repo, seed=3615778749):
    data = repo/'workspace_sim/src/stonefish_ros2/Data'
    configs = repo/'workspace_auv/src/uv_agent/config'
    out = repo/'youlong/tmp/clear_gate_3615778749'
    scene = data/f'sauvc_2026_finals_clear_gate_{seed}.scn'
    profile_path = configs/f'sauvc_clear_gate_{seed}_profile.yaml'
    if scene.exists() or profile_path.exists():
        raise FileExistsError('Refusing to overwrite an existing generated layout')
    tree = ET.parse(data/f'sauvc_2026_finals_hard_{seed}.scn',
                    parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
    root = tree.getroot()
    # Remove the added mid-pole weights and the old flat orange edge boxes.
    for node in root.findall('static'):
        name = node.get('name')
        if 'MidWeight' in name or name.startswith('OrangeFlareEdge'):
            root.remove(node)
    nodes = {n.get('name'): n for n in root.findall('static')}

    def xyz(name):
        return [float(v) for v in nodes[name].find('world_transform').get('xyz').split()]

    def place(node, point):
        node.find('world_transform').set('xyz', ' '.join(f'{v:.3f}' for v in point))
        node.find('world_transform').set('rpy', '0 0 0')

    gate_y = xyz('NavGateTop')[1]
    # Official diagram: 150cm outer width, 4cm posts; 100cm clear height.
    for name, y in [('NavGateLeftRed', gate_y-.73), ('NavGateRightGreen', gate_y+.73)]:
        nodes[name].find('dimensions').set('xyz', '.04 .04 1.04')
        place(nodes[name], [16, y, 1.08])
        for index, z in enumerate((.71, 1.01, 1.31)):
            band = copy.deepcopy(nodes[name])
            band.set('name', name+f'BlackBand{index}')
            band.find('dimensions').set('xyz', '.0405 .0405 .10')
            band.find('look').set('name', 'weight_black')
            place(band, [16, y, z])
            root.append(band)
    nodes['NavGateTop'].find('dimensions').set('xyz', '.04 1.50 .04')
    nodes['NavGateTop'].find('look').set('name', 'weight_black')
    place(nodes['NavGateTop'], [16, gate_y, .58])
    orange = nodes['OrangeFlareBody']
    orange.set('type', 'cylinder')
    orange.find('dimensions').attrib.clear()
    orange.find('dimensions').attrib.update(radius='.075', height='1.6')
    place(orange, [xyz('OrangeFlareBody')[0], 0, .8])
    place(nodes['OrangeFlareWeight'], [xyz('OrangeFlareBody')[0], 0, 1.575])
    rng = random.Random(seed ^ 0x434c4541)
    centers = {
        'red': [round(rng.uniform(15.2, 15.5), 3), round(rng.uniform(-.3, -.1), 3)],
        'blue': [round(rng.uniform(16.4, 16.7), 3), round(rng.uniform(4.0, 4.3), 3)],
        'yellow': [round(rng.uniform(17.6, 17.9), 3), round(rng.uniform(-.4, -.1), 3)],
    }
    for color, center in centers.items():
        for name, node in nodes.items():
            if name.startswith('CommFlare'+color.title()) or name == 'GolfBall'+color.title():
                place(node, center+[xyz(name)[2]])
    tree.write(scene, encoding='utf-8', xml_declaration=True)
    profile = yaml.safe_load((configs/f'sauvc_hard_{seed}_profile.yaml').read_text())
    profile['name'] = f'sauvc_clear_gate_low_precision_{seed}'
    profile['survey']['source'] = 'static_prelaunch_one_metre_grid_clear_gate_layout'
    for obstacle in profile['survey']['obstacles']:
        color = obstacle['name'].split('_')[0]
        if color in centers:
            obstacle.update(x=float(round(centers[color][0])), y=float(round(centers[color][1])))
    # Stage outside the uncertain flare cluster before lateral translation.
    profile['mission'].update(staging_x=13.0, bypass_y=-2.0)
    profile['mission']['stage_steps']['cross'] = 16
    profile_path.write_text('# Static coarse survey; actual scene coordinates are not fed to the agent.\n'
                            + yaml.safe_dump(profile, sort_keys=False))
    route = [[.7, 0, .8], [.7, -2, .8], [13, -2, .8], [13, 2, .8], [13, 2, 1.05], [20, 2, 1.05]]
    report = validate(scene, route)
    gate_leg = report['legs'][-1]
    assert gate_leg['minimum_clearance_m'] >= .10, gate_leg
    report.update(rulebook='https://sauvc.org/rulebook/',
                  rule_diagram='https://sauvc.org/rulebook/img/gate-2026.jpg',
                  clear_opening_width_m=1.42, clear_opening_height_m=1.0,
                  user_constraint='No communication flare inside the gate opening or reserved entry/exit corridor',
                  communication_centers_xy=centers, seed=seed)
    out.mkdir(parents=True, exist_ok=True)
    (out/'route_for_offline_validation_only.json').write_text(json.dumps(route, indent=2))
    (out/'passage_certificate.json').write_text(json.dumps(report, indent=2))
    mission = (configs/'missions/sauvc_2026_finals.txt').read_text()
    mission = mission.replace('near map x=14.3', 'specified by the CURRENT executive recommendation')
    mission += ('\nLOW-PRECISION, OPEN-GATE TRIAL\nThe orange flare centre lies on y=0. '
                'Communication flares are near the gate on its outside flanks; the gate opening '
                'and a physically traversable entry/exit corridor are left open. All pre-launch '
                'positions are rounded to a one-metre grid with 1.0-1.5m uncertainty. '
                'This layout guarantee is not a crossing certificate: current visual alignment '
                'and complete vehicle passage still require the normal independent evidence.\n')
    (configs/'missions/sauvc_2026_clear_gate_en.txt').write_text(mission)
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    generate(Path(__file__).resolve().parents[2])
