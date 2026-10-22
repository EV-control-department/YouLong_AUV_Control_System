"""Offline swept-volume certificate; never supplies waypoints to the agent.

Axis-aligned translation legs and a bounded-attitude vehicle envelope allow an
analytic AABB sweep, rather than sparse centre-point collision sampling.
"""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np


def rotation(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
                     [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
                     [-sp, cp*sr, cp*cr]])


def transform(element):
    if element is None:
        return np.eye(3), np.zeros(3)
    return (rotation([float(v) for v in element.get('rpy', '0 0 0').split()]),
            np.array([float(v) for v in element.get('xyz', '0 0 0').split()]))


def body_mesh_bounds(data_dir):
    root = ET.parse(data_dir/'xunyun_fixed.scn').getroot()
    points = []
    for part in root.findall('.//external_part'):
        mesh = part.find('physical/mesh')
        if mesh is None:
            continue
        vertices = np.array([[float(v) for v in line.split()[1:4]]
                             for line in (data_dir/mesh.get('filename')).read_text().splitlines()
                             if line.startswith('v ')]) * float(mesh.get('scale', 1))
        local_r, local_t = transform(part.find('physical/origin'))
        assembly_r, assembly_t = transform(part.find('compound_transform'))
        points.append((vertices @ local_r.T + local_t) @ assembly_r.T + assembly_t)
    # Enclose each rotating propeller by a sphere about its mounting origin.
    for actuator in root.findall('.//actuator'):
        propeller = actuator.find('propeller')
        if propeller is not None:
            _, center = transform(actuator.find('origin'))
            radius = float(propeller.get('diameter'))/2 + .02
            points.extend([center[None, :] - radius, center[None, :] + radius])
    vertices = np.concatenate(points)
    return vertices.min(axis=0), vertices.max(axis=0)


def static_box(node):
    dims = node.find('dimensions')
    shape = node.get('type')
    if shape == 'plane':
        return None
    if shape == 'box':
        half = np.array([float(v) for v in dims.get('xyz').split()])/2
    elif shape == 'cylinder':
        half = np.array([float(dims.get('radius'))]*2 + [float(dims.get('height'))/2])
    elif shape == 'sphere':
        half = np.full(3, float(dims.get('radius')))
    else:
        raise ValueError(f'Unsupported collision primitive: {shape}')
    r, center = transform(node.find('world_transform'))
    half = np.abs(r) @ half
    return center-half, center+half


def validate(scene, route, attitude_deg=5.0):
    nodes = {n.get('name'): n for n in ET.parse(scene).getroot().findall('static')}
    base_half = np.array([.60, .30, .25])
    lower, upper = body_mesh_bounds(scene.parent)
    assert np.all(lower >= -base_half) and np.all(upper <= base_half), 'vehicle envelope does not cover physical model'
    # |R_ii| <= 1 and each off-diagonal entry <= sin(a)+sin(a)^2
    # for independent roll, pitch and yaw bounded by a. This is an upper
    # bound for every attitude in the range, not just the eight corner angles.
    s = math.sin(math.radians(attitude_deg))
    off_diagonal_bound = s+s*s
    half = base_half + off_diagonal_bound*(base_half.sum()-base_half)
    boxes = {name: static_box(node) for name, node in nodes.items()}
    legs, minimum = [], float('inf')
    for start, end in zip(route, route[1:]):
        start, end = np.array(start), np.array(end)
        assert sum(abs(end-start) > 1e-6) <= 1, 'route leg must translate on only one map axis'
        lo, hi = np.minimum(start, end)-half, np.maximum(start, end)+half
        assert np.all(lo > [0, -8, 0]) and np.all(hi < [25, 8, 1.6]), 'pool boundary/surface/floor overlap'
        nearest, distance = '', float('inf')
        for name, box in boxes.items():
            if box is None:
                continue
            obstacle_lo, obstacle_hi = box
            separation = np.maximum(np.maximum(obstacle_lo-hi, lo-obstacle_hi), 0)
            gap = float(np.linalg.norm(separation))
            assert gap > 1e-6, f'swept vehicle overlaps {name}'
            if gap < distance:
                nearest, distance = name, gap
        minimum = min(minimum, distance)
        legs.append({'start': start.tolist(), 'end': end.tolist(),
                     'nearest_prop': nearest, 'minimum_clearance_m': distance})
    return {'offline_only': True, 'theoretical_passage_verified': True,
            'not_an_executed_trajectory': True,
            'scene': str(scene), 'base_vehicle_dimensions_m': (2*base_half).tolist(),
            'physical_vehicle_bounds_m': [lower.tolist(), upper.tolist()],
            'independent_attitude_bounds_deg': {'roll': attitude_deg, 'pitch': attitude_deg, 'yaw': attitude_deg},
            'attitude_envelope_half_extents_m': half.tolist(),
            'minimum_clearance_m': minimum, 'route': route, 'legs': legs}


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene', type=Path, required=True)
    parser.add_argument('--route', type=Path, required=True)
    parser.add_argument('--report', type=Path, required=True)
    args = parser.parse_args()
    report = validate(args.scene, json.loads(args.route.read_text()))
    args.report.write_text(json.dumps(report, indent=2))
    print(json.dumps(report, indent=2))
