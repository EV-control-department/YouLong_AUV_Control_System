"""Bind primary VLM judgments to the supplied camera frame and stationary pose.

YOLO is advisory when this mode is active. Unknown or negative visual judgments
cannot be converted into a positive detector-based admission.
"""
import hashlib
import math
from .mission_guard import map_pose, wrap


def bind_assessment(perception, images, observed, fresh, *, allow_clipped_overhead=False):
    result = {'source': 'primary_vlm', 'gate': None, 'blue_drum': None}
    try:
        a, b = map_pose(observed), map_pose(fresh)
        if (not 0 <= fresh['t']-observed['t'] <= 30
                or math.dist(a[:3], b[:3]) > .12 or abs(wrap(a[3]-b[3])) > 3):
            result['invalid_reason'] = 'image expired or vehicle moved during inference'
            return result
    except (KeyError, ValueError, TypeError):
        return result
    result['frame_ids'] = {role: hashlib.sha256(data).hexdigest()
                           for role, data in zip(('front', 'down'), images or [])}
    for name, prefix, index in [('gate', 'front', 0), ('blue_drum', 'down', 1)]:
        raw = perception.get(name) if isinstance(perception, dict) else None
        if not isinstance(raw, dict) or len(images or []) <= index:
            continue
        view = raw.get('view')
        if (view not in (prefix+'_left', prefix+'_right')
                or (observed.get('model_image_layout') == 'single_left' and view != prefix+'_left')):
            continue
        entry = {'camera': view, 'stamp': hashlib.sha256(images[index]).hexdigest(),
                 'certainty': raw.get('certainty'), 'visible': raw.get('visible') is True,
                 'source': 'primary_vlm'}
        key = 'post_centers' if name == 'gate' else 'center'
        points = raw.get(key)
        if (isinstance(points, list) and len(points) == 2
                and all(type(v) in (int, float) and math.isfinite(v) and 0 <= v <= 1 for v in points)):
            entry[key] = points
        if name == 'gate':
            entry['opening_clear'] = raw.get('opening_clear') is True
        else:
            entry['clipped'] = raw.get('clipped') is True
            entry['edge'] = raw.get('edge') if raw.get('edge') in ('top','bottom','left','right') else 'none'
            entry['clipped_center_supported'] = (allow_clipped_overhead and raw.get('center_supported') is True)
            entry['overhead'] = raw.get('overhead') is True and (not entry['clipped'] or entry['clipped_center_supported'])
        result[name] = entry
    return result


def gate_pair(obs):
    value = obs.get('visual_assessment', {}).get('gate')
    if not value or not value['visible'] or not value.get('opening_clear') or value['certainty'] != 'high':
        return None
    points = value.get('post_centers', [])
    if len(points) != 2 or not .06 <= points[1]-points[0] <= .98:
        return None
    return dict(camera=value['camera'], stamp=value['stamp'], source='primary_vlm',
                center_error=sum(points)/2-.5, span=points[1]-points[0])
