"""Instance-mask geometry in original image pixels; no class-ID assumptions."""
import cv2
import numpy as np


POLE_NAMES = frozenset({'gate_red_stick', 'gate_green_stick', 'red_stick',
                        'blue_stick', 'yellow_stick', 'yellow_flag'})


def class_name(names, class_id):
    if isinstance(names, dict):
        return str(names.get(int(class_id), ''))
    return str(names[int(class_id)]) if 0 <= int(class_id) < len(names) else ''


def instance_geometry(polygon, name, image_shape, box):
    """Use a pole centreline for bearing; keep box-centre semantics for other props.

    A silhouette centroid is not a consistent 3-D landmark under occlusion.
    This function never interprets the whole-drum mask as a bucket opening.
    """
    h, w = image_shape[:2]
    poly = np.asarray(polygon, dtype=np.float32).reshape(-1, 2)
    if len(poly) < 3 or not np.isfinite(poly).all():
        return None
    poly[:, 0] = np.clip(poly[:, 0], 0, w-1)
    poly[:, 1] = np.clip(poly[:, 1], 0, h-1)
    mask = np.zeros((h, w), np.uint8)
    cv2.fillPoly(mask, [np.rint(poly).astype(np.int32)], 1)
    ys, xs = np.nonzero(mask)
    if len(xs) < 8:
        return None
    x1, y1, x2, y2 = map(float, box)
    center = [(x1+x2)/2, (y1+y2)/2]
    result = {'class': name, 'area_pixels': int(len(xs)),
              'truncated': bool(xs.min() <= 1 or ys.min() <= 1 or xs.max() >= w-2 or ys.max() >= h-2),
              'bearing_source': 'box_center', 'pixel': center}
    if name in POLE_NAMES and ys.max()-ys.min() >= 12:
        rows = np.arange(int(ys.min()+.2*np.ptp(ys)), int(ys.min()+.8*np.ptp(ys))+1)
        axis = [(float(y), float(np.median(np.flatnonzero(mask[y]))))
                for y in rows if mask[y].any()]
        if len(axis) >= 6:
            yy, xx = np.array(axis).T
            slope, intercept = np.polyfit(yy, xx, 1)
            cy = float((ys.min()+ys.max())/2)
            center = [float(np.clip(slope*cy+intercept, x1, x2)), cy]
            result.update(pixel=center, bearing_source='mask_centerline',
                          axis_slope=float(slope), axis_residual_px=float(np.median(abs(xx-(slope*yy+intercept)))))
    return result
