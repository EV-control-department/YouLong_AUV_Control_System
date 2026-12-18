"""Image-backed gate evidence independent of the green-post YOLO label.

Never rewrites detector classes. Requires a red gate anchor, a same-view matched
post, green pixels and at least two dark bands. A bare coloured flare is not a
replacement gate post. Coordinates and evidence come only from the current image.
"""
import cv2
import numpy as np


def _green_bands(image, box):
    h, w = image.shape[:2]
    x1, y1, x2, y2 = box
    cx = (x1+x2)*.5*w
    half = max(1., (x2-x1)*w*.22)
    roi = image[max(0, int(y1*h)):min(h, int(y2*h)),
                max(0, int(cx-half)):min(w, int(cx+half)+1)]
    if roi.shape[0] < 24 or roi.shape[1] < 2:
        return None
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    green = ((hsv[:, :, 0] >= 45) & (hsv[:, :, 0] <= 88) &
             (hsv[:, :, 1] >= 70) & (hsv[:, :, 2] >= 35))
    green_rows = green.mean(axis=1) >= .35
    if green_rows.mean() < .35:
        return None
    brightness = np.median(hsv[:, :, 2], axis=1)
    reference = float(np.median(brightness[green_rows]))
    dark = brightness < .65*reference
    # Count interior dark bands bounded by green-bearing rows on both sides.
    bands = 0
    edges = np.diff(np.r_[False, dark, False].astype(int))
    starts, stops = np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)
    n = len(dark)
    for start, stop in zip(starts, stops):
        if (max(2, n*.025) <= stop-start <= n*.22 and start >= n*.06
                and stop <= n*.94 and green_rows[max(0,start-int(n*.1)):start].any()
                and green_rows[stop:min(n,stop+int(n*.1))].any()):
            bands += 1
    if bands < 2:
        return None
    return {'green_row_fraction': round(float(green_rows.mean()), 3), 'dark_bands': bands}


def image_gate_evidence(image, detections):
    """Return a normalized opening pair, or None. No survey/scene truth used."""
    red = [d for d in detections if d.get('class') == 'gate_red_stick'
           and d.get('conf', 0) >= .6 and d.get('bbox')]
    candidates = [d for d in detections if d.get('class') in
                  ('gate_green_stick', 'yellow_stick', 'blue_stick')
                  and d.get('conf', 0) >= .55 and d.get('bbox')]
    # Propose green columns directly from pixels as well: the network may
    # miss the green post entirely. Close only small vertical band gaps.
    height, width = image.shape[:2]
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (45, 70, 35), (88, 255, 255))
    closed = cv2.morphologyEx(mask, cv2.MORPH_CLOSE,
                             np.ones((max(3, int(height*.06)), 1), np.uint8))
    count, _, stats, _ = cv2.connectedComponentsWithStats(closed)
    for x, y, w, h, area in stats[1:count]:
        if h < height*.12 or w < 2 or w/h > .20 or area < h*1.5:
            continue
        box = [x/width, y/height, (x+w)/width, (y+h)/height]
        if _green_bands(image, box) is not None:
            # Prefer the direct pixel bounds over duplicate YOLO boxes.
            candidates = [d for d in candidates if abs(
                (d['bbox'][0]+d['bbox'][2]-box[0]-box[2])/2) > .025]
            candidates.append({'class': 'image_green_banded_post', 'bbox': box})
    matches = []
    for left in red:
        r = left['bbox']; rh = r[3]-r[1]; rc = (r[0]+r[2])/2
        if rh < .12:
            continue
        for right in candidates:
            g = right['bbox']; gh = g[3]-g[1]; gc = (g[0]+g[2])/2
            if (not .12 <= gc-rc <= .85 or not .8 <= gh/rh <= 1.25
                    or abs(g[1]-r[1]) > .12*rh or abs(g[3]-r[3]) > .12*rh
                    or (g[2]-g[0])/max(gh, 1e-6) > .22
                    or g[0] <= .005 or g[2] >= .995):
                continue
            appearance = _green_bands(image, g)
            if appearance is None:
                continue
            matches.append({'source': 'red_anchor_green_pixels_black_bands',
                            'red_bbox': r, 'green_bbox': g,
                            'green_detector_class': right['class'],
                            'center_error': round((rc+gc)/2-.5, 4),
                            'span': round(gc-rc, 4), **appearance})
    # Ambiguous multiple candidate structures do not establish an opening.
    return matches[0] if len(matches) == 1 else None
