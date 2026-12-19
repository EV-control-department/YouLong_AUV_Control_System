"""12-class YOLO detect taxonomy for SAUVC 2027 (Mac Blender scene)."""

from __future__ import annotations

import cv2
import numpy as np

CLASS_NAMES = [
    "blue_drump",        # 0: drum_01_blue (matches SAUVC_sim52.pt / SAUVC_sim4302.pt)
    "blue_stick",        # 1: flare_blue
    "gate_green_stick",  # 2: navigation_gate green starboard post
    "gate_red_stick",    # 3: navigation_gate red port post
    "red_drump",         # 4: drum_02/03/04_red
    "red_stick",         # 5: flare_red
    "yellow_flag",       # 6: orange_obstacle (orange flare)
    "yellow_stick",      # 7: flare_yellow
]

BODY_TO_CLASS = {
    "flare_blue": 1,
    "gate_green_stick": 2,
    "gate_red_stick": 3,
    "flare_red": 5,
    "orange_obstacle": 6,
    "flare_yellow": 7,
}


def class_id_for_body(name: str) -> int | None:
    if name in BODY_TO_CLASS:
        return BODY_TO_CLASS[name]
    if name.startswith("drum_"):
        return 0 if "blue" in name else 4
    return None


def extract_yolo_boxes(
    mask: np.ndarray,
    instances: list[dict],
    min_pixels: int = 24,
    min_side_px: int = 5,
) -> list[str]:
    """Convert Stonefish uint16 segmentation mask -> YOLO detect lines."""
    h, w = mask.shape[:2]
    lines: list[str] = []
    for inst in instances:
        rid = int(inst["render_id"])
        cid = int(inst["class_id"])
        ys, xs = np.where(mask == rid)
        # Keep all 8 competition classes with clean pixel thresholds
        req_px = min_pixels
        if ys.size < req_px:
            continue
        x0, x1 = int(xs.min()), int(xs.max()) + 1
        y0, y1 = int(ys.min()), int(ys.max()) + 1
        bw, bh = x1 - x0, y1 - y0
        if bw < min_side_px or bh < min_side_px:
            continue
        cx = (x0 + x1) / (2.0 * w)
        cy = (y0 + y1) / (2.0 * h)
        nw = bw / float(w)
        nh = bh / float(h)
        lines.append(f"{cid} {cx:.6f} {cy:.6f} {nw:.6f} {nh:.6f}")
    return lines
