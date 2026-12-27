"""Unit tests for glare-robust multi-pass AprilTag (DICT_4X4_50) decoding."""

import ast
from pathlib import Path

import cv2
import numpy as np


def _load_apriltag_helpers():
    vision_path = (
        Path(__file__).resolve().parents[1] / 'uv_perception' / 'vision.py'
    )
    src = vision_path.read_text(encoding='utf-8')
    tree = ast.parse(src, filename=str(vision_path))
    wanted = {'build_apriltag_detector', 'detect_apriltags_multipass'}
    body = [
        node for node in tree.body
        if isinstance(node, ast.FunctionDef) and node.name in wanted
    ]
    assert {n.name for n in body} == wanted
    mod = ast.Module(body=body, type_ignores=[])
    ns = {'cv2': cv2}
    exec(compile(mod, str(vision_path), 'exec'), ns)
    return ns['build_apriltag_detector'], ns['detect_apriltags_multipass']


def _render_marker_with_glare(marker_id: int, contrast: float, glare: float) -> np.ndarray:
    aruco = cv2.aruco
    d = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
    marker = np.zeros((180, 180), dtype=np.uint8)
    aruco.generateImageMarker(d, marker_id, 180, marker, 1)
    canvas = np.full((480, 640), 235, dtype=np.uint8)
    y0, x0 = 150, 230
    canvas[y0:y0 + 180, x0:x0 + 180] = marker
    # Simulate underwater scattering washout + directional sun glare gradient
    f = canvas.astype(np.float32) * contrast + glare
    yy, xx = np.mgrid[0:480, 0:640].astype(np.float32)
    f += 28.0 * np.exp(-((xx - 290.0) ** 2 + (yy - 210.0) ** 2) / (2.0 * 140.0 ** 2))
    out = np.clip(f, 0, 255).astype(np.uint8)
    return cv2.GaussianBlur(out, (3, 3), 0.7)


def test_multipass_decodes_glare_washed_marker():
    build_detector, detect_multipass = _load_apriltag_helpers()
    detector = build_detector()
    clahe = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8))

    # Clean marker decodes immediately
    clean = _render_marker_with_glare(1, contrast=1.0, glare=0.0)
    assert detect_multipass(detector, clahe, clean) == {1}

    # Heavy underwater washout / glare (low contrast, high haze)
    glare_img = _render_marker_with_glare(1, contrast=0.14, glare=195.0)
    assert detect_multipass(detector, clahe, glare_img) == {1}


def test_multipass_filters_invalid_ids_and_blank_frame():
    build_detector, detect_multipass = _load_apriltag_helpers()
    detector = build_detector()
    clahe = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8))

    blank = np.full((480, 640), 180, dtype=np.uint8)
    assert detect_multipass(detector, clahe, blank) == set()

    out_of_range = _render_marker_with_glare(12, contrast=0.8, glare=10.0)
    assert detect_multipass(detector, clahe, out_of_range) == set()
